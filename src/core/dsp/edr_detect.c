/**
 * @file dsp/edr_detect.c
 * @brief See edr_detect.h.
 *
 * Thresholds were tuned on synthetic packets through the channelizer
 * (tests/dsp/test_edr_detect.c) and then on ~1650 real packets from the
 * bench captures whose header TYPE proves the modulation: DM1/FHS are
 * always GFSK, 2-DH and 3-DH codes on EDR links are DPSK of a known rate.
 * On those, BR/EDR came out 0.6% GFSK->EDR and 0.3% EDR->BR (the rest
 * UNKNOWN), and EDR 2M / EDR 3M were never given to the wrong rate.
 */

#include "edr_detect.h"

#include <limits.h>
#include <math.h>
#include <stdbool.h>
#include <string.h>

/* Is there a payload? An EDR payload arrives at ~0.2-1.1x the access
 * code's power (the 1 MHz channel clips part of EDR's ~1.4 MHz spectrum,
 * and the spec lets EDR run up to 4 dB below GFSK). Less than
 * PAYLOAD_POWER_MIN is the noise after a payload-less packet (NULL/POLL,
 * GFSK). */
#define PAYLOAD_POWER_MIN 0.15f

/* BR vs EDR, on the wide-step fraction (see wide_fraction()): real GFSK
 * (even devices with steps well past pi*h) stays below GFSK_WIDE_MAX,
 * DPSK above DPSK_WIDE_MIN. Between them the mean step m1 decides: GFSK's
 * two clusters about the carrier offset keep it >= ~0.3 (|cos(pi*h)|),
 * DPSK's balanced clusters <= ~0.3. */
#define GFSK_WIDE_MAX 0.10f
#define DPSK_WIDE_MIN 0.20f
#define DPSK_M1_MAX   0.30f
#define GFSK_M1_MIN   0.40f

/* DQPSK whose random data left one of its four step classes nearly empty
 * (a few % of 48-symbol payloads) has few wide steps; it still shows DQPSK's
 * m4 with a small m1 and an RRC ripple, a combination no real GFSK packet
 * measured had. */
#define RESCUE_M1_MAX 0.30f
#define RESCUE_M4_MIN 0.80f
#define RESCUE_CV_MIN 0.06f

/* Noise bound on a DPSK verdict: real DPSK envelopes measured <= 0.39
 * (std/mean, smoothest sampling phase), Rayleigh noise ~0.45-0.52. */
#define DPSK_CV_MAX   0.42f

/* EDR rate. DQPSK steps are odd multiples of pi/4, so m4 is high on a clean
 * 2M payload, and no real 8DPSK payload reached 0.32. But a distorted 2M
 * payload (large carrier offset against the channel filter) can lose its
 * m4 and look like 8DPSK, so 3M also needs the 8DPSK grid itself (m8).
 * Anything else is EDR of unknown rate: the header TYPE settles it. */
#define DQPSK_M4_MIN  0.50f
#define D8PSK_M4_MAX  0.35f
#define D8PSK_M8_MIN  0.35f

/* Weak payloads (below LOW_POWER of the access code; no real EDR payload
 * measured fell between 0.33 and 0.44) overlap with noise
 * after a payload-less packet heard near the decode limit, which has no
 * structure but plenty of wide steps. There a DPSK verdict needs the
 * constellation itself: LOW_POWER_MIN_SYMBOLS and a clear m4 (2M) or m8
 * (3M); otherwise UNKNOWN. On a link already seen using EDR the header
 * TYPE still recovers those (bredr_link.c). */
#define LOW_POWER              0.40f
#define LOW_POWER_MIN_SYMBOLS  24u
#define LOW_POWER_DQPSK_M4_MIN 0.60f
#define LOW_POWER_D8PSK_M8_MIN 0.45f

/* A sample below SKIP_FRACTION of the access-code power has no usable
 * phase (DPSK envelope nulls); END_SYMBOLS consecutive symbols below
 * END_FRACTION mark the end of the packet. */
#define SKIP_FRACTION 0.05f
#define END_FRACTION  0.10f
#define END_SYMBOLS   4u

/* Symbols dropped before the end: the 2-symbol trailer (fixed phase steps,
 * pi/4 or 0) and the ~2-symbol ramp-down (constant phase) would bias m1. */
#define TAIL_SYMBOLS 4u

/* A step more than 100 degrees from the arc centre is "wide"; the centre is
 * searched in 360/WIDE_CENTRES degree steps. */
#define WIDE_STEP_COS -0.17365f /* cos(100 deg) */
#define WIDE_CENTRES  32u

/* Short payloads (a 2-DH1 can leave ~10 analysable symbols): a 200 degree
 * arc misses only one of DQPSK's four clusters, which a dozen random
 * symbols often leave empty. Below SHORT_SYMBOLS the narrower +/-80 degree
 * arc is used instead: it misses two DQPSK clusters (~1/2 of the steps)
 * and five 8DPSK ones, while clean GFSK's +/-pi*h pair still fits. No real
 * GFSK packet measured had a payload this short (an empty DM1 would). */
#define SHORT_SYMBOLS       24u
#define SHORT_STEP_COS      0.17365f /* cos(80 deg) */
#define SHORT_GFSK_WIDE_MAX 0.10f
#define SHORT_DPSK_WIDE_MIN 0.30f
#define SHORT_DQPSK_M4_MIN  0.75f /* a dozen 8DPSK steps can reach m4 ~0.55 */

/* Sampling phases tried per symbol (quarter-symbol steps). */
#define PHASES 4u

typedef struct
{
    float complex s1, s4, s8;
    float env_sum, env_sq;
    unsigned int n;
    float complex u[EDR_DETECT_MAX_SYMBOLS]; /* the unit phasors e^{jd} */
} phase_acc_t;

static inline float power(float complex v)
{
    return crealf(v) * crealf(v) + cimagf(v) * cimagf(v);
}

/* The stream at half-sample index @p h: a sample, or the midpoint of two. */
static inline float complex at_half(const float complex *x, unsigned int h)
{
    return (h & 1u) ? 0.5f * (x[h / 2u] + x[h / 2u + 1u]) : x[h / 2u];
}

/* Payload presence. ABSENT: the signal is already quiet within
 * ABSENT_QUIET_MAX symbols of the first one scanned. Nothing with a payload
 * ends that early (the shortest, an empty 3-DH1, keeps DPSK up to ~26
 * symbols past the header; the shortest GFSK payload, an empty DM1, 36), so
 * only NULL/POLL do. PRESENT: a DPSK verdict (the constellation itself was
 * checked, at any power), or a GFSK one at LOW_POWER or more (a GFSK
 * payload arrives at the access code's power; the noise after a weak
 * NULL/POLL, below it, now and then passes for GFSK), over at least
 * EDR_DETECT_MIN_SYMBOLS. */
#define ABSENT_QUIET_MAX 2u

/* One past the last analysable symbol: the window end, or the start of the
 * first END_SYMBOLS-long quiet run, less the trailer/ramp tail. The quiet
 * run's first symbol goes to @p quiet_start (UINT_MAX: none, the window or
 * the capture ran out first). */
static unsigned int find_end_symbol(const float complex *x, unsigned int n,
                                    float ref_power, unsigned int *quiet_start)
{
    *quiet_start = UINT_MAX;
    const float end = END_FRACTION * ref_power;
    unsigned int last = EDR_DETECT_SKIP_SYMBOLS + EDR_DETECT_MAX_SYMBOLS;
    if (n / 2u < last + 1u)
        last = n >= 4u ? n / 2u - 1u : 0u; /* keep k's midpoint in range */

    unsigned int quiet = 0u;
    for (unsigned int k = EDR_DETECT_SKIP_SYMBOLS; k < last; k++)
    {
        if (power(x[2u * k]) < end && power(x[2u * k + 1u]) < end)
        {
            if (++quiet >= END_SYMBOLS)
            {
                unsigned int k_end = k + 1u - END_SYMBOLS;
                *quiet_start = k_end;
                return k_end > TAIL_SYMBOLS ? k_end - TAIL_SYMBOLS : 0u;
            }
        }
        else
            quiet = 0u;
    }
    return last;
}

/* Mean |x|^2 over the analysed symbols [EDR_DETECT_SKIP_SYMBOLS, k_end). */
static float payload_power(const float complex *x, unsigned int k_end)
{
    if (k_end <= EDR_DETECT_SKIP_SYMBOLS)
        return 0.0f;
    float sum = 0.0f;
    for (unsigned int i = 2u * EDR_DETECT_SKIP_SYMBOLS; i < 2u * k_end; i++)
        sum += power(x[i]);
    return sum / (float)(2u * (k_end - EDR_DETECT_SKIP_SYMBOLS));
}

/* Accumulate the moments for one sampling phase over symbols
 * [EDR_DETECT_SKIP_SYMBOLS, k_end): symbol k sits at half-sample
 * 4k + phase (phase 0-3: quarter-symbol steps). */
static void accumulate(const float complex *x, unsigned int k_end,
                       float ref_power, unsigned int phase, phase_acc_t *acc)
{
    memset(acc, 0, sizeof(*acc));
    const float skip = SKIP_FRACTION * ref_power;

    for (unsigned int k = EDR_DETECT_SKIP_SYMBOLS; k < k_end; k++)
    {
        const unsigned int h = 4u * k + phase;
        const float complex a = at_half(x, h), b = at_half(x, h - 4u);
        const float pa = power(a), pb = power(b);
        if (pa < skip || pb < skip)
            continue;

        float complex u = a * conjf(b);
        u /= sqrtf(pa * pb); /* unit phasor e^{jd} */
        const float complex u2 = u * u;
        const float complex u4 = u2 * u2;
        acc->s1 += u;
        acc->s4 += u4;
        acc->s8 += u4 * u4;
        acc->u[acc->n] = u;

        acc->env_sum += sqrtf(pa);
        acc->env_sq += pa;
        acc->n++;
    }
}

/* Fraction of phase steps outside the arc (+/- acos(step_cos)) that holds
 * the most of them (centre searched in WIDE_CENTRES steps). GFSK steps cluster at
 * +/-pi*h about the carrier offset, so few fall outside. DPSK clusters are
 * 90 (DQPSK) or 45 (8DPSK) degrees apart, so a 200 degree arc misses at
 * least one of 4 / three of 8 of them whichever centre is chosen. Searching
 * the centre (rather than taking arg(mean)) matters: the mean leans away
 * from the least-populated cluster, which would hide it in short packets. */
static float wide_fraction(const phase_acc_t *a, float step_cos)
{
    if (!a->n)
        return 0.0f;
    unsigned int best = a->n;
    for (unsigned int c = 0u; c < WIDE_CENTRES; c++)
    {
        const float th = (float)c * (6.28318531f / (float)WIDE_CENTRES);
        const float complex rot = cosf(th) - I * sinf(th);
        unsigned int wide = 0u;
        for (unsigned int i = 0u; i < a->n; i++)
            if (crealf(a->u[i] * rot) < step_cos)
                wide++;
        if (wide < best)
            best = wide;
    }
    return (float)best / (float)a->n;
}

/* m1, m4, m8 and the envelope's std/mean. */
static void moments(const phase_acc_t *a, float m[3], float *cv)
{
    m[0] = m[1] = m[2] = 0.0f;
    *cv = 0.0f;
    if (!a->n)
        return;
    const float inv = 1.0f / (float)a->n;
    m[0] = cabsf(a->s1) * inv;
    m[1] = cabsf(a->s4) * inv;
    m[2] = cabsf(a->s8) * inv;
    const float mean = a->env_sum * inv;
    const float var = a->env_sq * inv - mean * mean;
    *cv = mean > 0.0f ? sqrtf(var > 0.0f ? var : 0.0f) / mean : 0.0f;
}

static edr_detect_result_t classify(const float complex *x, unsigned int n,
                                    float ref_power)
{
    edr_detect_result_t r;
    memset(&r, 0, sizeof(r));
    r.phy = RECEIVER_PHY_UNKNOWN;
    if (!x || !(ref_power > 0.0f))
        return r;

    unsigned int quiet_start;
    const unsigned int k_end = find_end_symbol(x, n, ref_power, &quiet_start);

    /* Pick the sampling phase nearest the symbol centres. There the DPSK
     * envelope is flattest (between symbols it swings through the RRC
     * transitions), so the lowest envelope spread wins; the moments are too
     * noisy at low SNR to choose by. GFSK is flat on every phase. */
    phase_acc_t acc[PHASES];
    float m[PHASES][3], cv[PHASES];
    unsigned int best = 0u;
    for (unsigned int p = 0u; p < PHASES; p++)
    {
        accumulate(x, k_end, ref_power, p, &acc[p]);
        moments(&acc[p], m[p], &cv[p]);
        const bool ok = acc[p].n >= EDR_DETECT_MIN_SYMBOLS;
        const bool best_ok = acc[best].n >= EDR_DETECT_MIN_SYMBOLS;
        if (p && ((ok && !best_ok) ||
                  (ok == best_ok && (ok ? cv[p] < cv[best]
                                        : acc[p].n > acc[best].n))))
            best = p;
    }

    r.nsym = acc[best].n;
    r.power_ratio = payload_power(x, k_end) / ref_power;
    r.m1 = m[best][0];
    r.m4 = m[best][1];
    r.m8 = m[best][2];
    r.env_cv = cv[best];
    const bool short_payload = r.nsym < SHORT_SYMBOLS;
    r.wide = wide_fraction(&acc[best], short_payload ? SHORT_STEP_COS
                                                     : WIDE_STEP_COS);

    /* No payload worth the name: a packet that ends at the header
     * (NULL/POLL) is GFSK, as is one whose "payload" is far weaker than
     * the access code (noise). A payload too short to analyse (an empty
     * 3-DH1 leaves ~7 symbols) is UNKNOWN. */
    if (quiet_start <= EDR_DETECT_SKIP_SYMBOLS + ABSENT_QUIET_MAX)
        r.presence = EDR_PAYLOAD_ABSENT;
    if (k_end <= EDR_DETECT_SKIP_SYMBOLS || r.power_ratio < PAYLOAD_POWER_MIN)
    {
        r.phy = RECEIVER_PHY_BR;
        return r;
    }
    if (r.nsym < EDR_DETECT_MIN_SYMBOLS)
        return r;

    if (r.wide < (short_payload ? SHORT_GFSK_WIDE_MAX : GFSK_WIDE_MAX))
    {
        if (!short_payload && r.power_ratio >= LOW_POWER &&
            r.m1 <= RESCUE_M1_MAX && r.m4 >= RESCUE_M4_MIN &&
            r.env_cv >= RESCUE_CV_MIN && r.env_cv <= DPSK_CV_MAX)
            r.phy = RECEIVER_PHY_EDR_2M;
        else
            r.phy = RECEIVER_PHY_BR;
        return r;
    }
    if (short_payload && r.wide < SHORT_DPSK_WIDE_MIN)
        return r; /* UNKNOWN: too few symbols to tell */
    if (r.wide < DPSK_WIDE_MIN && r.m1 > DPSK_M1_MAX)
    {
        r.phy = r.m1 >= GFSK_M1_MIN ? RECEIVER_PHY_BR : RECEIVER_PHY_UNKNOWN;
        return r;
    }
    if (r.env_cv > DPSK_CV_MAX)
        return r; /* UNKNOWN: too rough for DPSK, likely noise */

    if (r.power_ratio < LOW_POWER)
    {
        if (r.nsym < LOW_POWER_MIN_SYMBOLS)
            return r; /* UNKNOWN */
        if (r.m4 >= LOW_POWER_DQPSK_M4_MIN)
            r.phy = RECEIVER_PHY_EDR_2M;
        else if (r.m4 < D8PSK_M4_MAX && r.m8 >= LOW_POWER_D8PSK_M8_MIN)
            r.phy = RECEIVER_PHY_EDR_3M;
        return r; /* else UNKNOWN */
    }

    if (r.m4 >= (short_payload ? SHORT_DQPSK_M4_MIN : DQPSK_M4_MIN))
        r.phy = RECEIVER_PHY_EDR_2M;
    else if (r.m4 < D8PSK_M4_MAX && r.m8 >= D8PSK_M8_MIN)
        r.phy = RECEIVER_PHY_EDR_3M;
    else
        r.phy = RECEIVER_PHY_EDR;
    return r;
}

edr_detect_result_t edr_detect_classify(const float complex *x, unsigned int n,
                                        float ref_power)
{
    edr_detect_result_t r = classify(x, n, ref_power);
    const bool dpsk = r.phy == RECEIVER_PHY_EDR || r.phy == RECEIVER_PHY_EDR_2M ||
                      r.phy == RECEIVER_PHY_EDR_3M;
    const bool gfsk = r.phy == RECEIVER_PHY_BR && r.power_ratio >= LOW_POWER;
    if (r.presence != EDR_PAYLOAD_ABSENT && (dpsk || gfsk) &&
        r.nsym >= EDR_DETECT_MIN_SYMBOLS && r.power_ratio >= PAYLOAD_POWER_MIN)
        r.presence = EDR_PAYLOAD_PRESENT;
    return r;
}
