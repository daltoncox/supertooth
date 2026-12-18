/* EDR payload-modulation classifier tests (no RF hardware required).
 * (Thresholds were then tuned on real, TYPE-labelled packets; see
 * src/core/dsp/edr_detect.c.)
 *
 * Synthesises BR (GFSK, h 0.28-0.35), EDR 2M (pi/4-DQPSK) and EDR 3M
 * (8DPSK) packets with carrier offsets, random phase and noise, runs them
 * through the real channelizer bank, and checks edr_detect_classify():
 *  - each PHY is recognised at good SNR, across CFO and +/-2 symbol timing
 *    error at the header end;
 *  - GFSK is never called EDR, down to 3 dB;
 *  - a header followed by silence (NULL/POLL) reads as BR;
 *  - noise after a payload-less header is (almost) never called EDR.
 * Set EDR_DETECT_VERBOSE=1 to print the moments per case.
 */
#include <complex.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include "bredr_edr_signal.h"
#include "edr_detect.h"
#include "test_assert.h"

#define AC_HDR_BITS (72u + 54u)
#define LEAD 20u

static int g_verbose = 0;

/* correct: the exact PHY, or for EDR, EDR of unknown rate (the header TYPE
 * gives the rate later). The errors that matter: false_edr (GFSK called
 * EDR), missed (EDR called BR), wrong_rate (2M called 3M or vice versa). */
typedef struct
{
    unsigned int total, correct, exact, false_edr, missed, wrong_rate, unknown;
} tally_t;

static int is_edr(receiver_phy_t p)
{
    return p == RECEIVER_PHY_EDR_2M || p == RECEIVER_PHY_EDR_3M ||
           p == RECEIVER_PHY_EDR;
}

static edr_detect_result_t run_case(const edr_sig_params_t *p, int timing_off,
                                    unsigned int max_samples)
{
    uint8_t bits[AC_HDR_BITS];
    uint32_t s = p->seed * 7919u + 3u;
    for (unsigned int i = 0; i < AC_HDR_BITS; i++)
        bits[i] = (uint8_t)((test_lcg_next(&s) >> 13) & 1u);

    unsigned int cap = edr_sig_max_samples(LEAD, AC_HDR_BITS, p->payload_symbols);
    float complex *wide = malloc(cap * sizeof(*wide));
    unsigned int hdr_end = 0u;
    unsigned int n = edr_sig_build(p, LEAD, bits, AC_HDR_BITS, wide, &hdr_end);

    float complex *ch = NULL;
    unsigned int nch = edr_sig_channelize(wide, n, &ch);
    free(wide);

    int start = (int)(hdr_end / 4u + EDR_SIG_CHAN_DELAY) + 2 * timing_off;
    /* Reference power over the access code, as the processor measures it. */
    unsigned int ac0 = LEAD * 2u + EDR_SIG_CHAN_DELAY;
    float ref = 0.0f;
    for (unsigned int i = ac0; i < ac0 + 136u; i++)
        ref += crealf(ch[i] * conjf(ch[i]));
    ref /= 136.0f;

    unsigned int avail = (unsigned int)((int)nch - start);
    if (avail > max_samples)
        avail = max_samples;
    edr_detect_result_t r = edr_detect_classify(ch + start, avail, ref);
    free(ch);
    if (g_verbose)
        printf("  %-7s h=%.2f cfo=%+6.0f snr=%5.1f off=%+d pl=%3u -> %-7s "
               "m1=%.2f wide=%.2f m4=%.2f m8=%.2f cv=%.2f n=%u\n",
               receiver_phy_name(p->phy), p->h, p->cfo_hz, p->snr_db, timing_off,
               p->payload_symbols, receiver_phy_name(r.phy), r.m1, r.wide, r.m4,
               r.m8, r.env_cv, r.nsym);
    return r;
}

static void tally(tally_t *t, receiver_phy_t want, receiver_phy_t got)
{
    t->total++;
    if (got == want)
        t->exact++;
    if (got == want || (is_edr(want) && got == RECEIVER_PHY_EDR))
        t->correct++;
    else if (got == RECEIVER_PHY_UNKNOWN)
        t->unknown++;
    else if (want == RECEIVER_PHY_BR && is_edr(got))
        t->false_edr++;
    else if (is_edr(want) && got == RECEIVER_PHY_BR)
        t->missed++;
    else if (is_edr(want) && is_edr(got))
        t->wrong_rate++;
}

/* Sweep h x CFO x timing x seeds for one PHY at one SNR. */
static tally_t sweep(receiver_phy_t phy, float snr_db, unsigned int payload)
{
    static const float hs[] = {0.28f, 0.32f, 0.35f};
    static const float cfos[] = {-75000.0f, -20000.0f, 0.0f, 40000.0f, 75000.0f};
    static const int offs[] = {-2, 0, 2};
    static const float guards[] = {4.75f, 5.0f, 5.25f};
    tally_t t = {0};
    uint32_t seed = 1u;
    for (unsigned int hi = 0; hi < 3u; hi++)
        for (unsigned int ci = 0; ci < 5u; ci++)
            for (unsigned int oi = 0; oi < 3u; oi++)
                for (unsigned int rep = 0; rep < 3u; rep++)
                {
                    edr_sig_params_t p = {
                        .phy = phy, .h = hs[hi], .cfo_hz = cfos[ci],
                        .snr_db = snr_db, .guard_us = guards[rep],
                        .payload_symbols = payload, .seed = seed++,
                    };
                    edr_detect_result_t r =
                        run_case(&p, offs[oi], EDR_DETECT_CAPTURE_SAMPLES);
                    tally(&t, phy, r.phy);
                }
    return t;
}

static void report(const char *name, tally_t t)
{
    printf("%-26s %3u/%3u correct (%3u exact rate), %u unknown, %u false-EDR, "
           "%u missed, %u wrong-rate\n", name, t.correct, t.total, t.exact,
           t.unknown, t.false_edr, t.missed, t.wrong_rate);
}

static void test_clean_and_noisy(void)
{
    static const receiver_phy_t phys[] = {RECEIVER_PHY_BR, RECEIVER_PHY_EDR_2M,
                                          RECEIVER_PHY_EDR_3M};
    for (unsigned int i = 0; i < 3u; i++)
    {
        char name[64];
        /* Clean and 20 dB (in the 1 MHz channel ~26 dB). Random data can
         * leave a DQPSK step class nearly empty in 48 symbols, so allow a
         * rare UNKNOWN or miss; never a wrong rate or a false EDR. */
        tally_t a = sweep(phys[i], 99.0f, 200u);
        snprintf(name, sizeof name, "%s clean", receiver_phy_name(phys[i]));
        report(name, a);
        CHECK(a.correct * 100u >= a.total * 98u, "%s: %u/%u", name, a.correct, a.total);
        CHECK(a.missed * 100u <= a.total, "%s: %u missed", name, a.missed);
        CHECK(a.false_edr == 0u, "%s: %u false EDR", name, a.false_edr);
        CHECK(a.wrong_rate == 0u, "%s: %u wrong rate", name, a.wrong_rate);
        /* Clean DQPSK always shows its rate; clean 8DPSK mostly. */
        if (phys[i] == RECEIVER_PHY_EDR_2M)
            CHECK(a.exact == a.correct, "%s: %u/%u exact", name, a.exact, a.correct);
        if (phys[i] == RECEIVER_PHY_EDR_3M)
            CHECK(a.exact * 100u >= a.total * 50u, "%s: %u/%u exact", name,
                  a.exact, a.total);

        tally_t b = sweep(phys[i], 20.0f, 200u);
        snprintf(name, sizeof name, "%s 20 dB", receiver_phy_name(phys[i]));
        report(name, b);
        CHECK(b.correct * 100u >= b.total * 97u, "%s: %u/%u", name, b.correct, b.total);
        CHECK(b.wrong_rate == 0u, "%s: %u wrong rate", name, b.wrong_rate);

        /* Low SNR: may give up (UNKNOWN) but GFSK must never read as EDR,
         * even at 3 dB. */
        if (phys[i] == RECEIVER_PHY_BR)
        {
            tally_t d = sweep(phys[i], 3.0f, 200u);
            report("BR 3 dB", d);
            CHECK(d.false_edr == 0u, "BR 3 dB: %u false EDR", d.false_edr);
        }
        tally_t c = sweep(phys[i], 8.0f, 200u);
        snprintf(name, sizeof name, "%s 8 dB", receiver_phy_name(phys[i]));
        report(name, c);
        CHECK(c.false_edr == 0u, "%s: %u false EDR", name, c.false_edr);
        if (phys[i] != RECEIVER_PHY_BR)
        {
            CHECK(c.correct * 100u >= c.total * 80u, "%s: %u/%u", name,
                  c.correct, c.total);
            CHECK(c.wrong_rate * 100u <= c.total, "%s: %u wrong rate", name,
                  c.wrong_rate);
        }
    }
}

/* Shortest EDR payloads: 2-DH1 with an empty L2CAP payload is 2-byte header
 * + CRC = 16 symbols; 3-DH1 is 11 (too few to analyse: must not be BR). */
static void test_short_payloads(void)
{
    tally_t a = sweep(RECEIVER_PHY_EDR_2M, 20.0f, 16u);
    report("EDR 2M 16-symbol payload", a);
    /* A dozen symbols are not always enough: UNKNOWN is fine (the TYPE then
     * gives the PHY on an EDR link), BR is not. */
    CHECK(a.correct * 100u >= a.total * 60u, "short 2M: %u/%u", a.correct, a.total);
    CHECK(a.missed * 100u <= a.total * 2u, "short 2M: %u missed", a.missed);
    CHECK(a.wrong_rate == 0u && a.false_edr == 0u, "short 2M: %u wrong rate",
          a.wrong_rate);

    /* 3-DH1 with an empty payload: 11 symbols. */
    tally_t c = sweep(RECEIVER_PHY_EDR_3M, 20.0f, 11u);
    report("EDR 3M 11-symbol payload", c);
    CHECK(c.missed == 0u && c.wrong_rate == 0u, "short 3M: %u missed, %u wrong",
          c.missed, c.wrong_rate);

    /* An empty DM1 (header byte + CRC, 2/3 FEC: 36 bits) leaves about as
     * few symbols; it must not read as EDR. */
    tally_t b = sweep(RECEIVER_PHY_BR, 20.0f, 36u - EDR_DETECT_SKIP_SYMBOLS);
    report("BR empty DM1", b);
    CHECK(b.false_edr == 0u, "short BR: %u false EDR", b.false_edr);
    tally_t d = sweep(RECEIVER_PHY_BR, 8.0f, 36u - EDR_DETECT_SKIP_SYMBOLS);
    report("BR empty DM1 8 dB", d);
    CHECK(d.false_edr == 0u, "short BR 8 dB: %u false EDR", d.false_edr);
}

/* NULL/POLL: header, then nothing. */
static void test_header_only(void)
{
    edr_sig_params_t p = {.phy = RECEIVER_PHY_BR, .h = 0.32f, .snr_db = 20.0f,
                          .payload_symbols = 0u, .seed = 9u};
    edr_detect_result_t r = run_case(&p, 0, EDR_DETECT_CAPTURE_SAMPLES);
    CHECK(r.phy == RECEIVER_PHY_BR, "header-only: got %s (n=%u)",
          receiver_phy_name(r.phy), r.nsym);
    CHECK(r.presence == EDR_PAYLOAD_ABSENT, "header-only: presence %d",
          (int)r.presence);
}

/* Payload presence: ABSENT only right after the header, PRESENT on GFSK
 * and DPSK payloads (an empty DM1 and an empty 3-DH1 included), UNKNOWN
 * when the capture stops before the payload could show. */
static void test_presence(void)
{
    /* min_pct: PRESENT at least this often (short EDR payloads are often
     * UNKNOWN, which is fine; ABSENT never is). */
    static const struct { receiver_phy_t phy; unsigned int sym, min_pct; } cases[] = {
        {RECEIVER_PHY_BR, 36u, 80u}, /* empty DM1: 24 bits behind 2/3 FEC */
        {RECEIVER_PHY_BR, 60u, 80u},
        {RECEIVER_PHY_EDR_2M, 16u, 40u},
        {RECEIVER_PHY_EDR_2M, 60u, 80u},
        {RECEIVER_PHY_EDR_3M, 60u, 80u},
    };
    for (unsigned int c = 0; c < sizeof(cases) / sizeof(cases[0]); c++)
    {
        unsigned int absent = 0u, present = 0u;
        for (uint32_t seed = 1; seed <= 40u; seed++)
        {
            edr_sig_params_t p = {.phy = cases[c].phy, .h = 0.32f, .snr_db = 20.0f,
                                  .guard_us = 5.0f, .payload_symbols = cases[c].sym,
                                  .seed = seed};
            edr_detect_result_t r = run_case(&p, 0, EDR_DETECT_CAPTURE_SAMPLES);
            absent += r.presence == EDR_PAYLOAD_ABSENT;
            present += r.presence == EDR_PAYLOAD_PRESENT;
        }
        printf("presence %s %u symbols: %u/40 present, %u absent\n",
               receiver_phy_name(cases[c].phy), cases[c].sym, present, absent);
        CHECK(absent == 0u, "%s %u symbols: %u ABSENT",
              receiver_phy_name(cases[c].phy), cases[c].sym, absent);
        CHECK(present * 100u >= 40u * cases[c].min_pct, "%s %u symbols: only %u/40 PRESENT",
              receiver_phy_name(cases[c].phy), cases[c].sym, present);
    }

    /* Empty 3-DH1: never ABSENT. */
    for (uint32_t seed = 1; seed <= 40u; seed++)
    {
        edr_sig_params_t p = {.phy = RECEIVER_PHY_EDR_3M, .h = 0.32f, .snr_db = 20.0f,
                              .guard_us = 5.0f, .payload_symbols = 11u, .seed = seed};
        edr_detect_result_t r = run_case(&p, 0, EDR_DETECT_CAPTURE_SAMPLES);
        CHECK(r.presence != EDR_PAYLOAD_ABSENT, "empty 3-DH1 seed %u: ABSENT", seed);
    }

    /* Capture cut short (a block gap): no claim either way. */
    edr_sig_params_t p = {.phy = RECEIVER_PHY_BR, .h = 0.32f, .snr_db = 20.0f,
                          .payload_symbols = 0u, .seed = 3u};
    edr_detect_result_t r = run_case(&p, 0, 2u * EDR_DETECT_SKIP_SYMBOLS);
    CHECK(r.presence == EDR_PAYLOAD_UNKNOWN, "truncated header-only: presence %d",
          (int)r.presence);
    p.payload_symbols = 60u;
    r = run_case(&p, 0, 2u * (EDR_DETECT_SKIP_SYMBOLS + 4u));
    CHECK(r.presence != EDR_PAYLOAD_ABSENT, "truncated payload: ABSENT");
}

/* Noise after a payload-less header detected at 4-8 dB SNR: louder than
 * the quiet threshold, so it is analysed (worst case), but far below the
 * access code's power. Must (almost) never read as EDR. Noise at the access code's
 * own power (an access code "detected" in noise) is only reported. */
static void test_noise(void)
{
    uint32_t s = 77u;
    float complex x[EDR_DETECT_CAPTURE_SAMPLES];
    static const float snr_db[] = {4.0f, 6.0f, 8.0f};
    for (unsigned int k = 0; k < 3u; k++)
    {
        /* Noise power 2 (unit-variance I and Q); ref = S + N. */
        const float ref = 2.0f * (1.0f + powf(10.0f, snr_db[k] / 10.0f));
        unsigned int false_edr = 0u, false_present = 0u;
        for (unsigned int rep = 0; rep < 500u; rep++)
        {
            for (unsigned int i = 0; i < EDR_DETECT_CAPTURE_SAMPLES; i++)
                x[i] = edr_sig_gauss(&s) + I * edr_sig_gauss(&s);
            edr_detect_result_t r = edr_detect_classify(x, EDR_DETECT_CAPTURE_SAMPLES, ref);
            if (is_edr(r.phy))
                false_edr++;
            if (r.presence == EDR_PAYLOAD_PRESENT)
                false_present++;
        }
        printf("noise after a %.0f dB header: %u/500 false EDR\n", snr_db[k], false_edr);
        /* At 4 dB the noise is ~0.3x the access code's power, near a weak
         * 3-DH1 payload's; a rare false EDR is tolerated there (the header
         * TYPE, NULL/POLL, corrects it whenever the UAP is known). */
        const unsigned int allowed = snr_db[k] < 5.0f ? 5u : 0u;
        CHECK(false_edr <= allowed, "noise after %.0f dB header: %u/500 false EDR",
              snr_db[k], false_edr);
        /* Noise is no structured payload: PRESENT only with a false EDR. */
        CHECK(false_present <= allowed, "noise after %.0f dB header: %u/500 PRESENT",
              snr_db[k], false_present);
    }

    unsigned int false_edr = 0u;
    for (unsigned int rep = 0; rep < 500u; rep++)
    {
        for (unsigned int i = 0; i < EDR_DETECT_CAPTURE_SAMPLES; i++)
            x[i] = edr_sig_gauss(&s) + I * edr_sig_gauss(&s);
        edr_detect_result_t r = edr_detect_classify(x, EDR_DETECT_CAPTURE_SAMPLES, 2.0f);
        if (is_edr(r.phy))
            false_edr++;
    }
    printf("noise at the access code's power (info only): %u/500 called EDR\n",
           false_edr);
}

static void test_guards(void)
{
    edr_detect_result_t r = edr_detect_classify(NULL, 10u, 1.0f);
    CHECK(r.phy == RECEIVER_PHY_UNKNOWN, "NULL input");
    float complex x[4] = {0};
    r = edr_detect_classify(x, 4u, 0.0f);
    CHECK(r.phy == RECEIVER_PHY_UNKNOWN, "zero ref power");
}

int main(void)
{
    const char *v = getenv("EDR_DETECT_VERBOSE");
    g_verbose = v && *v == '1';
    test_guards();
    test_header_only();
    test_presence();
    test_noise();
    test_short_payloads();
    test_clean_and_noisy();
    return test_finish("test_edr_detect");
}
