/**
 * @file test_recovery.c
 * @brief Regression test for the native BR/EDR UAP / CLK1-6 recovery backend.
 *
 * Replays frozen golden frame sequences (golden_vectors.h) whose on-air
 * bytes were produced independently of the supertooth codec under test.
 * Each sequence ends with a DH1 payload packet carrying a valid CRC, which
 * provides the definitive UAP confirmation.  The test asserts that the backend recovers the expected UAP.
 */

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "bredr_bitstream_decoder.h"
#include "bredr_codec.h"
#include "bredr_clock_recovery.h"
#include "receive_event_models.h"
#include "golden_vectors.h"
#include "bredr_test_frames.h"
#include "test_util.h"
#include "test_assert.h"

static void run_case(const golden_case_t *c)
{
    bredr_link_t *link = malloc(sizeof(*link));
    if (!link)
    {
        g_failures++;
        return;
    }
    bredr_link_init(link, 0x123456u);

    int recovered = 0;
    uint8_t got_uap = 0u;
    uint8_t got_clk6 = 0u;
    int converged_at = -1;

    for (int k = 0; k < c->n; k++)
    {
        const golden_packet_t *p = &c->pkts[k];

        bredr_frame_t frame;
        memset(&frame, 0, sizeof(frame));
        frame.has_header = 1u;
        frame.header_raw = p->header_raw;
        frame.air_payload_bits = p->air_payload_bits;
        unsigned int nb = (p->air_payload_bits + 7u) / 8u;
        if (nb > sizeof(frame.air_payload))
            nb = sizeof(frame.air_payload);
        memcpy(frame.air_payload, p->air_payload, nb);

        /* Feed packet k at its generated clkn.  The golden vectors use the
         * production clock model: clkn advances 2 ticks (one slot) per
         * packet and frames are whitened with CLK1-6 = (clkn >> 1) & 0x3f,
         * exactly as the recovery module is fed in production.  A sample rate
         * of 3200 Hz maps radio_start_sample_index == clkn, so the event
         * carries the same clock the golden vectors were generated with. */
        bredr_event_t ev;
        memset(&ev, 0, sizeof(ev));
        ev.meta.radio_sample_rate_hz = 3200u;
        ev.meta.radio_start_sample_index = p->clkn;
        ev.frame = frame;

        int rc = bredr_recovery_process(link, &ev);
        if (rc)
        {
            recovered = 1;
            got_uap = link->uap;
            got_clk6 = (uint8_t)link->clock_offset;
            converged_at = k;
        }
    }

    free(link);

    TEST_ASSERT(recovered);
    if (!recovered)
        fprintf(stderr, "  [uap=0x%02X] NEVER recovered UAP after %d packets\n", c->uap, c->n);
    else
    {
        TEST_ASSERT(got_uap == c->uap);
        if (got_uap != c->uap)
            fprintf(stderr, "  [uap=0x%02X] WRONG UAP: got 0x%02X (converged pkt %d)\n",
                    c->uap, got_uap, converged_at);
        else
            printf("  [uap=0x%02X] recovered (clk6_hint=%u) via %d packets\n",
                   got_uap, got_clk6, converged_at + 1);
    }

}

/* --- synthetic sequences: unverifiable frames must be neutral ------------ */

#define SYN_UAP   0x5Au
#define SYN_LAP   0x2B3C4Du
#define SYN_COUNT 80

/* One packet per slot (clkn advances 2 per packet), whitened with the true
 * CLK1-6 = packet index. Header-only ACL/NULL headers from peripherals
 * (LT_ADDR 1-7) are plausible in every slot. */
static void syn_build(bredr_frame_t frames[SYN_COUNT], uint32_t seed)
{
    static const uint8_t types[] = {BREDR_PT_NULL, BREDR_PT_DH1, BREDR_PT_DM1,
                                    BREDR_PT_DH3, BREDR_PT_DH5};
    for (int k = 0; k < SYN_COUNT; k++)
    {
        uint32_t r = test_lcg_next(&seed);
        bredr_frame_t *f = &frames[k];
        memset(f, 0, sizeof(*f));
        f->phy = RECEIVER_PHY_BR;
        f->has_header = 1u;
        f->header_raw = test_encode_header(
            (uint8_t)(1u + r % 7u), types[(r >> 3) % 5u], (uint8_t)((r >> 8) & 1u),
            (uint8_t)((r >> 9) & 1u), (uint8_t)((r >> 10) & 1u), SYN_UAP,
            (uint8_t)(k & 0x3F));
    }
}

/* Feed frames (skipping index @p skip, -1 = none) through the link as the
 * registry does. Returns the count of packets fed when the link locked, or
 * -1. On lock, checks the UAP and that the next packet tracks. */
static int syn_run(const bredr_frame_t frames[SYN_COUNT], int skip, uint8_t *uap_out)
{
    bredr_link_t *link = malloc(sizeof(*link));
    TEST_ASSERT(link != NULL);
    if (!link)
        return -1;
    bredr_link_init(link, SYN_LAP);

    int fed = 0, locked_at = -1;
    for (int k = 0; k < SYN_COUNT; k++)
    {
        if (k == skip)
            continue;
        bredr_event_t ev;
        memset(&ev, 0, sizeof(ev));
        ev.meta.radio_sample_rate_hz = 3200u;
        ev.meta.radio_start_sample_index = 2u * (uint64_t)k;
        ev.frame = frames[k];
        bredr_link_add_packet(link, &ev);
        fed++;
        if (locked_at < 0 && link->uap_valid && link->clk_known)
        {
            locked_at = fed;
            *uap_out = link->uap;
        }
    }
    /* Still tracking at the end: the recovered clock is right. */
    if (locked_at >= 0)
        TEST_ASSERT(link->clk_known && link->uap == SYN_UAP);
    free(link);
    return locked_at;
}

/* An EDR eSCO call: 2-EV3 (0x6), 3-EV3 (0x7) and 3-EV5 (0xD), whose
 * headers carry ARQN/SEQN, plus NULLs, with the signal's DPSK verdict on the
 * payloads. Read as HV2/HV3 those codes would reserve the ARQ bits, ruling
 * the true clock out. */
static void test_esco_headers_acquire(void)
{
    static const uint8_t types[] = {BREDR_PT_NULL, 0x7u, 0x6u, 0xDu};
    static bredr_frame_t frames[SYN_COUNT];
    int locked = 0;
    for (uint32_t seed = 1; seed <= 8; seed++)
    {
        uint32_t st = seed;
        for (int k = 0; k < SYN_COUNT; k++)
        {
            uint32_t r = test_lcg_next(&st);
            bredr_frame_t *f = &frames[k];
            memset(f, 0, sizeof(*f));
            uint8_t t = types[(r >> 3) % 4u];
            f->phy = t == BREDR_PT_NULL ? RECEIVER_PHY_UNKNOWN : bredr_edr_type_phy(t);
            f->has_header = 1u;
            f->header_raw = test_encode_header(
                (uint8_t)(1u + r % 7u), t, 0u,
                (uint8_t)((r >> 9) & 1u), (uint8_t)((r >> 10) & 1u), SYN_UAP,
                (uint8_t)(k & 0x3F));
        }
        uint8_t uap = 0u;
        if (syn_run(frames, -1, &uap) >= 0)
        {
            locked++;
            CHECK(uap == SYN_UAP, "eSCO seed %u: UAP 0x%02X", (unsigned)seed, uap);
        }
    }
    CHECK(locked == 8, "eSCO headers: %d/8 locked", locked);
}

static void test_unverifiable_frames_are_neutral(void)
{
    static bredr_frame_t frames[SYN_COUNT], probe[SYN_COUNT];
    for (uint32_t seed = 1; seed <= 8; seed++)
    {
        syn_build(frames, seed * 7919u);
        uint8_t uap = 0;
        int base = syn_run(frames, -1, &uap);
        TEST_ASSERT(base > 0 && uap == SYN_UAP);
        if (base <= 4)
            continue;
        const int at = base / 2;
        static const uint8_t user[6] = {1, 2, 3, 4, 5, 6};

        /* A DM1 whose CRC fails (encrypted link) behaves exactly like the
         * same header with no payload. */
        memcpy(probe, frames, sizeof(frames));
        test_build_acl_frame(&probe[at], BREDR_PT_DM1, 2u, SYN_UAP,
                             (uint8_t)(at & 0x3F), user, sizeof(user), 0xBEEFu);
        uint8_t u2 = 0;
        int got = syn_run(probe, -1, &u2);
        probe[at].air_payload_bits = 0u;
        uint8_t u3 = 0;
        int header_only = syn_run(probe, -1, &u3);
        CHECK(got > 0 && got == header_only && u2 == SYN_UAP && u3 == SYN_UAP,
              "seed %u: encrypted DM1 at %d: %d vs %d", seed, at, got, header_only);

        /* A header with FEC errors (1 = strict fail, 6 = tolerant fail too)
         * counts as a packet but not as evidence: same as dropping it. */
        int dropped = syn_run(frames, at, &u2);
        TEST_ASSERT(dropped > 0 && u2 == SYN_UAP);
        for (int errs = 1; errs <= 6; errs += 5)
        {
            memcpy(probe, frames, sizeof(frames));
            for (int e = 0; e < errs; e++)
                probe[at].header_raw ^= 1ull << (3u * (unsigned int)(e * 3));
            got = syn_run(probe, -1, &u2);
            CHECK(got == dropped + 1 && u2 == SYN_UAP,
                  "seed %u: %d FEC errors at %d: %d vs %d", seed, errs, at, got,
                  dropped + 1);
        }
    }
}

static void test_dm_crc_confirms(void)
{
    static const uint8_t user[9] = {9, 8, 7, 6, 5, 4, 3, 2, 1};
    static const uint8_t types[] = {BREDR_PT_DM1, BREDR_PT_DM3, BREDR_PT_DM5};
    for (size_t i = 0; i < sizeof(types); i++)
    {
        bredr_frame_t f;
        test_build_acl_frame(&f, types[i], 1u, SYN_UAP, 0u, user, sizeof(user), 0u);
        bredr_link_t *link = malloc(sizeof(*link));
        TEST_ASSERT(link != NULL);
        if (!link)
            return;
        bredr_link_init(link, SYN_LAP);
        bredr_event_t ev;
        memset(&ev, 0, sizeof(ev));
        ev.meta.radio_sample_rate_hz = 3200u;
        ev.frame = f;
        bredr_link_add_packet(link, &ev);
        /* A single CRC-valid DM packet solves the UAP. */
        CHECK(link->uap_valid && link->uap == SYN_UAP, "%s confirms",
              bredr_packet_type_name(types[i]));

        /* With the CRC corrupted it does not. */
        test_build_acl_frame(&f, types[i], 1u, SYN_UAP, 0u, user, sizeof(user), 0x1234u);
        bredr_link_init(link, SYN_LAP);
        ev.frame = f;
        bredr_link_add_packet(link, &ev);
        CHECK(!link->uap_valid, "%s bad CRC does not confirm",
              bredr_packet_type_name(types[i]));
        free(link);
    }
}

/* --- role attribution at aliased CLK1-6 slots ---------------------------- */

#define ATTR_UAP 0x47u

/* Feed a header-only packet sent in slot @p true_clk6 but stamped at
 * receiver slot @p rx (the link maps rx 1000 to CLK1-6 0). */
static void attr_feed(bredr_link_t *link, uint8_t lt, uint8_t type,
                      uint8_t true_clk6, uint32_t rx)
{
    bredr_event_t ev;
    memset(&ev, 0, sizeof(ev));
    ev.meta.radio_sample_rate_hz = 1600u; /* one sample per slot */
    ev.meta.radio_start_sample_index = rx;
    ev.meta.rssi_dbr = -40.0f;
    ev.frame.has_header = 1u;
    ev.frame.header_raw = test_encode_header(lt, type, 1u, 0u, 1u, ATTR_UAP, true_clk6);
    bredr_link_add_packet(link, &ev);
}

static bredr_link_t *attr_link(void)
{
    bredr_link_t *link = malloc(sizeof(*link));
    TEST_ASSERT(link != NULL);
    if (link)
    {
        bredr_link_init(link, SYN_LAP);
        bredr_link_set_uap(link, ATTR_UAP, 0u, 1000u);
    }
    return link;
}

static void test_alias_attribution(void)
{
    bredr_link_t *link = attr_link();
    if (!link)
        return;
    attr_feed(link, 1u, BREDR_PT_POLL, 2u, 1002u); /* central, unambiguous */
    attr_feed(link, 1u, BREDR_PT_DH1, 3u, 1003u);  /* LT_ADDR 1 */
    TEST_ASSERT(link->central_pkts == 1u && link->peripheral_pkts[1] == 1u);

    /* Central POLL in aliased slot 0 (also reads as LT_ADDR 7 in slot 63):
     * the known central wins. */
    attr_feed(link, 1u, BREDR_PT_POLL, 0u, 1064u);
    TEST_ASSERT(link->central_pkts == 2u);
    TEST_ASSERT(link->peripheral_pkts[7] == 0u);

    /* The same POLL stamped a slot early validates at slot 63 as an
     * "LT_ADDR 7 NULL" ghost; it is credited to the central instead. */
    attr_feed(link, 1u, BREDR_PT_POLL, 0u, 1127u);
    TEST_ASSERT(link->central_pkts == 3u);
    TEST_ASSERT(link->peripheral_pkts[7] == 0u);
    free(link);

    /* With no role heard yet, an aliased-slot packet is not attributed. */
    link = attr_link();
    if (!link)
        return;
    attr_feed(link, 1u, BREDR_PT_POLL, 0u, 1000u);
    unsigned long roles = link->central_pkts;
    for (unsigned int lt = 0; lt < BREDR_LT_ADDR_COUNT; lt++)
        roles += link->peripheral_pkts[lt];
    TEST_ASSERT(roles == 0u);
    TEST_ASSERT(link->total_packets == 1u);
    free(link);
}

/* --- signal evidence (EDR verdict / payload presence) --------------------- */

/* The signal evidence a correct classifier gives for TYPE @p t on a link
 * that does (@p edr) or does not use EDR. */
static void sig_truth(uint8_t t, bool edr, receiver_phy_t *phy, uint8_t *pres)
{
    *pres = t <= BREDR_PT_POLL ? EDR_PAYLOAD_ABSENT : EDR_PAYLOAD_PRESENT;
    *phy = edr ? bredr_edr_type_phy(t) : RECEIVER_PHY_BR;
}

/* Like syn_build, with signal evidence: correct, except @p fault_pct % of
 * packets get a random verdict. @p edr picks an EDR link's TYPE mix. */
static void sig_build(bredr_frame_t frames[SYN_COUNT], uint32_t seed, bool edr,
                      unsigned int fault_pct)
{
    static const uint8_t br_types[] = {BREDR_PT_NULL, BREDR_PT_DH1, BREDR_PT_DM1,
                                       BREDR_PT_DH3, BREDR_PT_DH5};
    /* NULL, DM1, 2-DH1, 3-DH1, 2-DH3, 3-DH3 */
    static const uint8_t edr_types[] = {0x0, 0x3, 0x4, 0x8, 0xA, 0xB};
    static const receiver_phy_t any_phy[] = {RECEIVER_PHY_UNKNOWN, RECEIVER_PHY_BR,
                                             RECEIVER_PHY_EDR, RECEIVER_PHY_EDR_2M,
                                             RECEIVER_PHY_EDR_3M};
    for (int k = 0; k < SYN_COUNT; k++)
    {
        uint32_t r = test_lcg_next(&seed);
        uint8_t t = edr ? edr_types[(r >> 3) % 6u] : br_types[(r >> 3) % 5u];
        bredr_frame_t *f = &frames[k];
        memset(f, 0, sizeof(*f));
        f->has_header = 1u;
        f->header_raw = test_encode_header(
            (uint8_t)(1u + r % 7u), t, (uint8_t)((r >> 8) & 1u),
            (uint8_t)((r >> 9) & 1u), (uint8_t)((r >> 10) & 1u), SYN_UAP,
            (uint8_t)(k & 0x3F));
        sig_truth(t, edr, &f->phy, &f->payload_presence);
        uint32_t q = test_lcg_next(&seed);
        if ((q >> 8) % 100u < fault_pct)
        {
            f->phy = any_phy[(q >> 16) % 5u];
            f->payload_presence = (uint8_t)((q >> 20) % 3u);
        }
    }
}

static void strip_evidence(bredr_frame_t frames[SYN_COUNT])
{
    for (int k = 0; k < SYN_COUNT; k++)
    {
        frames[k].phy = RECEIVER_PHY_UNKNOWN;
        frames[k].payload_presence = EDR_PAYLOAD_UNKNOWN;
    }
}

/* Correct evidence mostly removes wrong candidates: the right UAP, sooner on
 * many links. It is not strictly monotonic: a DPSK verdict lifts the SCO
 * reserved-header-bits rule for 0x6/0x7 (they are 2-EV3/3-EV3 then; see
 * header_plausible()), so a wrong candidate reading those codes can survive
 * a packet or two longer; that is bounded here. With wrong verdicts mixed
 * in (5%, 20%: the classifier's real rate is ~0.5%), never a wrong UAP
 * (syn_run checks the UAP and tracking). Two strikes failed this at 2%. */
static void test_signal_evidence(void)
{
    static bredr_frame_t with[SYN_COUNT], without[SYN_COUNT];
    for (int edr = 0; edr <= 1; edr++)
    {
        int sooner = 0, later = 0;
        for (uint32_t seed = 1; seed <= 40; seed++)
        {
            sig_build(with, seed * 104729u, edr, 0u);
            memcpy(without, with, sizeof(with));
            strip_evidence(without);
            uint8_t u1 = 0, u2 = 0;
            int a = syn_run(with, -1, &u1);
            int b = syn_run(without, -1, &u2);
            CHECK(a > 0 && u1 == SYN_UAP, "%s seed %u: evidence run: %d %02X",
                  edr ? "EDR" : "BR", seed, a, u1);
            CHECK(b < 0 || (a > 0 && a <= b + 2), "%s seed %u: evidence %d vs %d packets",
                  edr ? "EDR" : "BR", seed, a, b);
            if (a > 0 && (b < 0 || a < b))
                sooner++;
            if (a > 0 && b > 0 && a > b)
                later++;
        }
        CHECK(later <= 4, "%s link: evidence later on %d/40", edr ? "EDR" : "BR", later);
        printf("signal evidence (%s link): sooner on %d/40\n", edr ? "EDR" : "BR",
               sooner);
        CHECK(sooner > 0, "%s link: evidence never helped", edr ? "EDR" : "BR");

        for (unsigned int pct = 5u; pct <= 20u; pct += 15u)
            for (uint32_t seed = 1; seed <= 300; seed++)
            {
                sig_build(with, seed * 7919u + pct, edr, pct);
                uint8_t u = 0;
                int a = syn_run(with, -1, &u);
                CHECK(a < 0 || u == SYN_UAP, "%s %u%% faults seed %u: UAP %02X",
                      edr ? "EDR" : "BR", pct, seed, u);
            }
    }
}

/* Feed frames[0..n) straight to recovery (slot k = frame k). */
static void sig_feed(bredr_link_t *link, const bredr_frame_t *frames, int n)
{
    for (int k = 0; k < n; k++)
    {
        bredr_event_t ev;
        memset(&ev, 0, sizeof(ev));
        ev.meta.radio_sample_rate_hz = 3200u;
        ev.meta.radio_start_sample_index = 2u * (uint64_t)k;
        ev.frame = frames[k];
        bredr_link_add_packet(link, &ev);
    }
}

/* One contradiction never prunes; evidence that fits no candidate is
 * ignored outright. */
static void test_signal_strike_rules(void)
{
    static bredr_frame_t f[2];
    bredr_link_t *ref = malloc(sizeof(*ref)), *link = malloc(sizeof(*link));
    TEST_ASSERT(ref && link);
    if (!ref || !link)
    {
        free(ref);
        free(link);
        return;
    }
    memset(f, 0, sizeof(f));
    for (int k = 0; k < 2; k++)
    {
        f[k].has_header = 1u;
        f[k].header_raw = test_encode_header(1u, BREDR_PT_NULL, 0u, 1u, 0u, SYN_UAP,
                                             (uint8_t)k);
    }
    bredr_link_init(ref, SYN_LAP);
    sig_feed(ref, f, 2);

    /* A false EDR verdict on the NULL: one strike for the true candidate,
     * which survives; the surviving set is the same as without it. */
    f[1].phy = RECEIVER_PHY_EDR;
    bredr_link_init(link, SYN_LAP);
    sig_feed(link, f, 2);
    TEST_ASSERT(memcmp(ref->recovery_candidates, link->recovery_candidates,
                       sizeof(ref->recovery_candidates)) == 0);
    unsigned int struck = 0u;
    for (int c = 0; c < BREDR_CLK6_CANDIDATES; c++)
        struck += link->recovery_strikes[c];
    TEST_ASSERT(struck > 0u);

    /* EDR and no payload at once fits no TYPE: ignored, no strikes. */
    f[1].payload_presence = EDR_PAYLOAD_ABSENT;
    bredr_link_init(link, SYN_LAP);
    sig_feed(link, f, 2);
    TEST_ASSERT(memcmp(ref->recovery_candidates, link->recovery_candidates,
                       sizeof(ref->recovery_candidates)) == 0);
    struck = 0u;
    for (int c = 0; c < BREDR_CLK6_CANDIDATES; c++)
        struck += link->recovery_strikes[c];
    TEST_ASSERT(struck == 0u);
    free(ref);
    free(link);
}

/* Feed like attr_feed, with signal evidence. */
static void attr_feed_sig(bredr_link_t *link, uint8_t lt, uint8_t type,
                          uint8_t true_clk6, uint32_t rx, receiver_phy_t phy,
                          uint8_t presence)
{
    bredr_event_t ev;
    memset(&ev, 0, sizeof(ev));
    ev.meta.radio_sample_rate_hz = 1600u;
    ev.meta.radio_start_sample_index = rx;
    ev.meta.rssi_dbr = -40.0f;
    ev.frame.has_header = 1u;
    ev.frame.phy = phy;
    ev.frame.payload_presence = presence;
    ev.frame.header_raw = test_encode_header(lt, type, 1u, 0u, 1u, ATTR_UAP, true_clk6);
    bredr_link_add_packet(link, &ev);
}

/* A +-1 drift hit whose TYPE the signal contradicts is not drift. */
static void test_signal_drift(void)
{
    bredr_link_t *link = attr_link();
    if (!link)
        return;
    /* Sent in slot 11, stamped at slot 10: a +1 hit, a DH1. */
    attr_feed_sig(link, 1u, BREDR_PT_DH1, 11u, 1010u, RECEIVER_PHY_UNKNOWN,
                  EDR_PAYLOAD_UNKNOWN);
    TEST_ASSERT(link->drift_candidate == 1);
    free(link);

    link = attr_link();
    if (!link)
        return;
    attr_feed_sig(link, 1u, BREDR_PT_DH1, 11u, 1010u, RECEIVER_PHY_UNKNOWN,
                  EDR_PAYLOAD_ABSENT); /* a DH1 always has a payload */
    TEST_ASSERT(link->drift_candidate == 0);
    free(link);
}

/* At an aliased slot, the reading whose TYPE fits the signal is credited
 * even with no role heard yet. */
static void test_signal_alias_attribution(void)
{
    /* A 2-DH1 from the central in slot 0; read at slot 63 it is another
     * TYPE from LT_ADDR 7. */
    bredr_frame_t f;
    memset(&f, 0, sizeof(f));
    f.has_header = 1u;
    f.header_raw = test_encode_header(1u, 0x4u, 1u, 0u, 1u, ATTR_UAP, 0u);
    bredr_decoded_header_t alias;
    TEST_ASSERT(bredr_header_decode(&f, 63u, BREDR_HEADER_FEC_TOLERANT, &alias) >= 0);
    TEST_ASSERT(!bredr_type_fits_signal(alias.type, RECEIVER_PHY_EDR_2M,
                                        EDR_PAYLOAD_PRESENT));

    bredr_link_t *link = attr_link();
    if (!link)
        return;
    attr_feed_sig(link, 1u, 0x4u, 0u, 1000u, RECEIVER_PHY_EDR_2M, EDR_PAYLOAD_PRESENT);
    TEST_ASSERT(link->central_pkts == 1u);
    TEST_ASSERT(link->peripheral_pkts[7] == 0u);
    free(link);
}

/* --- slot phase ----------------------------------------------------------- */

/* Rate giving 1000 samples per slot, so sub-slot phases are exact. */
#define PH_RATE   1600000u
#define PH_UAP    0xC5u

/* Header-only central packet in piconet slot @p slot (CLK1-6 = slot & 63),
 * received at receiver slot @p slot + @p phase_milli / 1000. */
static void ph_event(bredr_event_t *ev, uint32_t slot, int phase_milli,
                     uint8_t type)
{
    memset(ev, 0, sizeof(*ev));
    ev->meta.radio_sample_rate_hz = PH_RATE;
    ev->meta.radio_start_sample_index = (uint64_t)slot * 1000u + (uint64_t)phase_milli;
    ev->meta.rssi_dbr = -40.0f;
    ev->frame.has_header = 1u;
    ev->frame.header_raw = test_encode_header(1u, type, 1u, (slot >> 4) & 1u,
                                              (slot >> 5) & 1u, PH_UAP,
                                              (uint8_t)(slot & 0x3Fu));
}

/* Packets jittering across a rounding edge keep one link slot each, and a
 * slow drift through whole slots keeps the slot count continuous. */
static void test_slot_phase_rounding(void)
{
    bredr_link_t *link = malloc(sizeof(*link));
    TEST_ASSERT(link != NULL);
    if (!link)
        return;
    static const int edges[] = {500, 750};
    for (unsigned int e = 0; e < 2u; e++)
    {
        bredr_link_init(link, SYN_LAP);
        bredr_event_t ev;
        uint32_t first = 0u;
        for (uint32_t i = 0; i < 40u; i++)
        {
            ph_event(&ev, 1000u + 6u * i, edges[e] + ((i & 1u) ? 1 : -1),
                     BREDR_PT_POLL);
            bredr_link_add_packet(link, &ev);
            if (i == 0u)
                first = link->last_slot;
            CHECK(link->last_slot == first + 6u * i,
                  "edge %d packet %u: slot %u, want %u", edges[e], i,
                  link->last_slot, first + 6u * i);
        }
    }

    /* Drift: +2 ms per packet against the receiver, 3.5 slots in total. */
    bredr_link_init(link, SYN_LAP);
    uint32_t first = 0u;
    for (uint32_t i = 0; i < 1750u; i++)
    {
        bredr_event_t ev;
        memset(&ev, 0, sizeof(ev));
        ev.meta.radio_sample_rate_hz = PH_RATE;
        ev.meta.radio_start_sample_index = (uint64_t)(1000u + 4u * i) * 1000u + 2u * i;
        ev.frame.has_header = 1u;
        bredr_link_add_packet(link, &ev);
        if (i == 0u)
            first = link->last_slot;
        if (link->last_slot != first + 4u * i)
        {
            CHECK(0, "drift packet %u: slot %u, want %u", i, link->last_slot,
                  first + 4u * i);
            break;
        }
    }
    free(link);
}

/* Acquisition on a piconet sitting on a rounding edge (0.75 was the edge
 * where clkn>>1 and rx_clk_1600 disagreed and pruned the true candidate; 0.5
 * is the plain rx_clk_1600 edge; 0.25 is the control). Varied headers in
 * irregular slots, as in syn_build(), each packet jittering +-1/1000 slot
 * across the edge. */
static void test_acquire_on_rounding_edge(void)
{
    static const uint8_t types[] = {BREDR_PT_NULL, BREDR_PT_DH1, BREDR_PT_DM1,
                                    BREDR_PT_DH3, BREDR_PT_DH5};
    static const int edges[] = {250, 750, 500};
    bredr_link_t *link = malloc(sizeof(*link));
    TEST_ASSERT(link != NULL);
    if (!link)
        return;
    for (unsigned int e = 0; e < 3u; e++)
        for (uint32_t seed = 1; seed <= 8u; seed++)
        {
            bredr_link_init(link, SYN_LAP);
            uint32_t r = seed, slot = 5000u;
            int locked = -1;
            for (int i = 0; i < 300 && locked < 0; i++)
            {
                r = test_lcg_next(&r);
                slot += 1u + (r >> 16) % 3u;
                bredr_event_t ev;
                memset(&ev, 0, sizeof(ev));
                ev.meta.radio_sample_rate_hz = PH_RATE;
                ev.meta.radio_start_sample_index =
                    (uint64_t)slot * 1000u + (uint64_t)(edges[e] + ((i & 1) ? 1 : -1));
                ev.frame.has_header = 1u;
                ev.frame.header_raw = test_encode_header(
                    (uint8_t)(1u + r % 7u), types[(r >> 3) % 5u], (uint8_t)((r >> 8) & 1u),
                    (uint8_t)((r >> 9) & 1u), (uint8_t)((r >> 10) & 1u), PH_UAP,
                    (uint8_t)(slot & 0x3Fu));
                bredr_link_add_packet(link, &ev);
                if (link->uap_valid && link->clk_known)
                    locked = i;
            }
            CHECK(locked >= 0, "edge %d seed %u: no lock", edges[e], seed);
            if (locked < 0)
                continue;
            CHECK(link->uap == PH_UAP, "edge %d seed %u: locked UAP %02X",
                  edges[e], seed, link->uap);
            CHECK(bredr_link_central_clk_1_6(link, link->last_slot) == (slot & 0x3Fu),
                  "edge %d seed %u: CLK1-6 %u, want %u", edges[e], seed,
                  bredr_link_central_clk_1_6(link, link->last_slot), slot & 0x3Fu);
        }
    free(link);
}

int main(void)
{
    size_t n = sizeof(golden_cases) / sizeof(golden_cases[0]);
    for (size_t i = 0; i < n; i++)
        if (golden_cases[i].n > 0)
            run_case(&golden_cases[i]);
    test_esco_headers_acquire();
    test_unverifiable_frames_are_neutral();
    test_dm_crc_confirms();
    test_alias_attribution();
    test_signal_evidence();
    test_signal_strike_rules();
    test_signal_drift();
    test_signal_alias_attribution();
    test_slot_phase_rounding();
    test_acquire_on_rounding_edge();

    return test_finish("test_recovery");
}
