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
    test_unverifiable_frames_are_neutral();
    test_dm_crc_confirms();
    test_alias_attribution();
    test_slot_phase_rounding();
    test_acquire_on_rounding_edge();

    return test_finish("test_recovery");
}
