/**
 * @file test_bredr_link_types.c
 * @brief Per-LT_ADDR packet-type counters and eSCO detection on a tracked
 *        BR/EDR link (bredr_link_t.type_counts, bredr_link_esco_state()).
 *
 * Synthetic piconets on a link locked at a known clock: header-only packets
 * whose TYPE, LT_ADDR and SEQN are chosen per slot, with the signal's PHY
 * verdict the receiver would give.
 */

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "bredr_codec.h"
#include "bredr_link.h"
#include "bredr_test_frames.h"
#include "test_assert.h"
#include "test_util.h"

#define T_LAP 0x2B3C4Du
#define T_UAP 0x47u
/* bredr_link_set_uap(link, T_UAP, 0, T_BASE): receiver slot T_BASE is
 * central CLK1-6 0. */
#define T_BASE 1000u

static bredr_link_t *new_link(void)
{
    bredr_link_t *link = malloc(sizeof(*link));
    TEST_ASSERT(link != NULL);
    if (link)
    {
        bredr_link_init(link, T_LAP);
        bredr_link_set_uap(link, T_UAP, 0u, T_BASE);
    }
    return link;
}

/* Expected counters, filled alongside the link's. */
static uint32_t s_expect[BREDR_LT_ADDR_COUNT][2][BREDR_PKT_KEYS];

/* Feed a header-only packet at receiver slot @p rx (its true slot; the
 * central sends in even CLK1). Packets on aliased CLK1-6 slots are skipped:
 * their attribution depends on roles already heard, not on this test. */
static void feed(bredr_link_t *link, uint32_t rx, uint8_t lt, uint8_t type,
                 uint8_t seqn, receiver_phy_t phy)
{
    uint8_t clk6 = (uint8_t)((rx - T_BASE) & 0x3Fu);
    if (bredr_clk6_alias(clk6) >= 0)
        return;
    bredr_event_t ev;
    memset(&ev, 0, sizeof(ev));
    ev.meta.radio_sample_rate_hz = 1600u; /* one sample per slot */
    ev.meta.radio_start_sample_index = rx;
    ev.meta.rssi_dbr = -40.0f;
    ev.frame.has_header = 1u;
    ev.frame.phy = phy;
    ev.frame.header_raw = test_encode_header(lt, type, 1u, 1u, seqn, T_UAP, clk6);
    bredr_link_add_packet(link, &ev);

    bool edr = bredr_phy_is_edr(phy) && bredr_edr_type_phy(type) != RECEIVER_PHY_BR;
    s_expect[lt][clk6 & 1u][(type & 0x0Fu) + (edr ? 16u : 0u)]++;
}

static void check_counts(const bredr_link_t *link)
{
    TEST_ASSERT(memcmp(link->type_counts, s_expect, sizeof(s_expect)) == 0);
}

static void test_key_names(void)
{
    TEST_ASSERT(strcmp(bredr_packet_key_name(0x00u, false), "NULL") == 0);
    TEST_ASSERT(strcmp(bredr_packet_key_name(0x03u, false), "DM1") == 0);
    TEST_ASSERT(strcmp(bredr_packet_key_name(0x07u, false), "HV3") == 0);
    TEST_ASSERT(strcmp(bredr_packet_key_name(0x07u, true), "EV3") == 0);
    TEST_ASSERT(strcmp(bredr_packet_key_name(0x0Du, false), "EV5") == 0);
    TEST_ASSERT(strcmp(bredr_packet_key_name(0x14u, false), "2-DH1") == 0);
    TEST_ASSERT(strcmp(bredr_packet_key_name(0x16u, true), "2-EV3") == 0);
    TEST_ASSERT(strcmp(bredr_packet_key_name(0x17u, true), "3-EV3") == 0);
    TEST_ASSERT(strcmp(bredr_packet_key_name(0x1Fu, false), "3-DH5") == 0);
}

/* LT_ADDR 1: ACL (2-DH1 / DM1 / POLL / NULL). LT_ADDR 2: eSCO 2-EV3 every
 * 12 slots, a retransmission two slots later on every 4th payload.
 * @p drop_pct of the eSCO packets are missed (channels not covered). */
static void run_acl_plus_esco(unsigned int drop_pct, uint32_t seed)
{
    memset(s_expect, 0, sizeof(s_expect));
    bredr_link_t *link = new_link();
    if (!link)
        return;
    for (uint32_t k = 0; k < 300u; k++)
    {
        uint32_t base = T_BASE + 2u + 12u * k;
        uint8_t seqn = (uint8_t)(k & 1u);
        bool keep = test_lcg_next(&seed) % 100u >= drop_pct;
        bool keep_retx = test_lcg_next(&seed) % 100u >= drop_pct;
        if (keep)
        {
            feed(link, base, 2u, 0x6u, seqn, RECEIVER_PHY_EDR_2M);
            feed(link, base + 1u, 2u, 0x6u, seqn, RECEIVER_PHY_EDR_2M);
        }
        if ((k % 4u) == 3u && keep_retx)
        {
            feed(link, base + 2u, 2u, 0x6u, seqn, RECEIVER_PHY_EDR_2M);
            feed(link, base + 3u, 2u, 0x6u, seqn, RECEIVER_PHY_EDR_2M);
        }
        feed(link, base + 4u, 1u, 0x4u, seqn, RECEIVER_PHY_EDR_2M); /* 2-DH1 */
        feed(link, base + 5u, 1u, BREDR_PT_DM1, seqn, RECEIVER_PHY_BR);
        feed(link, base + 6u, 1u, BREDR_PT_POLL, 0u, RECEIVER_PHY_BR);
        feed(link, base + 7u, 1u, BREDR_PT_NULL, 0u, RECEIVER_PHY_BR);
    }
    check_counts(link);

    unsigned int tesco = 99u;
    CHECK(bredr_link_esco_state(link, 2u, &tesco) == BREDR_ESCO_YES,
          "LT_ADDR 2 is eSCO (drop %u%%)", drop_pct);
    CHECK(tesco == 12u, "Tesco 12, got %u (drop %u%%)", tesco, drop_pct);
    CHECK(bredr_link_esco_state(link, 1u, &tesco) == BREDR_ESCO_NONE && tesco == 0u,
          "LT_ADDR 1 is ACL (drop %u%%)", drop_pct);
    TEST_ASSERT(bredr_link_esco_state(link, 0u, NULL) == BREDR_ESCO_NONE);
    free(link);
}

/* 0x7 at basic rate: HV3 with ACL on the same LT_ADDR (SCO), HV3 alone
 * with SEQN fixed (undetermined), EV3 with SEQN alternating (eSCO). */
static void test_hv3_ev3(void)
{
    for (int c = 0; c < 3; c++)
    {
        memset(s_expect, 0, sizeof(s_expect));
        bredr_link_t *link = new_link();
        if (!link)
            return;
        for (uint32_t k = 0; k < 200u; k++)
        {
            uint32_t base = T_BASE + 2u + 6u * k;
            uint8_t seqn = c == 2 ? (uint8_t)(k & 1u) : 0u;
            feed(link, base, 1u, BREDR_PT_HV3, seqn, RECEIVER_PHY_BR);
            feed(link, base + 1u, 1u, BREDR_PT_HV3, seqn, RECEIVER_PHY_BR);
            if (c == 0 && (k % 2u) == 0u)
            {
                feed(link, base + 2u, 1u, BREDR_PT_DM1, 0u, RECEIVER_PHY_BR);
                feed(link, base + 3u, 1u, BREDR_PT_DM1, 0u, RECEIVER_PHY_BR);
            }
        }
        check_counts(link);
        unsigned int tesco = 0u;
        bredr_esco_state_t st = bredr_link_esco_state(link, 1u, &tesco);
        static const bredr_esco_state_t want[3] = {
            BREDR_ESCO_NONE, BREDR_ESCO_SCO_OR_ESCO, BREDR_ESCO_YES};
        CHECK(st == want[c], "case %d: state %d, want %d", c, (int)st, (int)want[c]);
        if (c == 2)
            CHECK(tesco == 6u, "EV3 Tesco 6, got %u", tesco);
        free(link);
    }
}

/* A new UAP (recovery picked a different one) starts the counters over. */
static void test_reset_on_uap_change(void)
{
    memset(s_expect, 0, sizeof(s_expect));
    bredr_link_t *link = new_link();
    if (!link)
        return;
    feed(link, T_BASE + 2u, 1u, BREDR_PT_DM1, 0u, RECEIVER_PHY_BR);
    feed(link, T_BASE + 3u, 1u, BREDR_PT_DM1, 0u, RECEIVER_PHY_BR);
    check_counts(link);
    TEST_ASSERT(link->type_counts[1][0][BREDR_PT_DM1] == 1u &&
                link->type_counts[1][1][BREDR_PT_DM1] == 1u);
    link->uap = (uint8_t)(T_UAP ^ 0x11u); /* as after a reset to another UAP */
    TEST_ASSERT(bredr_link_esco_state(link, 1u, NULL) == BREDR_ESCO_NONE);
    free(link);
}

/* Packets the link cannot dewhiten are Unidentified; the piconet RSSI keeps
 * taking every packet once the clock is tracked. */
static void test_unidentified_and_rssi(void)
{
    memset(s_expect, 0, sizeof(s_expect));
    bredr_link_t *link = malloc(sizeof(*link));
    TEST_ASSERT(link != NULL);
    if (!link)
        return;
    bredr_link_init(link, T_LAP); /* no clock: headers stay whitened */
    for (uint32_t k = 0; k < 5u; k++)
    {
        bredr_event_t ev;
        memset(&ev, 0, sizeof(ev));
        ev.meta.radio_sample_rate_hz = 1600u;
        ev.meta.radio_start_sample_index = T_BASE + 2u + 2u * k;
        ev.meta.rssi_dbr = -40.0f;
        ev.frame.has_header = 1u;
        ev.frame.header_raw = test_encode_header(1u, BREDR_PT_DM1, 1u, 1u, 0u, T_UAP,
                                                 (uint8_t)(2u + 2u * k));
        bredr_link_add_packet(link, &ev);
    }
    unsigned long typed = 0u;
    for (unsigned int lt = 0; lt < BREDR_LT_ADDR_COUNT; lt++)
        for (unsigned int k = 0; k < BREDR_PKT_KEYS; k++)
            typed += link->type_counts[lt][0][k] + link->type_counts[lt][1][k];
    CHECK(link->unidentified_pkts + typed == 5u && link->unidentified_pkts >= 1u,
          "untracked: %lu unidentified, %lu typed", link->unidentified_pkts, typed);

    /* Tracked: typed, not unidentified, and the piconet RSSI still moves. */
    bredr_link_set_uap(link, T_UAP, 0u, T_BASE);
    unsigned long unid = link->unidentified_pkts;
    size_t rssi_before = link->combined_rssi_track.count;
    feed(link, T_BASE + 100u, 1u, BREDR_PT_DM1, 0u, RECEIVER_PHY_BR);
    feed(link, T_BASE + 101u, 1u, BREDR_PT_DM1, 0u, RECEIVER_PHY_BR);
    TEST_ASSERT(link->unidentified_pkts == unid);
    TEST_ASSERT(link->type_counts[1][0][BREDR_PT_DM1] >= 1u);
    CHECK(link->combined_rssi_track.count == rssi_before + 2u,
          "piconet RSSI after lock: %zu -> %zu", rssi_before,
          link->combined_rssi_track.count);

    /* A replaced UAP turns its typed packets into Unidentified ones. */
    unsigned long before = link->unidentified_pkts + link->typed_total;
    link->uap = (uint8_t)(T_UAP ^ 0x11u);
    bredr_link_set_uap(link, link->uap, 0u, T_BASE);
    feed(link, T_BASE + 102u, 1u, BREDR_PT_DM1, 0u, RECEIVER_PHY_BR); /* fails: other UAP */
    unsigned long typed_now = 0u;
    for (unsigned int lt = 0; lt < BREDR_LT_ADDR_COUNT; lt++)
        for (unsigned int k = 0; k < BREDR_PKT_KEYS; k++)
            typed_now += link->type_counts[lt][0][k] + link->type_counts[lt][1][k];
    CHECK(link->unidentified_pkts + typed_now >= before,
          "no packet lost from the pie: %lu + %lu < %lu", link->unidentified_pkts,
          typed_now, before);
    free(link);
}

int main(void)
{
    test_key_names();
    run_acl_plus_esco(0u, 1u);
    for (uint32_t seed = 1; seed <= 20u; seed++)
        run_acl_plus_esco(50u, seed);
    test_hv3_ev3();
    test_reset_on_uap_change();
    test_unidentified_and_rssi();
    return test_finish("test_bredr_link_types");
}
