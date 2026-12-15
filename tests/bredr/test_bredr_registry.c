/**
 * @file test_bredr_registry.c
 * @brief Coverage for the BR/EDR link + registry layer (previously untested).
 *
 * Covers: link init (LAP masking, GIAC/LIAC DCI preset), set_uap +
 * central-clock math, queue overflow, registry NULL/rate guards,
 * pending-gate promotion, full UAP acquisition through registry_submit
 * (golden vectors), member device rows materialized from tracked packets,
 * idle-reset on LAP silence, inquiry connection labelling, and the
 * get_connections/get_devices getters.
 */

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "bredr_link.h"
#include "bredr_display.h"
#include "bredr_registry.h"
#include "device_models.h"
#include "receive_event_models.h"
#include "golden_vectors.h"
#include "test_assert.h"

#define TEST_LAP 0xABCDEFu

static void make_event(bredr_event_t *ev, uint32_t lap, uint32_t clkn,
                       int has_header, uint64_t header_raw)
{
    memset(ev, 0, sizeof(*ev));
    ev->meta.radio_sample_rate_hz = 3200u;
    ev->meta.radio_start_sample_index = clkn; /* 3200 Hz: index == clkn */
    ev->frame.lap = lap & 0xFFFFFFu;
    ev->frame.has_header = (uint8_t)(has_header ? 1 : 0);
    ev->frame.header_raw = header_raw;
}

static void test_link_init(void)
{
    bredr_link_t *link = malloc(sizeof(*link));
    TEST_ASSERT(link != NULL);
    if (!link)
        return;

    bredr_link_init(link, TEST_LAP);
    TEST_ASSERT((link->lap & 0xFFFFFFu) == TEST_LAP);
    TEST_ASSERT(link->tracking_state == -1);
    TEST_ASSERT(link->uap_valid == 0);

    /* 24-bit masking. */
    bredr_link_init(link, 0x1FFFFFFu);
    TEST_ASSERT(link->lap == 0xFFFFFFu);

    /* Inquiry LAPs preset the well-known DCI UAP. */
    bredr_link_init(link, BREDR_LAP_GIAC);
    TEST_ASSERT(link->uap == BREDR_DCI && link->uap_valid == 1);
    bredr_link_init(link, BREDR_LAP_LIAC);
    TEST_ASSERT(link->uap == BREDR_DCI && link->uap_valid == 1);

    bredr_link_init(NULL, TEST_LAP); /* must not crash */
    free(link);
}

static void test_link_uap_clock(void)
{
    bredr_link_t *link = malloc(sizeof(*link));
    TEST_ASSERT(link != NULL);
    if (!link)
        return;
    bredr_link_init(link, TEST_LAP);

    /* Full solve: central_clk(rx) must round-trip the solved clock. */
    bredr_link_set_uap(link, 0x47u, 10u, 100u);
    TEST_ASSERT(link->clk_known == 1);
    TEST_ASSERT(bredr_link_central_clk_1_6(link, 100u) == 10u);
    TEST_ASSERT(bredr_link_central_clk_1_6(link, 101u) == 11u);

    /* NULL guards. */
    bredr_link_set_uap(NULL, 0u, 0u, 0u);
    TEST_ASSERT(bredr_link_central_clk_1_6(NULL, 0u) == 0u);
    TEST_ASSERT(bredr_link_add_packet(NULL, NULL) == 0);

    bredr_event_t ev;
    make_event(&ev, TEST_LAP, 0u, 0, 0u);
    TEST_ASSERT(bredr_link_add_packet(NULL, &ev) == 0);
    TEST_ASSERT(bredr_link_add_packet(link, NULL) == 0);

    free(link);
}

static void test_link_queue_overflow(void)
{
    bredr_link_t *link = malloc(sizeof(*link));
    TEST_ASSERT(link != NULL);
    if (!link)
        return;
    bredr_link_init(link, TEST_LAP);

    bredr_event_t ev;
    for (uint32_t i = 0u; i < BREDR_LINK_QUEUE_SIZE + 2u; i++)
    {
        make_event(&ev, TEST_LAP, i * 2u, 0, 0u);
        bredr_link_add_packet(link, &ev);
    }
    TEST_ASSERT(link->queue_fill == BREDR_LINK_QUEUE_SIZE);
    TEST_ASSERT(link->total_packets == BREDR_LINK_QUEUE_SIZE + 2u);
    free(link);
}

static void test_registry_guards_and_gate(void)
{
    bredr_registry_t r;
    bredr_registry_config_t cfg;
    bredr_event_t ev;

    memset(&cfg, 0, sizeof(cfg));
    cfg.idle_reset_clkn = 0u; /* disable idle reset for this subtest */
    cfg.promote_threshold = 2u;
    bredr_registry_init(&r, &cfg);

    /* NULL / bad-input guards. */
    TEST_ASSERT(bredr_registry_submit(NULL, &ev, NULL, NULL) == -1);
    TEST_ASSERT(bredr_registry_submit(&r, NULL, NULL, NULL) == -1);
    make_event(&ev, TEST_LAP, 0u, 0, 0u);
    ev.meta.radio_sample_rate_hz = 0u;
    TEST_ASSERT(bredr_registry_submit(&r, &ev, NULL, NULL) == -1);
    ev.meta.radio_sample_rate_hz = 3200u;

    /* Pending gate: first sighting tallies but creates nothing. */
    TEST_ASSERT(bredr_registry_submit(&r, &ev, NULL, NULL) == 0);
    bredr_connection_snapshot_t conns[4];
    TEST_ASSERT(bredr_registry_get_connections(&r, conns, 4u) == 0u);

    /* Second sighting promotes to a real connection. */
    ev.meta.radio_start_sample_index = 2u;
    TEST_ASSERT(bredr_registry_submit(&r, &ev, NULL, NULL) == 0);
    TEST_ASSERT(bredr_registry_get_connections(&r, conns, 4u) == 1u);
    TEST_ASSERT(conns[0].lap == TEST_LAP);

    /* Getter guards. */
    TEST_ASSERT(bredr_registry_get_connections(&r, NULL, 4u) == 0u);
    TEST_ASSERT(bredr_registry_get_connections(&r, conns, 0u) == 0u);
    bredr_device_snapshot_t devs[4];
    TEST_ASSERT(bredr_registry_get_devices(&r, NULL, 4u) == 0u);
    TEST_ASSERT(bredr_registry_get_devices(&r, devs, 0u) == 0u);

    bredr_registry_free(&r);
}

/* Find the first golden case with the given UAP and n. */
static const golden_case_t *find_case(uint8_t uap, int n)
{
    size_t count = sizeof(golden_cases) / sizeof(golden_cases[0]);
    for (size_t i = 0u; i < count; i++)
        if (golden_cases[i].n == n && golden_cases[i].uap == uap)
            return &golden_cases[i];
    return NULL;
}

static void submit_golden(bredr_registry_t *r, const golden_packet_t *p,
                          uint32_t clkn, float rssi)
{
    bredr_event_t ev;
    make_event(&ev, TEST_LAP, clkn, 1, p->header_raw);
    unsigned int nb = (p->air_payload_bits + 7u) / 8u;
    if (nb > sizeof(ev.frame.air_payload))
        nb = sizeof(ev.frame.air_payload);
    memcpy(ev.frame.air_payload, p->air_payload, nb);
    ev.frame.air_payload_bits = p->air_payload_bits;
    ev.meta.rssi_dbr = rssi;
    TEST_ASSERT(bredr_registry_submit(r, &ev, NULL, NULL) == 0);
}

static void test_registry_acquire_and_idle_reset(void)
{
    const golden_case_t *c = find_case(0x47u, 12);
    TEST_ASSERT(c != NULL);
    if (!c)
        return;

    bredr_registry_t r;
    bredr_registry_init(&r, NULL); /* defaults: threshold 1, idle 16384 */

    for (int k = 0; k < c->n; k++)
        submit_golden(&r, &c->pkts[k], c->pkts[k].clkn, NAN);

    /* Acquisition through the registry must converge on the golden UAP. */
    bredr_connection_snapshot_t conns[4];
    TEST_ASSERT(bredr_registry_get_connections(&r, conns, 4u) == 1u);
    TEST_ASSERT(conns[0].uap_valid == 1);
    TEST_ASSERT(conns[0].uap == 0x47u);
    TEST_ASSERT(conns[0].clk_known == 1);
    TEST_ASSERT(strcmp(conns[0].label, "connection") == 0);
    TEST_ASSERT(strcmp(conns[0].addr_str, "0x47ABCDEF") == 0);

    /* Replaying the same packets 128 CLKN ticks (64 slots) per pass later
     * keeps every CLK1-6 unchanged, so the tracked clock validates them and
     * they are attributed to member rows (central / peripheral LT_ADDR). */
    uint32_t first_clkn = c->pkts[0].clkn;
    uint32_t span = c->pkts[c->n - 1].clkn - first_clkn;
    uint32_t shift = (span / 128u + 1u) * 128u;
    for (int k = 0; k < c->n; k++)
        submit_golden(&r, &c->pkts[k], c->pkts[k].clkn + shift, -40.0f);

    bredr_device_snapshot_t devs[16];
    size_t nd = bredr_registry_get_devices(&r, devs, 16u);
    TEST_ASSERT(nd >= 1u);
    for (size_t i = 0; i < nd; i++)
    {
        TEST_ASSERT(devs[i].connection_id == conns[0].id);
        TEST_ASSERT(devs[i].lap == TEST_LAP);
        TEST_ASSERT(devs[i].total_packets >= 1u);
        TEST_ASSERT(devs[i].rssi_valid && devs[i].rssi_db < -39.0f);
        if (devs[i].lt_addr == BREDR_DEVICE_LT_CENTRAL)
            TEST_ASSERT(strcmp(devs[i].label, "Central") == 0);
        else
            TEST_ASSERT(devs[i].lt_addr < 8u);
    }
    TEST_ASSERT(bredr_registry_get_connections(&r, conns, 4u) == 1u);

    /* LAP silence beyond the idle window resets recovery (uap_valid clears;
     * the sticky display UAP in `uap` is preserved by design). */
    uint32_t last_clkn = c->pkts[c->n - 1].clkn + shift;
    bredr_event_t ev;
    make_event(&ev, TEST_LAP, last_clkn + 100000u, 0, 0u);
    TEST_ASSERT(bredr_registry_submit(&r, &ev, NULL, NULL) == 0);
    TEST_ASSERT(bredr_registry_get_connections(&r, conns, 4u) == 1u);
    TEST_ASSERT(conns[0].uap_valid == 0);
    TEST_ASSERT(conns[0].uap == 0x47u);

    bredr_registry_free(&r);
}

/* Per-piconet PHY counters: untracked packets count by the signal's
 * verdict; once the clock is tracked the header TYPE refines it (the EDR
 * rate, or BR for always-GFSK types). */
static void test_registry_phy_counts(void)
{
    bredr_registry_t r;
    bredr_registry_init(&r, NULL);
    static const receiver_phy_t verdicts[] = {
        RECEIVER_PHY_BR, RECEIVER_PHY_BR, RECEIVER_PHY_EDR_3M,
        RECEIVER_PHY_EDR_3M, RECEIVER_PHY_EDR_3M, RECEIVER_PHY_UNKNOWN,
        RECEIVER_PHY_EDR,
    };
    bredr_event_t ev;
    for (unsigned int i = 0; i < sizeof(verdicts) / sizeof(verdicts[0]); i++)
    {
        make_event(&ev, TEST_LAP, 100u + 2u * i, 1, 0x123456789ABull + i);
        ev.frame.phy = verdicts[i];
        TEST_ASSERT(bredr_registry_submit(&r, &ev, NULL, NULL) == 0);
    }
    /* A shortened access code (no header) is not counted. */
    make_event(&ev, TEST_LAP, 200u, 0, 0u);
    TEST_ASSERT(bredr_registry_submit(&r, &ev, NULL, NULL) == 0);

    bredr_connection_snapshot_t conns[4];
    TEST_ASSERT(bredr_registry_get_connections(&r, conns, 4u) == 1u);
    CHECK_U64("phy BR", conns[0].phy_packets[BREDR_LINK_PHY_BR], 2u);
    CHECK_U64("phy 2M", conns[0].phy_packets[BREDR_LINK_PHY_EDR_2M], 0u);
    CHECK_U64("phy 3M", conns[0].phy_packets[BREDR_LINK_PHY_EDR_3M], 3u);
    CHECK_U64("phy EDR", conns[0].phy_packets[BREDR_LINK_PHY_EDR], 1u);
    CHECK_U64("phy ?", conns[0].phy_packets[BREDR_LINK_PHY_UNKNOWN], 1u);
    TEST_ASSERT(conns[0].edr_seen);
    char mix[96];
    bredr_format_phy_mix(&conns[0], mix, sizeof(mix));
    CHECK(strcmp(mix, "BR 2, EDR 3M 3, EDR 1, ? 1") == 0, "mix: %s", mix);
    bredr_registry_free(&r);

    bredr_connection_snapshot_t empty;
    memset(&empty, 0, sizeof(empty));
    bredr_format_phy_mix(&empty, mix, sizeof(mix));
    CHECK(strcmp(mix, "--") == 0, "empty mix: %s", mix);

    /* Tracked: acquire on the golden capture (no signal verdict), then
     * replay it tagged EDR of unknown rate. Each replayed packet becomes BR
     * or EDR 2M/3M by its TYPE; none stays unclassified. */
    const golden_case_t *c = find_case(0x47u, 12);
    TEST_ASSERT(c != NULL);
    if (!c)
        return;
    bredr_registry_init(&r, NULL);
    for (int k = 0; k < c->n; k++)
        submit_golden(&r, &c->pkts[k], c->pkts[k].clkn, NAN);
    uint32_t span = c->pkts[c->n - 1].clkn - c->pkts[0].clkn;
    uint32_t shift = (span / 128u + 1u) * 128u;
    for (int k = 0; k < c->n; k++)
    {
        const golden_packet_t *p = &c->pkts[k];
        make_event(&ev, TEST_LAP, p->clkn + shift, 1, p->header_raw);
        unsigned int nb = (p->air_payload_bits + 7u) / 8u;
        memcpy(ev.frame.air_payload, p->air_payload,
               nb < sizeof(ev.frame.air_payload) ? nb : sizeof(ev.frame.air_payload));
        ev.frame.air_payload_bits = p->air_payload_bits;
        ev.frame.phy = RECEIVER_PHY_EDR; /* rate unknown: TYPE settles it */
        TEST_ASSERT(bredr_registry_submit(&r, &ev, NULL, NULL) == 0);
    }
    TEST_ASSERT(bredr_registry_get_connections(&r, conns, 4u) == 1u);
    const unsigned long *pp = conns[0].phy_packets;
    CHECK_U64("acquire pass unclassified", pp[BREDR_LINK_PHY_UNKNOWN], (uint64_t)c->n);
    CHECK_U64("replay classified",
              pp[BREDR_LINK_PHY_BR] + pp[BREDR_LINK_PHY_EDR_2M] + pp[BREDR_LINK_PHY_EDR_3M],
              (uint64_t)c->n);
    CHECK_U64("replay rate settled", pp[BREDR_LINK_PHY_EDR], 0u);
    printf("golden replay as EDR: BR %lu, 2M %lu, 3M %lu\n", pp[BREDR_LINK_PHY_BR],
           pp[BREDR_LINK_PHY_EDR_2M], pp[BREDR_LINK_PHY_EDR_3M]);
    bredr_registry_free(&r);
}

static void test_registry_inquiry_connection(void)
{
    bredr_registry_t r;
    bredr_registry_init(&r, NULL);

    bredr_event_t ev;
    make_event(&ev, BREDR_LAP_GIAC, 10u, 0, 0u);
    bredr_connection_snapshot_t touched;
    int newest = 0;
    TEST_ASSERT(bredr_registry_submit(&r, &ev, &touched, &newest) == 0);
    TEST_ASSERT(newest == 1);
    TEST_ASSERT(touched.id != 0u);
    TEST_ASSERT(strcmp(touched.label, "INQUIRY") == 0);
    TEST_ASSERT(strcmp(touched.addr_str, "0x009E8B33") == 0);

    /* Inquiry ID packets carry no header: no member rows appear. */
    bredr_device_snapshot_t devs[4];
    TEST_ASSERT(bredr_registry_get_devices(&r, devs, 4u) == 0u);

    bredr_registry_free(&r);
}

int main(void)
{
    test_link_init();
    test_link_uap_clock();
    test_link_queue_overflow();
    test_registry_guards_and_gate();
    test_registry_acquire_and_idle_reset();
    test_registry_inquiry_connection();
    test_registry_phy_counts();

    return test_finish("test_bredr_registry");
}
