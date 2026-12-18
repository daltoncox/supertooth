/* BLE registry tests: ingest gating, CRCInit recovery, eviction, devices.
 *
 * The bitstream-decoder suite already covers the decoder->registry path over
 * the air; these tests drive ble_registry_submit() directly with framed
 * events to pin the registry's own contracts: confirm on two agreeing
 * packets, candidate FIFO, enforce_crc, LRU eviction, the first-sight
 * table, CONNECT_IND linkage, and the getters. All state is observed through the
 * public snapshot API. */
#include <stdbool.h>
#include <stdio.h>
#include <stdint.h>
#include <string.h>

#include "ble_codec.h"
#include "bt_bits.h"
#include "ble_registry.h"
#include "ble_display.h"
#include "device_models.h"
#include "test_assert.h"

#define CH 4u
#define AA_X 0x9E3C5A77u
#define INIT_X 0x2C4A6Eu

/* Build a frame as the framer would: whitened PDU+CRC in raw_pdu. */
static void make_frame(ble_frame_t *frame, ble_frame_kind_t kind, uint32_t aa,
                       const uint8_t *pdu, unsigned int pdu_bytes,
                       uint8_t ch, uint32_t crc_init)
{
    memset(frame, 0, sizeof(*frame));
    frame->phy = RECEIVER_PHY_LE_1M;
    frame->kind = kind;
    frame->preamble = (aa & 1u) ? 0x55u : 0xAAu;
    frame->access_address = aa;
    frame->crc_init = 0u;
    frame->crc_ok = 0u;

    uint8_t air[BLE_PDU_MAX_BYTES + BLE_CRC_BYTES];
    memcpy(air, pdu, pdu_bytes);
    uint32_t crc = ble_crc_calc(pdu, pdu_bytes, crc_init) & 0xFFFFFFu;
    air[pdu_bytes + 0u] = bt_reverse8((uint8_t)((crc >> 16u) & 0xFFu));
    air[pdu_bytes + 1u] = bt_reverse8((uint8_t)((crc >> 8u) & 0xFFu));
    air[pdu_bytes + 2u] = bt_reverse8((uint8_t)(crc & 0xFFu));
    ble_dewhiten(air, pdu_bytes + BLE_CRC_BYTES, ch);

    memcpy(frame->raw_pdu, air, pdu_bytes + BLE_CRC_BYTES);
    frame->raw_pdu_bytes = (uint16_t)(pdu_bytes + BLE_CRC_BYTES);
}

/* Capture sample index stand-in: every event is a distinct packet. */
static uint64_t g_sample = 1000u;

static void make_data_event(ble_event_t *ev, uint32_t aa, uint8_t hdr0,
                            const uint8_t *payload, unsigned int payload_len,
                            uint32_t crc_init)
{
    uint8_t pdu[2u + BLE_LL_PAYLOAD_MAX_BYTES];
    pdu[0] = hdr0;
    pdu[1] = (uint8_t)payload_len;
    if (payload_len > 0u)
        memcpy(&pdu[2], payload, payload_len);
    memset(ev, 0, sizeof(*ev));
    ev->meta.channel_index = CH;
    ev->meta.radio_start_sample_index = (g_sample += 1000u);
    ev->meta.radio_sample_rate_hz = 1000000u;
    make_frame(&ev->frame, BLE_FRAME_DATA, aa, pdu, 2u + payload_len, CH,
               crc_init);
}

static void make_adv_event(ble_event_t *ev, uint8_t pdu_type,
                           const uint8_t *payload, unsigned int payload_len,
                           uint8_t ch)
{
    uint8_t pdu[2u + BLE_RESERVED_PAYLOAD_MAX_BYTES];
    pdu[0] = pdu_type;
    pdu[1] = (uint8_t)payload_len;
    if (payload_len > 0u)
        memcpy(&pdu[2], payload, payload_len);
    memset(ev, 0, sizeof(*ev));
    ev->meta.channel_index = ch;
    make_frame(&ev->frame, BLE_FRAME_ADVERTISING, BLE_ADVERTISING_AA,
               pdu, 2u + payload_len, ch, BLE_CRC_INIT_ADV);
}

/* Snapshot of the connection for @p aa (false when absent). */
static bool find_conn(const ble_registry_t *r, uint32_t aa,
                      ble_connection_snapshot_t *out)
{
    static ble_connection_snapshot_t conns[600];
    size_t n = ble_registry_get_connections(r, conns, 600u);
    for (size_t i = 0; i < n; i++)
        if (conns[i].access_address == aa)
        {
            *out = conns[i];
            return true;
        }
    return false;
}

/* Corrupt a data event's air CRC so it implies a junk CRCInit. */
static void corrupt_crc(ble_event_t *ev, unsigned int k)
{
    unsigned int n = ev->frame.raw_pdu_bytes;
    ev->frame.raw_pdu[n - 1u] ^= (uint8_t)(0x01u + k * 0x11u);
    ev->frame.raw_pdu[n - 2u] ^= (uint8_t)(0x23u + k * 0x07u);
}

/* One empty PDU implies @p aa's CRCInit; one non-empty PDU implying the
 * same value confirms it. */
static void confirm_aa(ble_registry_t *r, uint32_t aa, uint32_t init)
{
    ble_event_t ev;
    make_data_event(&ev, aa, 0x01u, NULL, 0u, init);
    TEST_ASSERT(ble_registry_submit(r, &ev, NULL) == 0);
    const uint8_t payload[2] = {0x55u, 0xAAu};
    make_data_event(&ev, aa, 0x02u, payload, sizeof(payload), init);
    TEST_ASSERT(ble_registry_submit(r, &ev, NULL) == 1);
}

static void test_guards(void)
{
    ble_registry_t r;
    ble_registry_init(&r, NULL);
    ble_event_t ev;
    memset(&ev, 0, sizeof(ev));

    TEST_ASSERT(ble_registry_submit(NULL, &ev, NULL) == 0);
    TEST_ASSERT(ble_registry_submit(&r, NULL, NULL) == 0);
    ble_registry_set_enforce_crc(NULL, 1);
    ble_device_snapshot_t devs[4];
    ble_connection_snapshot_t conns[4];
    TEST_ASSERT(ble_registry_get_devices(NULL, devs, 4u) == 0u);
    TEST_ASSERT(ble_registry_get_devices(&r, NULL, 4u) == 0u);
    TEST_ASSERT(ble_registry_get_devices(&r, devs, 0u) == 0u);
    TEST_ASSERT(ble_registry_get_connections(NULL, conns, 4u) == 0u);
    TEST_ASSERT(ble_registry_get_connections(&r, conns, 0u) == 0u);

    ble_registry_free(&r);
    ble_registry_free(NULL); /* must not crash */
}

static void test_adv_ingest_and_device(void)
{
    ble_registry_t r;
    ble_registry_init(&r, NULL);

    /* ADV_IND: AdvA + complete name "TST" + Apple manufacturer. */
    const uint8_t adv_payload[] = {
        0x01u, 0x02u, 0x03u, 0x04u, 0x05u, 0x06u,
        0x04, 0x09, 'T', 'S', 'T',
        0x05, 0xFF, 0x4Cu, 0x00u, 0x01u, 0x02u,
    };
    ble_event_t ev;
    make_adv_event(&ev, BLE_PDU_ADV_IND, adv_payload, sizeof(adv_payload),
                   37u);
    TEST_ASSERT(ble_registry_submit(&r, &ev, NULL) == 1);

    /* Advertising creates a device row but no data connection. */
    ble_device_snapshot_t devs[8];
    size_t ndev = ble_registry_get_devices(&r, devs, 8u);
    TEST_ASSERT(ndev == 1u);
    if (ndev == 1u)
    {
        const uint8_t ab[6] = {0x01u, 0x02u, 0x03u, 0x04u, 0x05u, 0x06u};
        TEST_ASSERT(devs[0].adv_addr == ble_addr_to_u64(ab));
        TEST_ASSERT(strcmp(devs[0].addr_str, "06:05:04:03:02:01") == 0);
        TEST_ASSERT(strcmp(devs[0].addr_type, "PUBLIC") == 0);
        TEST_ASSERT(devs[0].total_packets == 1u);
        TEST_ASSERT(strcmp(devs[0].name, "TST") == 0);
        TEST_ASSERT(strstr(devs[0].manufacturer, "Apple") != NULL);
    }
    ble_connection_snapshot_t conns[8];
    TEST_ASSERT(ble_registry_get_connections(&r, conns, 8u) == 0u);

    ble_registry_free(&r);
}

static void test_enforce_crc(void)
{
    ble_registry_t r;
    ble_registry_init(&r, NULL);

    const uint8_t adv_payload[] = {
        0x0Au, 0x0Bu, 0x0Cu, 0x0Du, 0x0Eu, 0x0Fu, 0x02, 0x0A,
    };
    ble_event_t ev;
    make_adv_event(&ev, BLE_PDU_ADV_IND, adv_payload, sizeof(adv_payload),
                   37u);
    /* Corrupt one air bit inside the whitened PDU region. */
    ev.frame.raw_pdu[4] ^= 0x04u;

    /* Without enforcement the frame is still surfaced (crc_ok=0). */
    TEST_ASSERT(ble_registry_submit(&r, &ev, NULL) == 1);

    /* With enforcement the CRC-failing adv frame is dropped. */
    ble_registry_set_enforce_crc(&r, 1);
    TEST_ASSERT(ble_registry_submit(&r, &ev, NULL) == 0);
    ble_registry_set_enforce_crc(&r, 0);
    TEST_ASSERT(ble_registry_submit(&r, &ev, NULL) == 1);

    ble_registry_free(&r);
}

static void test_data_confirm_lifecycle(void)
{
    ble_registry_t r;
    ble_registry_init(&r, NULL);
    ble_event_t ev;
    ble_connection_snapshot_t touched, snap;

    /* One empty packet: pending only, no connection. */
    make_data_event(&ev, AA_X, 0x01u, NULL, 0u, INIT_X);
    TEST_ASSERT(ble_registry_submit(&r, &ev, NULL) == 0);
    TEST_ASSERT(!find_conn(&r, AA_X, &snap));

    /* A second empty packet (idle link) agrees: promoted, confirmed and
     * surfaced, stamped with the CRCInit. */
    make_data_event(&ev, AA_X, 0x0Du, NULL, 0u, INIT_X);
    memset(&touched, 0xA5, sizeof(touched));
    TEST_ASSERT(ble_registry_submit(&r, &ev, &touched) == 1);
    TEST_ASSERT(ev.frame.crc_ok == 1u && ev.frame.crc_init == INIT_X);
    TEST_ASSERT(touched.access_address == AA_X);
    TEST_ASSERT(touched.crc_init_confirmed && touched.crc_init == INIT_X);
    TEST_ASSERT(touched.candidate_count == 0u);
    TEST_ASSERT(touched.total_packets == 2u);
    TEST_ASSERT(strcmp(touched.addr_str, "0x9E3C5A77") == 0);

    /* Non-empty packets verify; the decoder trusts the stamp. */
    const uint8_t payload[4] = {0xDEu, 0xADu, 0xBEu, 0xEFu};
    make_data_event(&ev, AA_X, 0x02u, payload, sizeof(payload), INIT_X);
    TEST_ASSERT(ble_registry_submit(&r, &ev, NULL) == 1);
    ble_packet_t pkt;
    TEST_ASSERT(ble_decode_frame(&ev.frame, CH, &pkt) == 0);
    TEST_ASSERT(pkt.crc_ok == 1u && pkt.crc_init == INIT_X);
    TEST_ASSERT(pkt.pdu.data.payload_len == sizeof(payload));
    TEST_ASSERT(find_conn(&r, AA_X, &snap));
    TEST_ASSERT(snap.total_packets == 3u);

    /* A packet under the wrong CRCInit is rejected on a confirmed link
     * and left unstamped. */
    make_data_event(&ev, AA_X, 0x02u, payload, sizeof(payload), 0x000001u);
    TEST_ASSERT(ble_registry_submit(&r, &ev, NULL) == 0);
    TEST_ASSERT(ev.frame.crc_ok == 0u);

    /* Enforced registries hide collecting links but show confirmed ones. */
    for (int k = 0; k < 3; k++)
    {
        make_data_event(&ev, AA_X + 2u, 0x01u, NULL, 0u, INIT_X);
        corrupt_crc(&ev, (unsigned)k);
        ble_registry_submit(&r, &ev, NULL);
    }
    ble_connection_snapshot_t conns[4];
    TEST_ASSERT(ble_registry_get_connections(&r, conns, 4u) == 2u);
    ble_registry_set_enforce_crc(&r, 1);
    TEST_ASSERT(ble_registry_get_connections(&r, conns, 4u) == 1u);
    TEST_ASSERT(conns[0].crc_init_confirmed);
    ble_registry_set_enforce_crc(&r, 0);

    ble_registry_stats_t st;
    ble_registry_get_stats(&r, &st);
    TEST_ASSERT(st.confirmed_vote == 1u && st.confirmed_seed == 0u);
    TEST_ASSERT(st.promoted == 2u);
    TEST_ASSERT(st.confirm_latency_n == 1u);
    TEST_ASSERT(st.confirm_latency_max_s > 0.0009 && st.confirm_latency_max_s < 0.0011);

    ble_registry_free(&r);
}

/* A packet whose AA has a bit error but whose CRC verifies under a
 * confirmed link's CRCInit belongs to that link: no ghost connection. */
static void test_ghost_aa_merged(void)
{
    ble_registry_t r;
    ble_registry_init(&r, NULL);
    confirm_aa(&r, AA_X, INIT_X);
    ble_event_t ev;
    for (int k = 0; k < 3; k++)
    {
        make_data_event(&ev, AA_X ^ 0x00001000u, 0x01u, NULL, 0u, INIT_X);
        TEST_ASSERT(ble_registry_submit(&r, &ev, NULL) == 1);
        TEST_ASSERT(ev.frame.access_address == AA_X);
    }
    /* Same CRCInit but far AA: a different connection, left alone. */
    make_data_event(&ev, 0x12345678u, 0x01u, NULL, 0u, INIT_X);
    TEST_ASSERT(ble_registry_submit(&r, &ev, NULL) == 0);
    ble_connection_snapshot_t conns[4];
    TEST_ASSERT(ble_registry_get_connections(&r, conns, 4u) == 1u);
    TEST_ASSERT(conns[0].total_packets == 5u);
    ble_registry_stats_t st;
    ble_registry_get_stats(&r, &st);
    TEST_ASSERT(st.ghost_aa_merged == 3u);
    ble_registry_free(&r);
}

/* The same packet delivered twice (same sample + channel) never confirms,
 * nor do repeats with identical contents (a misframed repeated empty PDU
 * gives identical garbage); a packet with different contents then does. */
static void test_same_packet_no_self_confirm(void)
{
    ble_registry_t r;
    ble_registry_init(&r, NULL);
    ble_event_t ev;
    make_data_event(&ev, AA_X, 0x01u, NULL, 0u, INIT_X);
    ble_event_t dup = ev;
    TEST_ASSERT(ble_registry_submit(&r, &ev, NULL) == 0);
    ev = dup;
    TEST_ASSERT(ble_registry_submit(&r, &ev, NULL) == 0);
    for (int k = 0; k < 4; k++)
    {
        make_data_event(&ev, AA_X, 0x01u, NULL, 0u, INIT_X);
        TEST_ASSERT(ble_registry_submit(&r, &ev, NULL) == 0);
    }
    ble_connection_snapshot_t snap;
    TEST_ASSERT(find_conn(&r, AA_X, &snap) && !snap.crc_init_confirmed);
    make_data_event(&ev, AA_X, 0x05u, NULL, 0u, INIT_X);
    TEST_ASSERT(ble_registry_submit(&r, &ev, NULL) == 1);
    TEST_ASSERT(find_conn(&r, AA_X, &snap) && snap.crc_init_confirmed);
    ble_registry_free(&r);
}

static void test_candidate_fifo_cap(void)
{
    ble_registry_t r;
    ble_registry_init(&r, NULL);
    ble_event_t ev;

    /* One good packet, then enough corrupt ones to promote the AA and push
     * the good candidate out of the FIFO. */
    make_data_event(&ev, AA_X, 0x01u, NULL, 0u, INIT_X);
    ble_registry_submit(&r, &ev, NULL);
    for (unsigned int k = 0u; k < BLE_REGISTRY_MAX_CANDIDATES + 2u; k++)
    {
        make_data_event(&ev, AA_X, 0x01u, NULL, 0u, INIT_X);
        corrupt_crc(&ev, k);
        TEST_ASSERT(ble_registry_submit(&r, &ev, NULL) == 0);
    }
    ble_connection_snapshot_t snap;
    TEST_ASSERT(find_conn(&r, AA_X, &snap));
    TEST_ASSERT(snap.state == BLE_CONNECTION_COLLECTING);
    TEST_ASSERT(snap.candidate_count == BLE_REGISTRY_MAX_CANDIDATES);

    /* The good candidate was evicted, so the next good packet only votes;
     * the one after it confirms. */
    const uint8_t payload[2] = {0x01u, 0x02u};
    make_data_event(&ev, AA_X, 0x02u, payload, sizeof(payload), INIT_X);
    TEST_ASSERT(ble_registry_submit(&r, &ev, NULL) == 0);
    make_data_event(&ev, AA_X, 0x01u, NULL, 0u, INIT_X);
    TEST_ASSERT(ble_registry_submit(&r, &ev, NULL) == 1);
    TEST_ASSERT(find_conn(&r, AA_X, &snap));
    TEST_ASSERT(snap.crc_init_confirmed && snap.crc_init == INIT_X);

    ble_registry_free(&r);
}

/* A slow link (one sighting, then tens of thousands of junk AAs, then a
 * second sighting) still confirms: the first-sight table must not forget
 * it. Random junk never confirms anything. */
static void test_slow_link_under_junk(void)
{
    ble_registry_t r;
    ble_registry_init(&r, NULL);
    ble_event_t ev;
    uint32_t lcg = 0xC0FFEEu;

    make_data_event(&ev, AA_X, 0x01u, NULL, 0u, INIT_X);
    ble_registry_submit(&r, &ev, NULL);
    for (unsigned int i = 0; i < 200000u; i++)
    {
        lcg = lcg * 1664525u + 1013904223u;
        uint32_t aa = lcg;
        lcg = lcg * 1664525u + 1013904223u;
        uint8_t pl[4] = {(uint8_t)lcg, (uint8_t)(lcg >> 8),
                         (uint8_t)(lcg >> 16), (uint8_t)(lcg >> 24)};
        lcg = lcg * 1664525u + 1013904223u;
        make_data_event(&ev, aa, 0x02u, pl, (lcg >> 8) % 5u, lcg & 0xFFFFFFu);
        corrupt_crc(&ev, lcg >> 28);
        TEST_ASSERT(ble_registry_submit(&r, &ev, NULL) == 0);
        if (i == 30000u)
        {
            /* ~6 s of junk at 5k/s later, the link is heard again. */
            make_data_event(&ev, AA_X, 0x09u, NULL, 0u, INIT_X);
            TEST_ASSERT(ble_registry_submit(&r, &ev, NULL) == 1);
        }
    }
    ble_registry_set_enforce_crc(&r, 1);
    ble_connection_snapshot_t conns[4];
    TEST_ASSERT(ble_registry_get_connections(&r, conns, 4u) == 1u);
    TEST_ASSERT(conns[0].access_address == AA_X);
    ble_registry_stats_t st;
    ble_registry_get_stats(&r, &st);
    TEST_ASSERT(st.confirmed_vote == 1u);
    TEST_ASSERT(st.pending_inserts > 190000u);
    ble_registry_free(&r);
}

static void test_connect_ind_linkage(void)
{
    ble_registry_t r;
    ble_registry_init(&r, NULL);

    /* CONNECT_IND: InitA, AdvA (random), LLData with AA_X / INIT_X. */
    uint8_t payload[2u * BLE_ADDR_LEN + BLE_CONNECT_IND_DATA_MAX_BYTES];
    memset(payload, 0, sizeof(payload));
    const uint8_t init_a[6] = {0x11u, 0x12u, 0x13u, 0x14u, 0x15u, 0x16u};
    const uint8_t adv_a[6] = {0x21u, 0x22u, 0x23u, 0x24u, 0x25u, 0xC6u};
    memcpy(payload, init_a, 6);
    memcpy(payload + 6, adv_a, 6);
    uint8_t *ll = payload + 12;
    ll[0] = (uint8_t)AA_X; ll[1] = (uint8_t)(AA_X >> 8);
    ll[2] = (uint8_t)(AA_X >> 16); ll[3] = (uint8_t)(AA_X >> 24);
    ll[4] = (uint8_t)INIT_X; ll[5] = (uint8_t)(INIT_X >> 8);
    ll[6] = (uint8_t)(INIT_X >> 16);
    ll[21] = 0x05u; /* hop increment */

    ble_event_t ev;
    make_adv_event(&ev, (uint8_t)(BLE_PDU_CONNECT_IND | BLE_ADV_HDR_RXADD),
                   payload, sizeof(payload), 37u);
    TEST_ASSERT(ble_registry_submit(&r, &ev, NULL) == 1);

    /* The connection exists at once (no pending gate) with one seeded
     * candidate, linked to both peers. */
    ble_connection_snapshot_t c;
    TEST_ASSERT(find_conn(&r, AA_X, &c));
    TEST_ASSERT(c.candidate_count == 1u);
    TEST_ASSERT(c.device_id_central != 0u && c.device_id_peripheral != 0u);

    ble_device_snapshot_t devs[4];
    size_t n = ble_registry_get_devices(&r, devs, 4u);
    TEST_ASSERT(n == 2u);
    for (size_t i = 0; i < n; i++)
    {
        /* AdvA becomes the peripheral, InitA the central. */
        if (devs[i].adv_addr == ble_addr_to_u64(adv_a))
        {
            TEST_ASSERT(devs[i].id == c.device_id_peripheral);
            TEST_ASSERT(strcmp(devs[i].addr_type, "STATIC") == 0);
        }
        else
        {
            TEST_ASSERT(devs[i].adv_addr == ble_addr_to_u64(init_a));
            TEST_ASSERT(devs[i].id == c.device_id_central);
        }
    }

    /* One empty data packet (idle link) confirms the seeded CRCInit. */
    make_data_event(&ev, AA_X, 0x01u, NULL, 0u, INIT_X);
    TEST_ASSERT(ble_registry_submit(&r, &ev, NULL) == 1);
    TEST_ASSERT(find_conn(&r, AA_X, &c));
    TEST_ASSERT(c.crc_init_confirmed && c.crc_init == INIT_X);
    ble_registry_stats_t st;
    ble_registry_get_stats(&r, &st);
    TEST_ASSERT(st.confirmed_seed == 1u);

    /* With no data-frame RSSI, the connection averages its peers' RSSI. */
    ble_registry_free(&r);
    ble_registry_init(&r, NULL);
    make_adv_event(&ev, (uint8_t)(BLE_PDU_CONNECT_IND | BLE_ADV_HDR_RXADD),
                   payload, sizeof(payload), 37u);
    ev.meta.rssi_dbr = -30.0f;
    ble_registry_submit(&r, &ev, NULL);
    TEST_ASSERT(find_conn(&r, AA_X, &c));
    TEST_ASSERT(c.rssi_valid && c.rssi_db > -30.5f && c.rssi_db < -29.5f);

    ble_registry_free(&r);
}

static void test_pending_cap_and_lru_eviction(void)
{
    /* Junk path: distinct AAs seen once never allocate. */
    {
        ble_registry_t r;
        ble_registry_init(&r, NULL);
        ble_event_t ev;
        for (uint32_t i = 0u; i < 1025u; i++)
        {
            make_data_event(&ev, 0x10000000u + i, 0x01u, NULL, 0u, INIT_X);
            ble_registry_submit(&r, &ev, NULL);
        }
        ble_connection_snapshot_t conns[4];
        TEST_ASSERT(ble_registry_get_connections(&r, conns, 4u) == 0u);
        ble_registry_free(&r);
    }

    /* Overflow: 513 promoted (unconfirmed: their packets disagree) AAs
     * exceed the 512 connection slots; the confirmed link must survive
     * victim selection. */
    {
        ble_registry_t r;
        ble_registry_init(&r, NULL);
        confirm_aa(&r, AA_X, INIT_X);
        ble_event_t ev;
        for (uint32_t i = 0u; i < 513u; i++)
        {
            for (int k = 0; k < 3; k++)
            {
                make_data_event(&ev, 0x20000000u + i, 0x01u, NULL, 0u,
                                INIT_X);
                corrupt_crc(&ev, (unsigned)k);
                ble_registry_submit(&r, &ev, NULL);
            }
        }
        static ble_connection_snapshot_t conns[600];
        TEST_ASSERT(ble_registry_get_connections(&r, conns, 600u) == 512u);
        ble_connection_snapshot_t snap;
        TEST_ASSERT(find_conn(&r, AA_X, &snap));
        TEST_ASSERT(snap.state == BLE_CONNECTION_CONFIRMED);
        ble_registry_free(&r);
    }
}

/* Per-PHY counts follow a link through a PHY switch (1M -> 2M); frames
 * that fail the CRC gate are not counted. */
static void test_phy_counts(void)
{
    ble_registry_t r;
    ble_registry_init(&r, NULL);
    const uint32_t aa = 0x5065AB12u, init = 0x123456u;
    ble_connection_snapshot_t s;
    confirm_aa(&r, aa, init);   /* 1 accepted at 1M (the confirming one) */
    TEST_ASSERT(find_conn(&r, aa, &s));
    TEST_ASSERT(s.phy_packets[BLE_CONN_PHY_1M] == 1u);
    TEST_ASSERT(s.last_phy == (int)RECEIVER_PHY_LE_1M);

    ble_event_t ev;
    const uint8_t payload[3] = {1u, 2u, 3u};
    for (unsigned int i = 0u; i < 3u; i++)
    {
        make_data_event(&ev, aa, 0x02u, payload, sizeof(payload), init);
        ev.frame.phy = RECEIVER_PHY_LE_2M;
        TEST_ASSERT(ble_registry_submit(&r, &ev, NULL) == 1);
    }
    make_data_event(&ev, aa, 0x02u, payload, sizeof(payload), init);
    ev.frame.phy = RECEIVER_PHY_LE_2M;
    corrupt_crc(&ev, 1u);
    TEST_ASSERT(ble_registry_submit(&r, &ev, NULL) == 0);

    TEST_ASSERT(find_conn(&r, aa, &s));
    TEST_ASSERT(s.phy_packets[BLE_CONN_PHY_1M] == 1u);
    TEST_ASSERT(s.phy_packets[BLE_CONN_PHY_2M] == 3u);
    TEST_ASSERT(s.last_phy == (int)RECEIVER_PHY_LE_2M);
    char mix[64];
    ble_format_phy_mix(s.phy_packets, mix, sizeof(mix));
    TEST_ASSERT(strcmp(mix, "1M 1, 2M 3") == 0);
    ble_registry_free(&r);
}

/* Data PDU with distinct content (k) on @p aa under @p init. */
static int submit_pdu(ble_registry_t *r, uint32_t aa, uint32_t init,
                      unsigned int k)
{
    ble_event_t ev;
    const uint8_t payload[3] = {(uint8_t)k, (uint8_t)(k >> 8), 0x5Au};
    make_data_event(&ev, aa, 0x02u, payload, sizeof(payload), init);
    return ble_registry_submit(r, &ev, NULL);
}

static size_t confirmed_count(const ble_registry_t *r)
{
    static ble_connection_snapshot_t conns[64];
    size_t n = ble_registry_get_connections(r, conns, 64u);
    size_t c = 0u;
    for (size_t i = 0; i < n; i++)
        c += conns[i].crc_init_confirmed ? 1u : 0u;
    return c;
}

/* An AA bit-error copy that confirms itself before the true link (two of
 * its packets agree on the link's CRCInit: the CRC does not cover the AA)
 * is folded in once the true AA shows up, and the true AA, which carries
 * most packets, ends up as the link's AA. */
static void test_ghost_confirms_first(void)
{
    ble_registry_t r;
    ble_registry_init(&r, NULL);
    const uint32_t ghost = AA_X ^ 0x00040000u;
    TEST_ASSERT(submit_pdu(&r, ghost, INIT_X, 1u) == 0);
    TEST_ASSERT(submit_pdu(&r, ghost, INIT_X, 2u) == 1);   /* ghost confirmed */
    for (unsigned int k = 10u; k < 16u; k++)
        TEST_ASSERT(submit_pdu(&r, AA_X, INIT_X, k) == 1);
    ble_connection_snapshot_t s;
    TEST_ASSERT(confirmed_count(&r) == 1u);
    TEST_ASSERT(find_conn(&r, AA_X, &s));
    TEST_ASSERT(!find_conn(&r, ghost, &s));
    /* 1 accepted ghost packet (its first only voted) + 6 true ones. */
    TEST_ASSERT(find_conn(&r, AA_X, &s) && s.phy_packets[BLE_CONN_PHY_1M] == 7u);

    /* Later ghosts land on the true AA too. */
    ble_event_t ev;
    const uint8_t payload[1] = {0x77u};
    make_data_event(&ev, ghost, 0x02u, payload, 1u, INIT_X);
    TEST_ASSERT(ble_registry_submit(&r, &ev, NULL) == 1);
    TEST_ASSERT(ev.frame.access_address == AA_X);
    ble_registry_free(&r);
}

/* A ghost AA that already has an unconfirmed entry (seen before the true
 * link confirmed) is still merged, and its stray entry goes away. */
static void test_ghost_with_unconfirmed_entry(void)
{
    ble_registry_t r;
    ble_registry_init(&r, NULL);
    const uint32_t ghost = AA_X ^ 0x00000300u;
    /* Ghost sightings under corrupted CRCs (no agreement): promoted to an
     * unconfirmed entry at the sighting threshold. */
    for (unsigned int k = 0u; k < 4u; k++)
    {
        ble_event_t ev;
        const uint8_t payload[2] = {(uint8_t)k, 0x33u};
        make_data_event(&ev, ghost, 0x02u, payload, 2u, INIT_X);
        corrupt_crc(&ev, k);
        TEST_ASSERT(ble_registry_submit(&r, &ev, NULL) == 0);
    }
    ble_registry_set_enforce_crc(&r, 0);
    ble_connection_snapshot_t s;
    TEST_ASSERT(find_conn(&r, ghost, &s) && !s.crc_init_confirmed);
    confirm_aa(&r, AA_X, INIT_X);
    TEST_ASSERT(submit_pdu(&r, ghost, INIT_X, 40u) == 1);
    TEST_ASSERT(!find_conn(&r, ghost, &s));
    TEST_ASSERT(find_conn(&r, AA_X, &s) && s.crc_init_confirmed);
    ble_registry_free(&r);
}

/* A CONNECT_IND names the true AA (its LLData is CRC-checked): if a ghost
 * had become the link's AA, the CONNECT_IND restores the true one instead
 * of opening a second link. */
static void test_connect_ind_names_true_aa(void)
{
    ble_registry_t r;
    ble_registry_init(&r, NULL);
    const uint32_t ghost = AA_X ^ 0x01000000u;
    TEST_ASSERT(submit_pdu(&r, ghost, INIT_X, 1u) == 0);
    TEST_ASSERT(submit_pdu(&r, ghost, INIT_X, 2u) == 1);
    uint8_t payload[2u * BLE_ADDR_LEN + BLE_CONNECT_IND_DATA_MAX_BYTES];
    memset(payload, 0, sizeof(payload));
    payload[0] = 0x11u; payload[6] = 0x21u; payload[11] = 0xC6u;
    uint8_t *ll = payload + 12;
    ll[0] = (uint8_t)AA_X; ll[1] = (uint8_t)(AA_X >> 8);
    ll[2] = (uint8_t)(AA_X >> 16); ll[3] = (uint8_t)(AA_X >> 24);
    ll[4] = (uint8_t)INIT_X; ll[5] = (uint8_t)(INIT_X >> 8);
    ll[6] = (uint8_t)(INIT_X >> 16);
    ble_event_t ev;
    make_adv_event(&ev, (uint8_t)(BLE_PDU_CONNECT_IND | BLE_ADV_HDR_RXADD),
                   payload, sizeof(payload), 37u);
    TEST_ASSERT(ble_registry_submit(&r, &ev, NULL) == 1);
    ble_connection_snapshot_t s;
    TEST_ASSERT(confirmed_count(&r) == 1u);
    TEST_ASSERT(find_conn(&r, AA_X, &s) && s.crc_init_confirmed);
    TEST_ASSERT(s.device_id_central != 0u);
    ble_registry_free(&r);
}

/* AA bit errors past the old 2-bit rule: bursts of adjacent bits (up to
 * 8) and up to 6 bits in any pattern. A packet whose CRC holds under a
 * confirmed link's CRCInit with such an AA is that link's packet, whether
 * it arrives after the link confirmed or confirms itself first. The live
 * ghosts were 3-bit bursts (bits 1-3, 7-9, 13-15) and 3-4 bits in two
 * clusters (the last five patterns, from a bladeRF session). 7+ scattered
 * bits stay a separate link. */
static void test_ghost_aa_errors(void)
{
    static const uint32_t bursts[] = {
        0x0000000Eu,    /* bits 1-3  */
        0x00000380u,    /* bits 7-9  */
        0x0000E000u,    /* bits 13-15 */
        0x000F0000u,    /* 4 bits    */
        0x03F00000u,    /* 6 bits    */
        0xFF000000u,    /* 8 bits, top */
        0x00A50000u,    /* 4 bits scattered inside an 8-bit span */
        0x18100000u,    /* bits 20, 27, 28 */
        0x00001105u,    /* bits 0, 2, 8, 12 */
        0x0000C006u,    /* bits 1-2, 14-15 */
        0x000C0060u,    /* bits 5-6, 18-19 */
        0x80028000u,    /* bits 15, 17, 31 */
        0x41041041u,    /* 6 bits spread over the whole AA */
    };
    const size_t nb = sizeof(bursts) / sizeof(bursts[0]);

    /* After the link confirmed: every copy lands on the true AA. */
    ble_registry_t r;
    ble_registry_init(&r, NULL);
    confirm_aa(&r, AA_X, INIT_X);
    unsigned int k = 100u;
    for (size_t i = 0; i < nb; i++)
        for (int rep = 0; rep < 3; rep++)
        {
            ble_event_t ev;
            const uint8_t payload[2] = {(uint8_t)k, (uint8_t)(k >> 8)};
            k++;
            make_data_event(&ev, AA_X ^ bursts[i], 0x02u, payload, 2u, INIT_X);
            TEST_ASSERT(ble_registry_submit(&r, &ev, NULL) == 1);
            TEST_ASSERT(ev.frame.access_address == AA_X);
        }
    ble_registry_stats_t st;
    ble_registry_get_stats(&r, &st);
    TEST_ASSERT(st.ghost_aa_merged == 3u * nb);
    TEST_ASSERT(confirmed_count(&r) == 1u);
    ble_registry_free(&r);

    /* Before: each burst copy confirms itself first (two agreeing packets),
     * then the true link confirms and absorbs it. */
    for (size_t i = 0; i < nb; i++)
    {
        ble_registry_init(&r, NULL);
        const uint32_t ghost = AA_X ^ bursts[i];
        TEST_ASSERT(submit_pdu(&r, ghost, INIT_X, 1u) == 0);
        TEST_ASSERT(submit_pdu(&r, ghost, INIT_X, 2u) == 1);
        for (unsigned int j = 10u; j < 16u; j++)
            TEST_ASSERT(submit_pdu(&r, AA_X, INIT_X, j) == 1);
        ble_connection_snapshot_t s;
        TEST_ASSERT(confirmed_count(&r) == 1u);
        TEST_ASSERT(find_conn(&r, AA_X, &s));
        TEST_ASSERT(!find_conn(&r, ghost, &s));
        ble_registry_free(&r);
    }

    /* Too far: 7 and 8 scattered bits. */
    static const uint32_t apart[] = {
        0x41241041u,    /* bits 0, 6, 12, 18, 21, 24, 30 */
        0x11111111u,    /* 8 bits */
    };
    for (size_t i = 0; i < sizeof(apart) / sizeof(apart[0]); i++)
    {
        ble_registry_init(&r, NULL);
        confirm_aa(&r, AA_X, INIT_X);
        const uint32_t other = AA_X ^ apart[i];
        TEST_ASSERT(submit_pdu(&r, other, INIT_X, 1u) == 0);
        TEST_ASSERT(submit_pdu(&r, other, INIT_X, 2u) == 1);
        TEST_ASSERT(confirmed_count(&r) == 2u);
        ble_registry_free(&r);
    }
}

/* Data PDU (6-byte payload, content @p k) on @p aa under @p init, with the
 * on-air PDU+CRC bits of @p pattern flipped from bit @p pos (0 = first
 * header bit; CRC bits follow the PDU). */
static int submit_damaged(ble_registry_t *r, uint32_t aa, uint32_t init,
                          unsigned int k, unsigned int pos, unsigned int pattern)
{
    ble_event_t ev;
    const uint8_t payload[6] = {(uint8_t)k, (uint8_t)(k >> 8), 0x5Au, 0x13u,
                                0xC4u, 0x7Eu};
    make_data_event(&ev, aa, 0x02u, payload, sizeof(payload), init);
    for (unsigned int b = 0u; pattern >> b; b++)
        if (pattern >> b & 1u)
            ev.frame.raw_pdu[(pos + b) / 8u] ^= (uint8_t)(1u << ((pos + b) % 8u));
    return ble_registry_submit(r, &ev, NULL);
}

/* Shadow packets: the confirmed link's packets with an AA bit error AND a
 * PDU (or CRC) bit error at a fixed position. The CRC is linear, so every
 * such packet reverses to the same wrong CRCInit and two of them used to
 * confirm a link that does not exist. The positions are the ones a bladeRF
 * session produced (header bit 1, payload bits 20, 25, 33, bits 16/17/19),
 * plus a 2-bit burst in the CRC field. */
static void test_shadow_rejected(void)
{
    static const struct { uint32_t aa_err; unsigned int pos, pattern; } sh[] = {
        {0x80000000u, 1u, 0x1u},
        {0x00001000u, 20u, 0x1u},
        {0x00008000u, 25u, 0x1u},
        {0x00000010u, 33u, 0x1u},
        {0x00030000u, 16u, 0xBu},
        {0x00000400u, 8u * 8u + 5u, 0x3u},   /* CRC field bits 5-6 */
    };
    const size_t ns = sizeof(sh) / sizeof(sh[0]);
    ble_registry_t r;
    ble_registry_init(&r, NULL);
    confirm_aa(&r, AA_X, INIT_X);
    unsigned int k = 200u;
    for (size_t i = 0; i < ns; i++)
        for (int rep = 0; rep < 6; rep++)
            TEST_ASSERT(submit_damaged(&r, AA_X ^ sh[i].aa_err, INIT_X, k++,
                                       sh[i].pos, sh[i].pattern) == 0);
    /* The real link goes on as before. */
    for (unsigned int j = 0u; j < 5u; j++)
        TEST_ASSERT(submit_pdu(&r, AA_X, INIT_X, 300u + j) == 1);
    ble_connection_snapshot_t s;
    TEST_ASSERT(confirmed_count(&r) == 1u);
    for (size_t i = 0; i < ns; i++)
        TEST_ASSERT(!find_conn(&r, AA_X ^ sh[i].aa_err, &s));
    ble_registry_stats_t st;
    ble_registry_get_stats(&r, &st);
    TEST_ASSERT(st.shadow_rejected == 6u * ns);
    ble_registry_free(&r);
}

/* A shadow that confirms before the real link (two damaged packets while
 * the real link is unconfirmed): the real link's packets then look like
 * the shadow's shadows and are dropped, until they clearly outnumber what
 * the shadow ever accepted; then the shadow goes and the real link
 * confirms. */
static void test_shadow_confirmed_first(void)
{
    ble_registry_t r;
    ble_registry_init(&r, NULL);
    const uint32_t ghost = AA_X ^ 0x00001000u;
    TEST_ASSERT(submit_damaged(&r, ghost, INIT_X, 1u, 20u, 0x1u) == 0);
    TEST_ASSERT(submit_damaged(&r, ghost, INIT_X, 2u, 20u, 0x1u) == 1);
    TEST_ASSERT(confirmed_count(&r) == 1u);
    int accepted = 0;
    for (unsigned int j = 0u; j < 40u; j++)
        accepted += submit_pdu(&r, AA_X, INIT_X, 10u + j);
    TEST_ASSERT(accepted > 0);
    ble_connection_snapshot_t s;
    TEST_ASSERT(confirmed_count(&r) == 1u);
    TEST_ASSERT(find_conn(&r, AA_X, &s) && s.crc_init_confirmed &&
                s.crc_init == INIT_X);
    TEST_ASSERT(!find_conn(&r, ghost, &s));
    /* Further damaged copies are dropped against the real link. */
    TEST_ASSERT(submit_damaged(&r, ghost, INIT_X, 99u, 20u, 0x1u) == 0);
    TEST_ASSERT(submit_damaged(&r, ghost, INIT_X, 98u, 20u, 0x1u) == 0);
    TEST_ASSERT(!find_conn(&r, ghost, &s));
    ble_registry_stats_t st;
    ble_registry_get_stats(&r, &st);
    TEST_ASSERT(st.shadow_removed == 1u);
    ble_registry_free(&r);
}

/* The shadow table matches CRCInit offsets computed directly: a bit error
 * at a fixed PDU position shifts the reversed CRCInit by the same amount
 * whatever the PDU length (the property the gate relies on). */
static void test_shadow_delta_length_free(void)
{
    for (unsigned int len = 4u; len <= 40u; len += 12u)
    {
        uint8_t pdu[40];
        for (unsigned int i = 0; i < len; i++)
            pdu[i] = (uint8_t)(i * 29u + 7u);
        const uint32_t crc = ble_crc_calc(pdu, len, INIT_X);
        uint8_t bad[40];
        memcpy(bad, pdu, len);
        bad[2] ^= 0x10u;   /* bit 20 */
        const uint32_t d = ble_crc_reverse_init(bad, len, crc) ^ INIT_X;
        static uint32_t first;
        if (len == 4u)
            first = d;
        TEST_ASSERT(d == first && d != 0u);
    }
}

/* A busy AA (BLE_BUSY_AA_FRAMES frames without agreement, e.g. junk read
 * off a periodic signal) needs a third agreeing packet: two that agree by
 * chance (2^-24 per comparison, but thousands of comparisons) no longer
 * confirm a link. A quiet AA still confirms on two. */
static void test_busy_aa_needs_three(void)
{
    ble_registry_t r;
    ble_registry_init(&r, NULL);
    const uint32_t aa = 0x4195B38Du;
    for (unsigned int k = 0u; k < BLE_BUSY_AA_FRAMES + 4u; k++)
    {
        ble_event_t ev;
        const uint8_t payload[3] = {(uint8_t)k, 0x6Bu, (uint8_t)(k * 7u)};
        make_data_event(&ev, aa, 0x02u, payload, sizeof(payload), INIT_X);
        corrupt_crc(&ev, k);
        TEST_ASSERT(ble_registry_submit(&r, &ev, NULL) == 0);
    }
    /* Two packets agree (distinct contents): refused. */
    TEST_ASSERT(submit_pdu(&r, aa, INIT_X, 1u) == 0);
    TEST_ASSERT(submit_pdu(&r, aa, INIT_X, 2u) == 0);
    TEST_ASSERT(confirmed_count(&r) == 0u);
    ble_registry_stats_t st;
    ble_registry_get_stats(&r, &st);
    TEST_ASSERT(st.busy_deferred == 1u && st.confirmed_busy == 0u);
    /* A third confirms. */
    TEST_ASSERT(submit_pdu(&r, aa, INIT_X, 3u) == 1);
    TEST_ASSERT(confirmed_count(&r) == 1u);
    ble_registry_get_stats(&r, &st);
    TEST_ASSERT(st.confirmed_busy == 1u && st.busy_delay_frames == 1u);
    ble_registry_free(&r);

    /* Quiet AA: two agreeing packets still confirm. */
    ble_registry_init(&r, NULL);
    TEST_ASSERT(submit_pdu(&r, AA_X, INIT_X, 1u) == 0);
    TEST_ASSERT(submit_pdu(&r, AA_X, INIT_X, 2u) == 1);
    ble_registry_get_stats(&r, &st);
    TEST_ASSERT(st.busy_deferred == 0u);
    ble_registry_free(&r);
}

/* One central's links often share AA bits (e.g. the same upper half);
 * different CRCInits mean different connections: never merged, even one
 * bit apart. */
static void test_sibling_links_kept(void)
{
    ble_registry_t r;
    ble_registry_init(&r, NULL);
    const uint32_t aa2 = AA_X ^ 0x00000030u, aa3 = AA_X ^ 0x00000001u;
    for (unsigned int k = 0u; k < 4u; k++)
    {
        submit_pdu(&r, AA_X, INIT_X, k);
        submit_pdu(&r, aa2, 0x13579Bu, k);
        submit_pdu(&r, aa3, 0x2468ACu, k);
    }
    TEST_ASSERT(confirmed_count(&r) == 3u);
    ble_registry_free(&r);
}

/* Junk gate: a frame with noise-like preamble + AA quality never enters
 * the first-sight table for an unknown AA, but a confirmed link still
 * accepts it on its CRC, and frames without quality are never gated. */
static void test_junk_gate(void)
{
    ble_registry_t r;
    ble_registry_init(&r, NULL);
    ble_event_t ev;
    ble_registry_stats_t st;
    ble_connection_snapshot_t snap;
    const uint8_t payload[2] = {0x12u, 0x34u};

    /* Two agreeing packets that would confirm, both junk-like: dropped. */
    for (int k = 0; k < 2; k++)
    {
        make_data_event(&ev, AA_X, k ? 0x02u : 0x01u, k ? payload : NULL,
                        k ? sizeof(payload) : 0u, INIT_X);
        ev.frame.quality_valid = 1u;
        ev.frame.dev = BLE_JUNK_DEV_MAX + 0.5f;
        ev.frame.dev_cv = BLE_JUNK_DEV_CV_MAX + 0.2f;
        TEST_ASSERT(ble_registry_submit(&r, &ev, NULL) == 0);
    }
    ble_registry_get_stats(&r, &st);
    TEST_ASSERT(st.junk_gated == 2u && st.pending_inserts == 0u);
    TEST_ASSERT(!find_conn(&r, AA_X, &snap));

    /* Only one of the two over its limit: real (e.g. wide-deviation)
     * GFSK, kept. Unmeasured quality is kept too. */
    make_data_event(&ev, AA_X, 0x01u, NULL, 0u, INIT_X);
    ev.frame.quality_valid = 1u;
    ev.frame.dev = BLE_JUNK_DEV_MAX + 0.7f;
    ev.frame.dev_cv = 0.15f;
    TEST_ASSERT(ble_registry_submit(&r, &ev, NULL) == 0);
    make_data_event(&ev, AA_X, 0x02u, payload, sizeof(payload), INIT_X);
    ev.frame.quality_valid = 0u;
    ev.frame.dev = 9.0f;
    ev.frame.dev_cv = 9.0f;
    TEST_ASSERT(ble_registry_submit(&r, &ev, NULL) == 1);
    ble_registry_get_stats(&r, &st);
    TEST_ASSERT(st.junk_gated == 2u && st.confirmed_vote == 1u);

    /* On the confirmed link the CRC alone decides. */
    make_data_event(&ev, AA_X, 0x0Eu, payload, sizeof(payload), INIT_X);
    ev.frame.quality_valid = 1u;
    ev.frame.dev = BLE_JUNK_DEV_MAX + 0.5f;
    ev.frame.dev_cv = BLE_JUNK_DEV_CV_MAX + 0.2f;
    TEST_ASSERT(ble_registry_submit(&r, &ev, NULL) == 1);
    ble_registry_get_stats(&r, &st);
    TEST_ASSERT(st.junk_gated == 2u);

    ble_registry_free(&r);
}

int main(void)
{
    test_ghost_confirms_first();
    test_ghost_with_unconfirmed_entry();
    test_ghost_aa_errors();
    test_shadow_rejected();
    test_shadow_confirmed_first();
    test_shadow_delta_length_free();
    test_busy_aa_needs_three();
    test_connect_ind_names_true_aa();
    test_sibling_links_kept();
    test_phy_counts();
    test_guards();
    test_adv_ingest_and_device();
    test_enforce_crc();
    test_data_confirm_lifecycle();
    test_same_packet_no_self_confirm();
    test_ghost_aa_merged();
    test_candidate_fifo_cap();
    test_slow_link_under_junk();
    test_connect_ind_linkage();
    test_pending_cap_and_lru_eviction();
    test_junk_gate();

    return test_finish("test_ble_registry");
}
