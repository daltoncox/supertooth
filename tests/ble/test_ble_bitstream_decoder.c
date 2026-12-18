/* Unified BLE bitstream decoder tests.
 *
 * The decoder is a PURE framing stage: it emits every candidate (advertising
 * or data) as a raw frame and performs NO CRC gating. Advertising frames are
 * emitted with crc_init=BLE_CRC_INIT_ADV (the codec recomputes CRC on decode);
 * data candidates are emitted with crc_ok=0 / crc_init=0. Confirming a data
 * packet and recovering its CRCInit is the consumer's job (the per-session
 * BLE registry, exercised here through ble_registry_t).
 *
 * These tests therefore fall into two groups:
 *  - framing tests (decoder only): verify the decoder surfaces the right frame
 *    for a given preamble/AA/length, found by access address;
 *  - gating tests (decoder -> registry): verify the collector accepts valid
 *    data frames / seeds CONNECT_IND candidates and rejects the rest.
 *
 * Construction notes: false candidates use an all-zero AA so their prefix
 * introduces no spurious preambles, and crafted headers are chosen (via
 * pick_false_len) so no preamble exists between the false preamble and a
 * planted real packet. Note that any real packet whose AA bit0 is 1 has an
 * overlapping preamble at bit offset 1 (0x55+1 -> 0xAA): after a reject the
 * rescan tries that overlap candidate first, so streams that chain packets
 * pad with enough zero bits to let spurious candidates complete and reject.
 */
#include <stdio.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "ble_test_stream.h"
#include "ble_registry.h"
#include "test_assert.h"

#define CH_DATA 4u
#define CH_ADV 37u
#define AA_DATA 0x9E3C5A77u
#define INIT_DATA 0x2C4A6Eu

/* Enough trailing zero bits for any spurious candidate (max 2120 bits) to
 * complete and reject before the next phase begins. */
#define FLUSH_ZEROS 2300u

/* ---------------------------------------------------------------------------
 * Stream builders
 * ---------------------------------------------------------------------------*/

/* Push a full data packet (preamble + AA + whitened PDU + CRC). */
static void stream_data_packet(ble_test_stream_t *s, uint32_t aa,
                                uint8_t hdr0, const uint8_t *payload,
                                unsigned int payload_len, uint8_t ch,
                                uint32_t crc_init)
{
    uint8_t pdu[2u + BLE_LL_PAYLOAD_MAX_BYTES];
    pdu[0] = hdr0;
    pdu[1] = (uint8_t)payload_len;
    if (payload_len > 0u)
        memcpy(&pdu[2], payload, payload_len);
    bts_push_preamble(s, bts_preamble_for_aa(aa));
    bts_push_aa(s, aa);
    bts_push_pdu(s, pdu, 2u + payload_len, ch, crc_init);
}

/* Push a full advertising packet on the advertising AA. */
static void stream_adv_packet(ble_test_stream_t *s, uint8_t pdu_type,
                               const uint8_t *payload, unsigned int payload_len,
                               uint8_t ch)
{
    uint8_t pdu[2u + BLE_RESERVED_PAYLOAD_MAX_BYTES];
    pdu[0] = pdu_type;
    pdu[1] = (uint8_t)payload_len;
    if (payload_len > 0u)
        memcpy(&pdu[2], payload, payload_len);
    bts_push_preamble(s, bts_preamble_for_aa(BLE_ADVERTISING_AA));
    bts_push_aa(s, BLE_ADVERTISING_AA);
    bts_push_pdu(s, pdu, 2u + payload_len, ch, BLE_CRC_INIT_ADV);
}

/* Push @p nbits zero bits (no preambles: deterministic filler). */
static void stream_zeros(ble_test_stream_t *s, unsigned int nbits)
{
    for (unsigned int i = 0; i < nbits; i++)
        bts_push_bit(s, 0u);
}

/* First preamble (0x55/0xAA) at any bit offset >= @p from, or -1. */
static int first_preamble_offset(const ble_test_stream_t *s, unsigned int from)
{
    for (unsigned int i = from; i + 8u <= s->count; i++)
    {
        uint8_t w = 0u;
        for (unsigned int j = 0; j < 8u; j++)
            w |= (uint8_t)(((s->bytes[(i + j) / 8u] >> ((i + j) % 8u)) & 1u)
                            << j);
        if (w == 0x55u || w == 0xAAu)
            return (int)i;
    }
    return -1;
}

/* Assert the first preamble after bit 0 is at @p expected, tolerating the
 * 1-bit overlap: 0x55 preceded by a 0 bit forms 0xAA at expected-1 (and
 * 0xAA preceded by 1 forms 0x55). The decoder rescans through the overlap
 * candidate; the assertion guards against stray preambles ANYWHERE ELSE. */
static void expect_first_preamble(const ble_test_stream_t *s,
                                   unsigned int expected,
                                   unsigned int line)
{
    int off = first_preamble_offset(s, 1u);
    if (off != (int)expected && off != (int)expected - 1)
    {
        printf("FAIL %s:%u: first preamble at %d, expected %u(+/-1)\n",
                __FILE__, line, off, expected);
        g_failures++;
    }
}
#define EXPECT_FIRST_PREAMBLE(s, expected) \
    expect_first_preamble((s), (expected), __LINE__)

/* Push 2 header bytes whitened for @p ch (for hand-crafted false
 * candidates whose header must survive the decoder's dewhitening). */
static void stream_whitened_header(ble_test_stream_t *s, uint8_t hdr0,
                                    uint8_t hdr1, uint8_t ch)
{
    uint8_t header[2] = {hdr0, hdr1};
    ble_dewhiten(header, sizeof(header), ch);
    bts_push_bytes(s, header, sizeof(header));
}

/* Append a false-candidate prefix: preamble 0x55 + all-zero AA + a whitened
 * header declaring len. Picks the smallest len >= min_len whose air bytes
 * introduce no preamble after the false preamble itself (including straddle
 * windows into following zeros). Returns 0 when none is clean. */
static unsigned int stream_false_prefix(ble_test_stream_t *s, uint8_t ch,
                                         unsigned int min_len)
{
    for (unsigned int len = min_len; len <= 255u; len++)
    {
        ble_test_stream_t trial;
        bts_reset(&trial);
        bts_push_preamble(&trial, 0x55u);
        bts_push_aa(&trial, 0u);
        uint8_t header[2] = {0x02u, (uint8_t)len};
        ble_dewhiten(header, sizeof(header), ch);
        bts_push_bytes(&trial, header, sizeof(header));
        stream_zeros(&trial, 8u);   /* cover straddle windows */
        if (first_preamble_offset(&trial, 1u) < 0)
        {
            bts_push_preamble(s, 0x55u);
            bts_push_aa(s, 0u);
            bts_push_bytes(s, header, sizeof(header));
            return len;
        }
    }
    return 0u;
}

/* Find the first emitted frame whose access address matches @p aa. The
 * decoder now emits every candidate (including false ones), so callers must
 * locate the real packet by AA rather than assume count == 1. */
static const ble_frame_t *find_frame_by_aa(const ble_test_out_t *out,
                                            uint32_t aa)
{
    for (unsigned int i = 0; i < out->count; i++)
        if (out->frames[i].access_address == aa)
            return &out->frames[i];
    return NULL;
}

/* Feed a decoder's emitted frames through a registry, collecting only the
 * frames the registry surfaces (advertising, or data whose CRC verified),
 * with their post-gate annotations (crc_ok, crc_init). */
/* Monotonic bit clock across feeds: stands in for the capture sample index
 * so every emitted frame is a distinct packet to the registry. */
static uint64_t g_bit_clock = 1u;

static void bts_feed_collect(ble_bitstream_decoder_t *proc,
                               ble_registry_t *registry,
                              const ble_test_stream_t *s,
                              ble_test_out_t *out)
{
    memset(out, 0, sizeof(*out));
    for (unsigned int i = 0; i < s->count; i++)
    {
        uint8_t b = (uint8_t)((s->bytes[i / 8u] >> (i % 8u)) & 1u);
        g_bit_clock++;
        if (ble_bitstream_decoder_push_bit(proc, b) != BLE_VALID_PACKET)
            continue;
        while (out->count < BTS_MAX_FRAMES)
        {
            ble_frame_t f;
            if (ble_bitstream_decoder_get_frame(proc, &f) != 0)
                break;
            ble_event_t ev;
            memset(&ev, 0, sizeof(ev));
            ev.meta.channel_index = proc->channel_index;
            ev.meta.radio_start_sample_index = g_bit_clock;
            ev.frame = f;
            if (ble_registry_submit(registry, &ev, NULL) == 1 &&
                out->count < BTS_MAX_FRAMES)
                out->frames[out->count++] = ev.frame;
        }
    }
    /* Drain any frames still queued after the final bit. */
    while (out->count < BTS_MAX_FRAMES)
    {
        ble_frame_t f;
        if (ble_bitstream_decoder_get_frame(proc, &f) != 0)
            break;
        ble_event_t ev;
        memset(&ev, 0, sizeof(ev));
        ev.meta.channel_index = proc->channel_index;
        ev.meta.radio_start_sample_index = ++g_bit_clock;
        ev.frame = f;
        if (ble_registry_submit(registry, &ev, NULL) == 1 &&
            out->count < BTS_MAX_FRAMES)
            out->frames[out->count++] = ev.frame;
    }
}

/* Snapshot of the registry's connection for @p aa (false when absent). */
static bool find_conn(const ble_registry_t *r, uint32_t aa,
                      ble_connection_snapshot_t *out)
{
    ble_connection_snapshot_t conns[8];
    size_t n = ble_registry_get_connections(r, conns, 8u);
    for (size_t i = 0; i < n; i++)
        if (conns[i].access_address == aa)
        {
            *out = conns[i];
            return true;
        }
    return false;
}

/* Confirm @p aa / @p init over the air: one empty packet implies the
 * CRCInit, a second (non-empty) packet implying the same value confirms. */
static void confirm_over_air(ble_registry_t *registry, uint32_t aa, uint32_t init)
{
    ble_bitstream_decoder_t dec;
    ble_bitstream_decoder_init(&dec, CH_DATA);
    ble_test_stream_t s;
    ble_test_out_t out;
    const uint8_t payload[2] = {0x5Au, 0xA5u};
    bts_reset(&s);
    stream_data_packet(&s, aa, 0x01u, NULL, 0u, CH_DATA, init);
    stream_zeros(&s, FLUSH_ZEROS);
    stream_data_packet(&s, aa, 0x02u, payload, sizeof(payload), CH_DATA, init);
    stream_zeros(&s, FLUSH_ZEROS);
    bts_feed_collect(&dec, registry, &s, &out);
    TEST_ASSERT(out.count == 1u);
}

/* ---------------------------------------------------------------------------
 * 1. Advertising detection regression (decoder-only framing).
 * ---------------------------------------------------------------------------*/
static void test_adv_regression(void)
{
    ble_bitstream_decoder_t dec;
    ble_bitstream_decoder_init(&dec, CH_ADV);

    const uint8_t payload[8] = {1, 2, 3, 4, 5, 6, 0x02, 0x0A};
    ble_test_stream_t s;
    bts_reset(&s);
    stream_zeros(&s, 37u);          /* unaligned start, no false preambles */
    stream_adv_packet(&s, BLE_PDU_ADV_IND, payload, sizeof(payload), CH_ADV);
    /* The 0xAA preamble preceded by a 0 bit spawns no overlap candidate;
     * trailing zeros let any rescan chain resolve as on a live stream. */
    stream_zeros(&s, FLUSH_ZEROS);

    ble_test_out_t out;
    bts_feed(&dec, &s, &out);

    const ble_frame_t *f = find_frame_by_aa(&out, BLE_ADVERTISING_AA);
    TEST_ASSERT(f != NULL);
    if (f)
    {
        TEST_ASSERT(f->kind == BLE_FRAME_ADVERTISING);
        TEST_ASSERT(f->access_address == BLE_ADVERTISING_AA);
        TEST_ASSERT(f->preamble == 0xAAu);
        TEST_ASSERT(f->crc_init == BLE_CRC_INIT_ADV);
        TEST_ASSERT(f->raw_pdu_bytes == (2u + 8u + 3u));

        ble_packet_t pkt;
        TEST_ASSERT(ble_decode_frame(f, CH_ADV, &pkt) == 0);
        TEST_ASSERT(pkt.is_adv_pdu == 1u);
        TEST_ASSERT(pkt.crc_ok == 1u);
        TEST_ASSERT(pkt.pdu.adv.pdu_type == BLE_PDU_ADV_IND);
    }
}

/* ---------------------------------------------------------------------------
 * 2. Data packet CRC gating + CRCInit recovery (decoder -> registry).
 * ---------------------------------------------------------------------------*/
static void test_data_confirmed(void)
{
    ble_registry_t registry;
    ble_registry_init(&registry, NULL);
    confirm_over_air(&registry, AA_DATA, INIT_DATA);

    ble_bitstream_decoder_t dec;
    ble_bitstream_decoder_init(&dec, CH_DATA);

    const uint8_t payload[4] = {0xDEu, 0xADu, 0xBEu, 0xEFu};
    ble_test_stream_t s;
    bts_reset(&s);
    stream_zeros(&s, 19u);
    stream_data_packet(&s, AA_DATA, 0x02u, payload, sizeof(payload), CH_DATA,
                        INIT_DATA);
    stream_zeros(&s, 23u);

    ble_test_out_t out;
    bts_feed_collect(&dec, &registry, &s, &out);

    TEST_ASSERT(out.count == 1u);
    if (out.count == 1u)
    {
        const ble_frame_t *f = &out.frames[0];
        TEST_ASSERT(f->kind == BLE_FRAME_DATA);
        TEST_ASSERT(f->access_address == AA_DATA);
        TEST_ASSERT(f->crc_init == INIT_DATA);
        TEST_ASSERT(f->crc_ok == 1u);
        TEST_ASSERT(f->raw_pdu_bytes == (2u + 4u + 3u));

        ble_packet_t pkt;
        TEST_ASSERT(ble_decode_frame(f, CH_DATA, &pkt) == 0);
        TEST_ASSERT(pkt.is_adv_pdu == 0u);
        TEST_ASSERT(pkt.pdu.data.llid == 0x02u);
        TEST_ASSERT(pkt.pdu.data.payload_len == 4u);
        TEST_ASSERT(memcmp(pkt.pdu.data.payload, payload, 4u) == 0);
    }

    ble_registry_free(&registry);
}

/* ---------------------------------------------------------------------------
 * 3. Unknown AA, no candidates, len > 0: silently rejected by the gate.
 * ---------------------------------------------------------------------------*/
static void test_data_unknown_aa_silent(void)
{
    ble_registry_t registry;
    ble_registry_init(&registry, NULL);

    ble_bitstream_decoder_t dec;
    ble_bitstream_decoder_init(&dec, CH_DATA);

    const uint8_t payload[6] = {1, 2, 3, 4, 5, 6};
    ble_test_stream_t s;
    bts_reset(&s);
    stream_data_packet(&s, AA_DATA, 0x02u, payload, sizeof(payload), CH_DATA,
                        INIT_DATA);

    ble_test_out_t out;
    bts_feed_collect(&dec, &registry, &s, &out);

    TEST_ASSERT(out.count == 0u);

    /* A brand-new access address must recur (two packets agreeing on the
     * CRCInit, or BLE_REGISTRY_PROMOTE_THRESHOLD frames) before it earns a
     * slot, so a one-off unknown AA leaves no entry behind. */
    ble_connection_snapshot_t snap;
    TEST_ASSERT(!find_conn(&registry, AA_DATA, &snap));

    ble_registry_free(&registry);
}

/* ---------------------------------------------------------------------------
 * 4. Idle link: empty packets alone confirm (each implies the CRCInit; two
 *    distinct packets agreeing confirm), then non-empty packets verify.
 * ---------------------------------------------------------------------------*/
static void test_recovery_lifecycle(void)
{
    ble_registry_t registry;
    ble_registry_init(&registry, NULL);

    ble_bitstream_decoder_t dec;
    ble_bitstream_decoder_init(&dec, CH_DATA);

    ble_test_stream_t s;
    ble_test_out_t out;

    /* Phase 1: one empty packet: pending only, nothing surfaced. */
    bts_reset(&s);
    stream_data_packet(&s, AA_DATA, 0x01u, NULL, 0u, CH_DATA, INIT_DATA);
    stream_zeros(&s, FLUSH_ZEROS);
    bts_feed_collect(&dec, &registry, &s, &out);
    TEST_ASSERT(out.count == 0u);
    ble_connection_snapshot_t snap;
    TEST_ASSERT(!find_conn(&registry, AA_DATA, &snap));

    /* Phase 2: a second empty packet (SN/NESN toggled) agrees -> the AA
     * is promoted and confirmed at once, and the packet is surfaced. */
    bts_reset(&s);
    stream_data_packet(&s, AA_DATA, 0x0Du, NULL, 0u, CH_DATA, INIT_DATA);
    stream_zeros(&s, FLUSH_ZEROS);
    bts_feed_collect(&dec, &registry, &s, &out);
    TEST_ASSERT(out.count == 1u);
    TEST_ASSERT(find_conn(&registry, AA_DATA, &snap));
    TEST_ASSERT(snap.state == BLE_CONNECTION_CONFIRMED);
    TEST_ASSERT(snap.crc_init == INIT_DATA);
    TEST_ASSERT(snap.candidate_count == 0u);
    TEST_ASSERT(snap.total_packets == 2u);

    /* Phase 3: non-empty packets verify against the confirmed CRCInit. */
    const uint8_t payload[5] = {9, 8, 7, 6, 5};
    bts_reset(&s);
    stream_data_packet(&s, AA_DATA, 0x02u, payload, sizeof(payload), CH_DATA,
                        INIT_DATA);
    stream_zeros(&s, FLUSH_ZEROS);
    bts_feed_collect(&dec, &registry, &s, &out);
    TEST_ASSERT(out.count == 1u);

    ble_registry_free(&registry);
}

/* ---------------------------------------------------------------------------
 * 5. CONNECT_IND seeding: valid seed proves on a data channel; corrupt seed
 *    is ignored. Two decoders share one registry (as in the real session).
 * ---------------------------------------------------------------------------*/
static void push_connect_ind(ble_test_stream_t *s, uint8_t ch,
                              uint32_t conn_aa, uint32_t conn_crc_init)
{
    /* CONNECT_IND payload: InitA(6) + AdvA(6) + LLData(22) = 34 bytes. */
    uint8_t payload[34];
    memset(payload, 0, sizeof(payload));
    for (unsigned int i = 0; i < 6u; i++)
        payload[i] = (uint8_t)(0x11u * (i + 1u));
    for (unsigned int i = 0; i < 6u; i++)
        payload[6u + i] = (uint8_t)(0x22u * (i + 1u));
    uint8_t *ll = &payload[12];
    ll[0] = (uint8_t)(conn_aa & 0xFFu);
    ll[1] = (uint8_t)((conn_aa >> 8u) & 0xFFu);
    ll[2] = (uint8_t)((conn_aa >> 16u) & 0xFFu);
    ll[3] = (uint8_t)((conn_aa >> 24u) & 0xFFu);
    ll[4] = (uint8_t)(conn_crc_init & 0xFFu);
    ll[5] = (uint8_t)((conn_crc_init >> 8u) & 0xFFu);
    ll[6] = (uint8_t)((conn_crc_init >> 16u) & 0xFFu);
    ll[21] = 0x07u;   /* hop=7, sca=0 */

    stream_adv_packet(s, BLE_PDU_CONNECT_IND, payload, sizeof(payload), ch);
}

static void test_connect_ind_seeding(void)
{
    ble_registry_t registry;
    ble_registry_init(&registry, NULL);

    ble_bitstream_decoder_t dec_adv, dec_data;
    ble_bitstream_decoder_init(&dec_adv, CH_ADV);
    ble_bitstream_decoder_init(&dec_data, CH_DATA);

    ble_test_stream_t s;
    ble_test_out_t out;

    /* Valid CONNECT_IND on the advertising channel: emitted as an adv
     * frame AND seeds a (still unproven) candidate. */
    bts_reset(&s);
    push_connect_ind(&s, CH_ADV, AA_DATA, INIT_DATA);
    bts_feed_collect(&dec_adv, &registry, &s, &out);
    TEST_ASSERT(out.count == 1u);
    if (out.count == 1u)
        TEST_ASSERT(out.frames[0].kind == BLE_FRAME_ADVERTISING);

    ble_connection_snapshot_t snap;
    TEST_ASSERT(find_conn(&registry, AA_DATA, &snap));
    TEST_ASSERT(snap.state == BLE_CONNECTION_COLLECTING);
    TEST_ASSERT(snap.candidate_count == 1u);

    /* Data packet on a different decoder proves the seeded candidate. */
    const uint8_t payload[3] = {0x11u, 0x22u, 0x33u};
    bts_reset(&s);
    stream_data_packet(&s, AA_DATA, 0x02u, payload, sizeof(payload), CH_DATA,
                        INIT_DATA);
    bts_feed_collect(&dec_data, &registry, &s, &out);
    TEST_ASSERT(out.count == 1u);

    TEST_ASSERT(find_conn(&registry, AA_DATA, &snap));
    TEST_ASSERT(snap.state == BLE_CONNECTION_CONFIRMED);
    TEST_ASSERT(snap.crc_init == INIT_DATA);

    ble_registry_free(&registry);
}

static void test_connect_ind_corrupt_no_seed(void)
{
    ble_registry_t registry;
    ble_registry_init(&registry, NULL);

    ble_bitstream_decoder_t dec_adv, dec_data;
    ble_bitstream_decoder_init(&dec_adv, CH_ADV);
    ble_bitstream_decoder_init(&dec_data, CH_DATA);

    ble_test_stream_t s;
    ble_test_out_t out;

    /* Corrupt one bit inside the CONNECT_IND payload (air bit 120 is well
     * inside the whitened PDU region). */
    bts_reset(&s);
    push_connect_ind(&s, CH_ADV, AA_DATA, INIT_DATA);
    s.bytes[120u / 8u] ^= (uint8_t)(1u << (120u % 8u));
    bts_feed_collect(&dec_adv, &registry, &s, &out);

    /* The adv frame is still surfaced (advertising is not CRC-gated in the
     * framer), but its CRC fails so nothing is seeded. */
    TEST_ASSERT(out.count == 1u);
    ble_connection_snapshot_t snap;
    TEST_ASSERT(!find_conn(&registry, AA_DATA, &snap));

    /* The data packet now has no candidate to prove -> rejected. */
    const uint8_t payload[3] = {0x11u, 0x22u, 0x33u};
    bts_reset(&s);
    stream_data_packet(&s, AA_DATA, 0x02u, payload, sizeof(payload), CH_DATA,
                        INIT_DATA);
    bts_feed_collect(&dec_data, &registry, &s, &out);
    TEST_ASSERT(out.count == 0u);

    ble_registry_free(&registry);
}

/* ---------------------------------------------------------------------------
 * 6. Rescan: a false candidate swallows a real packet. The real packet must
 *    still be emitted (bits are only rejected up to the next preamble).
 *    Decoder-only: find the real frame by access address.
 * ---------------------------------------------------------------------------*/
static void test_rescan_swallowed_packet(void)
{
    ble_bitstream_decoder_t dec;
    ble_bitstream_decoder_init(&dec, CH_DATA);

    const uint8_t payload[8] = {1, 3, 5, 7, 9, 11, 13, 15};
    ble_test_stream_t real, s;
    bts_reset(&real);
    stream_data_packet(&real, AA_DATA, 0x02u, payload, sizeof(payload),
                        CH_DATA, INIT_DATA);
    TEST_ASSERT(real.count == 144u);

    /* False candidate: zero AA + header with a large clean length. Its
     * body starts with the real packet, zero-filled after. An 8-zero gap
     * separates the false header from the real packet so no straddle
     * window into the real preamble forms a phantom preamble. */
    bts_reset(&s);
    unsigned int len = stream_false_prefix(&s, CH_DATA, 20u);
    TEST_ASSERT(len >= 20u);
    unsigned int body_bits = (2u + len + BLE_CRC_BYTES) * 8u;
    stream_zeros(&s, 8u);
    for (unsigned int i = 0; i < real.count; i++)
        bts_push_bit(&s, (uint8_t)((real.bytes[i / 8u] >> (i % 8u)) & 1u));
    stream_zeros(&s, body_bits - 16u - 8u - real.count);

    /* Sanity: the first preamble after the false one is the real one. */
    EXPECT_FIRST_PREAMBLE(&s, 64u);

    ble_test_out_t out;
    bts_feed(&dec, &s, &out);

    const ble_frame_t *f = find_frame_by_aa(&out, AA_DATA);
    TEST_ASSERT(f != NULL);
    if (f)
    {
        TEST_ASSERT(f->kind == BLE_FRAME_DATA);
        TEST_ASSERT(f->access_address == AA_DATA);
        TEST_ASSERT(f->raw_pdu_bytes == (2u + 8u + 3u));
        /* Found by rescanning buffered bits, yet stamped with the bit
         * count just past its own AA: preamble at 64, AA ends at 104. */
        TEST_ASSERT(f->aa_end_bit == 64u + 8u + 32u);
    }
}

/* Variant: the real packet straddles the end of the false candidate, so
 * collection must resume from backlog and finish with live bits. */
static void test_rescan_straddling_packet(void)
{
    ble_bitstream_decoder_t dec;
    ble_bitstream_decoder_init(&dec, CH_DATA);

    const uint8_t payload[8] = {1, 3, 5, 7, 9, 11, 13, 15};
    ble_test_stream_t real, s;
    bts_reset(&real);
    stream_data_packet(&real, AA_DATA, 0x02u, payload, sizeof(payload),
                        CH_DATA, INIT_DATA);

    /* False candidate of 40+232..312 bits; the real packet starts 200
     * bits into its body so it ends past the false candidate. */
    bts_reset(&s);
    unsigned int len = stream_false_prefix(&s, CH_DATA, 24u);
    TEST_ASSERT(len >= 24u && len <= 39u);
    stream_zeros(&s, 200u);
    for (unsigned int i = 0; i < real.count; i++)
        bts_push_bit(&s, (uint8_t)((real.bytes[i / 8u] >> (i % 8u)) & 1u));

    /* Sanity: the first preamble after the false one is the real one at
     * bit 56+200 = 256. */
    EXPECT_FIRST_PREAMBLE(&s, 256u);

    ble_test_out_t out;
    bts_feed(&dec, &s, &out);

    const ble_frame_t *f = find_frame_by_aa(&out, AA_DATA);
    TEST_ASSERT(f != NULL);
    if (f)
    {
        TEST_ASSERT(f->kind == BLE_FRAME_DATA);
        TEST_ASSERT(f->access_address == AA_DATA);
        TEST_ASSERT(f->raw_pdu_bytes == (2u + 8u + 3u));
    }
}

/* ---------------------------------------------------------------------------
 * 7. Nested false preambles: the rescan must unwind through multiple false
 *    candidates before reaching the real packet.
 * ---------------------------------------------------------------------------*/
static void test_rescan_nested(void)
{
    ble_bitstream_decoder_t dec;
    ble_bitstream_decoder_init(&dec, CH_DATA);

    /* Outer false candidate: zero AA + large clean length. Its body holds
     * an inner false candidate (zero AA, small clean length) after zeros. */
    ble_test_stream_t s;
    bts_reset(&s);
    unsigned int outer_len = stream_false_prefix(&s, CH_DATA, 60u);
    TEST_ASSERT(outer_len >= 60u);
    unsigned int outer_body = (2u + outer_len + BLE_CRC_BYTES) * 8u;
    stream_zeros(&s, 100u);

    unsigned int inner_start = s.count;
    unsigned int inner_len = stream_false_prefix(&s, CH_DATA, 0u);
    unsigned int inner_bits = 40u + (2u + inner_len + BLE_CRC_BYTES) * 8u;
    stream_zeros(&s, (2u + inner_len + BLE_CRC_BYTES) * 8u - 16u);

    stream_zeros(&s, outer_body - 16u - 100u - inner_bits);

    /* Sanity: the first preamble after the outer one is the inner one. */
    EXPECT_FIRST_PREAMBLE(&s, inner_start);

    /* Then the real packet arrives on live bits. */
    const uint8_t payload[4] = {0xCAu, 0xFEu, 0xBAu, 0xBEu};
    stream_data_packet(&s, AA_DATA, 0x02u, payload, sizeof(payload), CH_DATA,
                        INIT_DATA);
    stream_zeros(&s, FLUSH_ZEROS);

    ble_test_out_t out;
    bts_feed(&dec, &s, &out);

    const ble_frame_t *f = find_frame_by_aa(&out, AA_DATA);
    TEST_ASSERT(f != NULL);
    if (f)
    {
        TEST_ASSERT(f->kind == BLE_FRAME_DATA);
        TEST_ASSERT(f->access_address == AA_DATA);
        TEST_ASSERT(f->raw_pdu_bytes == (2u + 4u + 3u));
    }
}

/* ---------------------------------------------------------------------------
 * 8. Preamble overlap at a 1-bit offset must not wedge the detector.
 * ---------------------------------------------------------------------------*/
static void test_preamble_overlap(void)
{
    ble_bitstream_decoder_t dec;
    ble_bitstream_decoder_init(&dec, CH_DATA);

    ble_test_stream_t s;
    bts_reset(&s);
    /* 0xAA air bits are 0,1,0,1,0,1,0,1; appending a 0 bit forms a 0x55
     * preamble at bit offset 1. */
    bts_push_preamble(&s, 0xAAu);
    bts_push_bit(&s, 0u);
    stream_zeros(&s, 64u);

    const uint8_t payload[2] = {0x42u, 0x24u};
    stream_data_packet(&s, AA_DATA, 0x02u, payload, sizeof(payload), CH_DATA,
                        INIT_DATA);
    stream_zeros(&s, FLUSH_ZEROS);

    ble_test_out_t out;
    bts_feed(&dec, &s, &out);

    const ble_frame_t *f = find_frame_by_aa(&out, AA_DATA);
    TEST_ASSERT(f != NULL);
    if (f)
        TEST_ASSERT(f->access_address == AA_DATA);
}

/* ---------------------------------------------------------------------------
 * 9. Maximum-length data packet (len=255) (decoder-only framing).
 * ---------------------------------------------------------------------------*/
static void test_max_length(void)
{
    ble_bitstream_decoder_t dec;
    ble_bitstream_decoder_init(&dec, CH_DATA);

    uint8_t payload[BLE_LL_PAYLOAD_MAX_BYTES];
    for (unsigned int i = 0; i < sizeof(payload); i++)
            payload[i] = (uint8_t)(i * 7u + 3u);

    ble_test_stream_t s;
    bts_reset(&s);
    stream_data_packet(&s, AA_DATA, 0x02u, payload, sizeof(payload), CH_DATA,
                        INIT_DATA);

    ble_test_out_t out;
    bts_feed(&dec, &s, &out);

    const ble_frame_t *f = find_frame_by_aa(&out, AA_DATA);
    TEST_ASSERT(f != NULL);
    if (f)
    {
        TEST_ASSERT(f->raw_pdu_bytes ==
                    (2u + BLE_LL_PAYLOAD_MAX_BYTES + BLE_CRC_BYTES));
        ble_packet_t pkt;
        TEST_ASSERT(ble_decode_frame(f, CH_DATA, &pkt) == 0);
        TEST_ASSERT(pkt.pdu.data.payload_len == BLE_LL_PAYLOAD_MAX_BYTES);
        TEST_ASSERT(memcmp(pkt.pdu.data.payload, payload,
                            BLE_LL_PAYLOAD_MAX_BYTES) == 0);
    }
}

/* ---------------------------------------------------------------------------
 * 10. A garbage (huge) length on an unconfirmed AA must not wedge the
 *     detector: the real packet inside it is still recovered.
 * ---------------------------------------------------------------------------*/
static void test_garbage_length_recovery(void)
{
    ble_bitstream_decoder_t dec;
    ble_bitstream_decoder_init(&dec, CH_DATA);

    const uint8_t payload[4] = {0x0Au, 0x0Bu, 0x0Cu, 0x0Du};
    ble_test_stream_t s;
    bts_reset(&s);
    /* Maximum garbage length (or the closest clean one below it). */
    unsigned int len = stream_false_prefix(&s, CH_DATA, 255u);
    TEST_ASSERT(len == 255u);
    unsigned int body_bits = (2u + len + BLE_CRC_BYTES) * 8u;
    stream_zeros(&s, 40u);
    stream_data_packet(&s, AA_DATA, 0x02u, payload, sizeof(payload), CH_DATA,
                        INIT_DATA);
    stream_zeros(&s, body_bits - 16u - 40u - 112u);

    /* Sanity: the first preamble after the false one is the real one. */
    EXPECT_FIRST_PREAMBLE(&s, 96u);

    ble_test_out_t out;
    bts_feed(&dec, &s, &out);

    const ble_frame_t *f = find_frame_by_aa(&out, AA_DATA);
    TEST_ASSERT(f != NULL);
    if (f)
        TEST_ASSERT(f->access_address == AA_DATA);
}

/* ---------------------------------------------------------------------------
 * 11. Unified classification: the advertising AA takes the advertising path
 *     on ANY channel — advertising PDUs appearing on data channels stay
 *     visible (they indicate a genuine bug or a diagnosable misread).
 * ---------------------------------------------------------------------------*/
static void test_adv_aa_on_data_channel_adv_path(void)
{
    ble_bitstream_decoder_t dec;
    ble_bitstream_decoder_init(&dec, CH_DATA);

    const uint8_t payload[8] = {1, 2, 3, 4, 5, 6, 0x02, 0x0A};
    ble_test_stream_t s;
    bts_reset(&s);
    stream_adv_packet(&s, BLE_PDU_ADV_IND, payload, sizeof(payload), CH_DATA);

    ble_test_out_t out;
    bts_feed(&dec, &s, &out);

    const ble_frame_t *f = find_frame_by_aa(&out, BLE_ADVERTISING_AA);
    TEST_ASSERT(f != NULL);
    if (f)
    {
        TEST_ASSERT(f->kind == BLE_FRAME_ADVERTISING);
        TEST_ASSERT(f->access_address == BLE_ADVERTISING_AA);
        TEST_ASSERT(f->crc_init == BLE_CRC_INIT_ADV);

        ble_packet_t pkt;
        TEST_ASSERT(ble_decode_frame(f, CH_DATA, &pkt) == 0);
        TEST_ASSERT(pkt.is_adv_pdu == 1u);
        TEST_ASSERT(pkt.crc_ok == 1u);
    }
}

/* A rescan-spawned adv-AA candidate on a data channel surfaces as an
 * advertising frame (ungated path) — visibility over masking. */
static void test_rescan_adv_aa_visible(void)
{
    ble_bitstream_decoder_t dec;
    ble_bitstream_decoder_init(&dec, CH_DATA);

    ble_test_stream_t s;
    bts_reset(&s);
    /* Outer false candidate (zero AA, big clean length) whose body holds a
     * junk candidate (preamble + adv AA + garbage header). The junk 0xAA
     * is preceded by a zero bit (no overlap candidate) — generous trailing
     * zeros let the chain resolve as it would on a continuous stream. */
    unsigned int len = stream_false_prefix(&s, CH_DATA, 60u);
    TEST_ASSERT(len >= 60u);
    stream_zeros(&s, 64u);
    bts_push_preamble(&s, 0xAAu);
    bts_push_aa(&s, BLE_ADVERTISING_AA);
    stream_whitened_header(&s, 0x0Eu, 30u, CH_DATA);
    stream_zeros(&s, (2u + 30u + BLE_CRC_BYTES) * 8u - 16u);
    stream_zeros(&s, FLUSH_ZEROS);

    ble_test_out_t out;
    bts_feed(&dec, &s, &out);

    /* The junk advertising frame, found by the advertising AA. */
    const ble_frame_t *f = find_frame_by_aa(&out, BLE_ADVERTISING_AA);
    TEST_ASSERT(f != NULL);
    if (f)
    {
        TEST_ASSERT(f->kind == BLE_FRAME_ADVERTISING);
        TEST_ASSERT(f->access_address == BLE_ADVERTISING_AA);

        ble_packet_t pkt;
        TEST_ASSERT(ble_decode_frame(f, CH_DATA, &pkt) == 0);
        TEST_ASSERT(pkt.crc_ok == 0u);   /* distinguishable as a misread */
    }
}

/* ---------------------------------------------------------------------------
 * 12. Advertising frames are NOT CRC-gated in the framer: a corrupted adv
 *     packet is still emitted (and the codec flags crc_ok=0).
 * ---------------------------------------------------------------------------*/
static void test_adv_crc_fail_still_emitted(void)
{
    ble_bitstream_decoder_t dec;
    ble_bitstream_decoder_init(&dec, CH_ADV);

    const uint8_t payload[8] = {1, 2, 3, 4, 5, 6, 0x02, 0x0A};
    ble_test_stream_t s;
    bts_reset(&s);
    stream_adv_packet(&s, BLE_PDU_ADV_IND, payload, sizeof(payload), CH_ADV);
    /* Flip a bit inside the whitened PDU region. */
    s.bytes[100u / 8u] ^= (uint8_t)(1u << (100u % 8u));

    ble_test_out_t out;
    bts_feed(&dec, &s, &out);

    const ble_frame_t *f = find_frame_by_aa(&out, BLE_ADVERTISING_AA);
    TEST_ASSERT(f != NULL);
    if (f)
    {
        ble_packet_t pkt;
        TEST_ASSERT(ble_decode_frame(f, CH_ADV, &pkt) == 0);
        TEST_ASSERT(pkt.crc_ok == 0u);
    }
}

/* ---------------------------------------------------------------------------
 * 13. NULL guards and empty-queue behaviour.
 * ---------------------------------------------------------------------------*/
static void test_decoder_null_guards(void)
{
    ble_bitstream_decoder_t dec;
    ble_frame_t f;

    ble_bitstream_decoder_init(NULL, 0u); /* must not crash */
    TEST_ASSERT(ble_bitstream_decoder_push_bit(NULL, 1u) == BLE_ERROR);
    TEST_ASSERT(ble_bitstream_decoder_get_frame(NULL, &f) == -1);

    ble_bitstream_decoder_init(&dec, CH_DATA);
    TEST_ASSERT(ble_bitstream_decoder_get_frame(&dec, NULL) == -1);
    TEST_ASSERT(ble_bitstream_decoder_get_frame(&dec, &f) == -1);
}

/* ---------------------------------------------------------------------------
 * 14. Implausible access addresses are rejected silently (decoder-only).
 * ---------------------------------------------------------------------------*/
static void test_implausible_aa_rejected(void)
{
    const uint32_t bad_aas[2] = {0x00000000u, 0xFFFFFFFFu};
    for (unsigned int k = 0u; k < 2u; k++)
    {
        ble_bitstream_decoder_t dec;
        ble_bitstream_decoder_init(&dec, CH_DATA);

        const uint8_t payload[4] = {1, 2, 3, 4};
        ble_test_stream_t s;
        bts_reset(&s);
        stream_data_packet(&s, bad_aas[k], 0x02u, payload, sizeof(payload),
                           CH_DATA, INIT_DATA);
        stream_zeros(&s, FLUSH_ZEROS);

        ble_test_out_t out;
        bts_feed(&dec, &s, &out);
        TEST_ASSERT(find_frame_by_aa(&out, bad_aas[k]) == NULL);
    }
}

/* Spec AA rules (Core Vol 6 Part B 2.1.2), one vector per rule. */
static void test_aa_rules(void)
{
    TEST_ASSERT(ble_data_aa_plausible(AA_DATA));
    TEST_ASSERT(ble_data_aa_plausible(0x12345678u));
    TEST_ASSERT(ble_data_aa_plausible(0xAF9A9BB1u));
    TEST_ASSERT(!ble_data_aa_plausible(0x00000000u));    /* run */
    TEST_ASSERT(!ble_data_aa_plausible(0x8E89BED6u));    /* advertising AA */
    TEST_ASSERT(!ble_data_aa_plausible(0x8E89BED7u));    /* 1 bit from it */
    TEST_ASSERT(!ble_data_aa_plausible(0x5A5A5A5Au));    /* equal octets */
    TEST_ASSERT(!ble_data_aa_plausible(0x5555A555u));    /* > 24 transitions */
    TEST_ASSERT(!ble_data_aa_plausible(0x03E9BED6u));    /* < 2 MSB transitions */
    TEST_ASSERT(!ble_data_aa_plausible(0xF0E9BED6u));
}

/* LE 2M: a 16-bit preamble frames advertising and data packets (stamped
 * LE 2M); an 8-bit preamble alone does not; noise between packets and a
 * packet right after a false alternating run still decode. */
static void test_le2m_framing(void)
{
    ble_bitstream_decoder_t dec;
    ble_bitstream_decoder_init_phy(&dec, CH_DATA, RECEIVER_PHY_LE_2M);
    TEST_ASSERT(dec.phy == RECEIVER_PHY_LE_2M && dec.pre_bits == 16u);

    const uint8_t payload[6] = {1, 2, 3, 4, 5, 6};
    ble_test_stream_t s;
    ble_test_out_t out;
    uint32_t rng = 0x2D2Du;

    /* 2M packet: 16-bit preamble. */
    bts_reset(&s);
    bts_push_noise(&s, 37u, &rng);
    bts_push_preamble(&s, bts_preamble_for_aa(AA_DATA));
    stream_data_packet(&s, AA_DATA, 0x02u, payload, sizeof(payload), CH_DATA,
                       INIT_DATA);
    bts_push_noise(&s, 53u, &rng);
    /* Same packet with only an 8-bit preamble (a 1M packet): not framed. */
    stream_zeros(&s, 8u);
    stream_data_packet(&s, AA_DATA + 2u, 0x02u, payload, sizeof(payload),
                       CH_DATA, INIT_DATA);
    stream_zeros(&s, FLUSH_ZEROS);
    bts_feed(&dec, &s, &out);
    const ble_frame_t *f = find_frame_by_aa(&out, AA_DATA);
    TEST_ASSERT(f != NULL);
    if (f)
    {
        TEST_ASSERT(f->phy == RECEIVER_PHY_LE_2M);
        TEST_ASSERT(f->raw_pdu_bytes == 2u + sizeof(payload) + 3u);
        TEST_ASSERT(f->aa_end_bit == 37u + 16u + 32u);
        ble_packet_t pkt;
        ble_frame_t fr = *f;
        fr.crc_init = INIT_DATA;
        TEST_ASSERT(ble_decode_frame(&fr, CH_DATA, &pkt) == 0);
        TEST_ASSERT(pkt.phy == RECEIVER_PHY_LE_2M);
        TEST_ASSERT(pkt.pdu.data.payload_len == sizeof(payload) &&
                    memcmp(pkt.pdu.data.payload, payload, sizeof(payload)) == 0);
    }
    TEST_ASSERT(find_frame_by_aa(&out, AA_DATA + 2u) == NULL);

    /* A longer alternating run before the 2M preamble still frames it. */
    ble_bitstream_decoder_init_phy(&dec, CH_DATA, RECEIVER_PHY_LE_2M);
    bts_reset(&s);
    stream_zeros(&s, 3u);
    bts_push_preamble(&s, bts_preamble_for_aa(AA_DATA));
    bts_push_preamble(&s, bts_preamble_for_aa(AA_DATA));
    bts_push_preamble(&s, bts_preamble_for_aa(AA_DATA));
    stream_data_packet(&s, AA_DATA, 0x01u, NULL, 0u, CH_DATA, INIT_DATA);
    stream_zeros(&s, FLUSH_ZEROS);
    bts_feed(&dec, &s, &out);
    TEST_ASSERT(find_frame_by_aa(&out, AA_DATA) != NULL);

    /* Advertising on 2M (secondary channel AUX PDUs use the adv AA). */
    ble_bitstream_decoder_init_phy(&dec, CH_DATA, RECEIVER_PHY_LE_2M);
    const uint8_t adv[8] = {0x0Au, 0x0Bu, 0x0Cu, 0x0Du, 0x0Eu, 0x0Fu, 0x02, 0x0A};
    bts_reset(&s);
    bts_push_preamble(&s, bts_preamble_for_aa(BLE_ADVERTISING_AA));
    stream_adv_packet(&s, BLE_PDU_ADV_IND, adv, sizeof(adv), CH_DATA);
    stream_zeros(&s, FLUSH_ZEROS);
    bts_feed(&dec, &s, &out);
    f = find_frame_by_aa(&out, BLE_ADVERTISING_AA);
    TEST_ASSERT(f != NULL && f->phy == RECEIVER_PHY_LE_2M);
}

/* ---------------------------------------------------------------------------
 * 15. Implausible data headers are rejected: LLID==00 and RFU!=0.
 * ---------------------------------------------------------------------------*/
static void test_implausible_header_rejected(void)
{
    /* LLID==00 with a clean length, and LLID==2 with RFU bits set. */
    const uint8_t bad_hdr0[2] = {0x00u, 0xE2u};
    for (unsigned int k = 0u; k < 2u; k++)
    {
        ble_bitstream_decoder_t dec;
        ble_bitstream_decoder_init(&dec, CH_DATA);

        const uint8_t payload[4] = {5, 6, 7, 8};
        ble_test_stream_t s;
        bts_reset(&s);
        stream_data_packet(&s, AA_DATA, bad_hdr0[k], payload, sizeof(payload),
                           CH_DATA, INIT_DATA);
        stream_zeros(&s, FLUSH_ZEROS);

        ble_test_out_t out;
        bts_feed(&dec, &s, &out);
        TEST_ASSERT(find_frame_by_aa(&out, AA_DATA) == NULL);
    }
}

/* ---------------------------------------------------------------------------
 * 16. Preamble/AA mismatch is rejected (decoder-only).
 * ---------------------------------------------------------------------------*/
static void test_preamble_mismatch_rejected(void)
{
    ble_bitstream_decoder_t dec;
    ble_bitstream_decoder_init(&dec, CH_DATA);

    /* AA_DATA bit0 is 1, so the legal preamble is 0x55; feed 0xAA. */
    TEST_ASSERT((AA_DATA & 1u) == 1u);
    const uint8_t payload[4] = {9, 9, 9, 9};
    uint8_t pdu[2u + sizeof(payload)];
    pdu[0] = 0x02u;
    pdu[1] = (uint8_t)sizeof(payload);
    memcpy(&pdu[2], payload, sizeof(payload));

    ble_test_stream_t s;
    bts_reset(&s);
    bts_push_preamble(&s, 0xAAu); /* wrong: must be 0x55 for this AA */
    bts_push_aa(&s, AA_DATA);
    bts_push_pdu(&s, pdu, sizeof(pdu), CH_DATA, INIT_DATA);
    stream_zeros(&s, FLUSH_ZEROS);

    ble_test_out_t out;
    bts_feed(&dec, &s, &out);
    TEST_ASSERT(find_frame_by_aa(&out, AA_DATA) == NULL);
}

/* ---------------------------------------------------------------------------
 * 17. The pending queue is bounded: 12 back-to-back packets surface at most
 *     BLE_DEC_FRAME_QUEUE frames; every push still reports VALID_PACKET.
 * ---------------------------------------------------------------------------*/
static void test_pending_queue_bounded(void)
{
    ble_bitstream_decoder_t dec;
    ble_bitstream_decoder_init(&dec, CH_DATA);

    const uint8_t payload[2] = {0x11u, 0x22u};
    ble_test_stream_t pkt;
    bts_reset(&pkt);
    stream_data_packet(&pkt, AA_DATA, 0x02u, payload, sizeof(payload),
                       CH_DATA, INIT_DATA);

    unsigned int valids = 0u;
    for (unsigned int n = 0u; n < 12u; n++)
    {
        for (unsigned int i = 0u; i < pkt.count; i++)
        {
            uint8_t b = (uint8_t)((pkt.bytes[i / 8u] >> (i % 8u)) & 1u);
            if (ble_bitstream_decoder_push_bit(&dec, b) == BLE_VALID_PACKET)
                valids++;
        }
        /* Small gap: no phantom preambles in zeros, keeps packets clean. */
        for (unsigned int i = 0u; i < 64u; i++)
            if (ble_bitstream_decoder_push_bit(&dec, 0u) == BLE_VALID_PACKET)
                valids++;
    }

    unsigned int retrieved = 0u;
    ble_frame_t f;
    while (ble_bitstream_decoder_get_frame(&dec, &f) == 0)
    {
        TEST_ASSERT(f.access_address == AA_DATA);
        retrieved++;
        if (retrieved > BLE_DEC_FRAME_QUEUE + 4u)
            break; /* safety: never loop forever */
    }
    TEST_ASSERT(valids >= 12u);
    TEST_ASSERT(retrieved == BLE_DEC_FRAME_QUEUE);
    TEST_ASSERT(ble_bitstream_decoder_get_frame(&dec, &f) == -1);
}

/* ---------------------------------------------------------------------------
 * 18. Re-init mid-packet discards partial state.
 * ---------------------------------------------------------------------------*/
static void test_reinit_discards_partial(void)
{
    ble_bitstream_decoder_t dec;
    ble_bitstream_decoder_init(&dec, CH_DATA);

    const uint8_t payload[4] = {1, 2, 3, 4};
    ble_test_stream_t s;
    bts_reset(&s);
    stream_data_packet(&s, AA_DATA, 0x02u, payload, sizeof(payload),
                       CH_DATA, INIT_DATA);

    /* Feed only the preamble + AA, then reset. */
    for (unsigned int i = 0u; i < 40u; i++)
    {
        uint8_t b = (uint8_t)((s.bytes[i / 8u] >> (i % 8u)) & 1u);
        ble_bitstream_decoder_push_bit(&dec, b);
    }
    ble_bitstream_decoder_init(&dec, CH_DATA);
    ble_frame_t f;
    TEST_ASSERT(ble_bitstream_decoder_get_frame(&dec, &f) == -1);

    /* A full packet still decodes after the reset. */
    ble_test_out_t out;
    bts_feed(&dec, &s, &out);
    TEST_ASSERT(find_frame_by_aa(&out, AA_DATA) != NULL);
}

int main(void)
{
    test_adv_regression();
    test_data_confirmed();
    test_data_unknown_aa_silent();
    test_recovery_lifecycle();
    test_connect_ind_seeding();
    test_connect_ind_corrupt_no_seed();
    test_rescan_swallowed_packet();
    test_rescan_straddling_packet();
    test_rescan_nested();
    test_preamble_overlap();
    test_max_length();
    test_garbage_length_recovery();
    test_adv_aa_on_data_channel_adv_path();
    test_rescan_adv_aa_visible();
    test_adv_crc_fail_still_emitted();
    test_decoder_null_guards();
    test_implausible_aa_rejected();
    test_aa_rules();
    test_le2m_framing();
    test_implausible_header_rejected();
    test_preamble_mismatch_rejected();
    test_pending_queue_bounded();
    test_reinit_discards_partial();

    return test_finish("test_ble_bitstream_decoder");
}
