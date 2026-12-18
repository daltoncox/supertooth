/**
 * @file test_bredr_codec.c
 * @brief BR/EDR codec: packet-type table, header decode/HEC, whitening,
 *        FEC block counting, address formatting, and full-frame decode of
 *        synthetic DH1/DM1/DM3/AUX1 packets, EDR type names and PHY
 *        reconciliation. Also covers the shared bt_bits helpers.
 */

#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "bredr_codec.h"
#include "bt_bits.h"
#include "bredr_test_frames.h"
#include "test_assert.h"

#define UAP 0x47u
#define CLK6 17u

/* A single-slot ACL frame on LT_ADDR 3 carrying @p user bytes. */
static void build_acl_frame(bredr_frame_t *f, uint8_t type, const uint8_t *user,
                            unsigned int len)
{
    test_build_acl_frame(f, type, 3u, UAP, CLK6, user, len, 0u);
}

/* Whitening/HEC aliasing: for CLK1-6 pairs 63/0 and 31/32 every header
 * valid under one is valid under the other; no other adjacent pair. */
static void test_clk6_alias(void)
{
    for (unsigned int c = 0; c < 64u; c++)
    {
        int alias = bredr_clk6_alias((uint8_t)c);
        unsigned int both_next = 0u;
        for (unsigned int d = 0; d < 1024u; d += 13u)
        {
            bredr_frame_t f;
            memset(&f, 0, sizeof(f));
            f.has_header = 1u;
            f.header_raw = test_encode_header(d & 7u, (d >> 3) & 15u, (d >> 7) & 1u,
                                              (d >> 8) & 1u, (d >> 9) & 1u, UAP,
                                              (uint8_t)c);
            if (alias >= 0)
                CHECK(bredr_header_hec_ok(&f, UAP, (uint8_t)alias, BREDR_HEADER_FEC_STRICT),
                      "clk6 %u header %u aliases", c, d);
            both_next += bredr_header_hec_ok(&f, UAP, (uint8_t)((c + 1u) & 63u),
                                             BREDR_HEADER_FEC_STRICT);
        }
        if (c != 31u && c != 63u)
            CHECK(both_next < 10u, "clk6 %u/%u unexpectedly alias", c, (c + 1u) & 63u);
    }
    TEST_ASSERT(bredr_clk6_alias(0u) == 63 && bredr_clk6_alias(63u) == 0);
    TEST_ASSERT(bredr_clk6_alias(31u) == 32 && bredr_clk6_alias(32u) == 31);
    TEST_ASSERT(bredr_clk6_alias(1u) == -1 && bredr_clk6_alias(30u) == -1);
}

static void test_type_table(void)
{
    static const struct {
        uint8_t type;
        const char *name;
        bredr_payload_family_t family;
        bredr_fec_mode_t fec;
        unsigned int air, hdr, max_user, sync;
    } spec[] = {
        {BREDR_PT_NULL, "NULL", BREDR_PAYLOAD_FAMILY_CONTROL, BREDR_FEC_MODE_NONE, 0, 0, 0, 0},
        {BREDR_PT_POLL, "POLL", BREDR_PAYLOAD_FAMILY_CONTROL, BREDR_FEC_MODE_NONE, 0, 0, 0, 0},
        {BREDR_PT_FHS, "FHS", BREDR_PAYLOAD_FAMILY_FHS, BREDR_FEC_MODE_2_3, 240, 0, 0, 0},
        {BREDR_PT_DM1, "DM1", BREDR_PAYLOAD_FAMILY_ACL, BREDR_FEC_MODE_2_3, 240, 1, 17, 0},
        {BREDR_PT_DH1, "DH1", BREDR_PAYLOAD_FAMILY_ACL, BREDR_FEC_MODE_NONE, 240, 1, 27, 0},
        {BREDR_PT_HV1, "HV1", BREDR_PAYLOAD_FAMILY_SCO, BREDR_FEC_MODE_1_3, 240, 0, 0, 10},
        {BREDR_PT_HV2, "HV2", BREDR_PAYLOAD_FAMILY_SCO, BREDR_FEC_MODE_2_3, 240, 0, 0, 20},
        {BREDR_PT_HV3, "HV3", BREDR_PAYLOAD_FAMILY_SCO, BREDR_FEC_MODE_NONE, 256, 0, 0, 30},
        {BREDR_PT_DV, "DV", BREDR_PAYLOAD_FAMILY_HYBRID, BREDR_FEC_MODE_NONE, 230, 1, 9, 0},
        {BREDR_PT_AUX1, "AUX1", BREDR_PAYLOAD_FAMILY_ACL, BREDR_FEC_MODE_NONE, 240, 1, 29, 0},
        {BREDR_PT_DM3, "DM3", BREDR_PAYLOAD_FAMILY_ACL, BREDR_FEC_MODE_2_3, 1500, 2, 121, 0},
        {BREDR_PT_DH3, "DH3", BREDR_PAYLOAD_FAMILY_ACL, BREDR_FEC_MODE_NONE, 1496, 2, 183, 0},
        {BREDR_PT_EV4, "EV4", BREDR_PAYLOAD_FAMILY_ESCO, BREDR_FEC_MODE_2_3, 1470, 0, 0, 122},
        {BREDR_PT_EV5, "EV5", BREDR_PAYLOAD_FAMILY_ESCO, BREDR_FEC_MODE_NONE, 1456, 0, 0, 182},
        {BREDR_PT_DM5, "DM5", BREDR_PAYLOAD_FAMILY_ACL, BREDR_FEC_MODE_2_3, 2745, 2, 224, 0},
        {BREDR_PT_DH5, "DH5", BREDR_PAYLOAD_FAMILY_ACL, BREDR_FEC_MODE_NONE, 2744, 2, 339, 0},
    };
    for (size_t i = 0; i < sizeof(spec) / sizeof(spec[0]); i++)
    {
        const bredr_type_info_t *info = bredr_type_info(spec[i].type);
        CHECK(strcmp(info->name, spec[i].name) == 0, "type %u name", spec[i].type);
        CHECK(info->family == spec[i].family, "type %u family", spec[i].type);
        CHECK(info->fec == spec[i].fec, "type %u fec", spec[i].type);
        CHECK(info->max_air_bits == spec[i].air, "type %u air bits", spec[i].type);
        CHECK(info->acl_header_bytes == spec[i].hdr, "type %u hdr", spec[i].type);
        CHECK(info->acl_max_user_bytes == spec[i].max_user, "type %u max", spec[i].type);
        CHECK(info->sync_bytes == spec[i].sync, "type %u sync", spec[i].type);
        /* FEC-coded payloads span whole blocks. */
        if (info->fec == BREDR_FEC_MODE_2_3)
            CHECK(info->max_air_bits % 15u == 0u, "type %u 2/3 blocks", spec[i].type);
    }
    TEST_ASSERT(!bredr_type_info(BREDR_PT_AUX1)->has_crc);
    TEST_ASSERT(bredr_type_info(BREDR_PT_DH5)->has_crc);
    TEST_ASSERT(bredr_type_info(BREDR_PT_HV3)->esco_max_bytes == 32u);
    TEST_ASSERT(bredr_type_info(0x1Fu) == bredr_type_info(0x0Fu)); /* low nibble */
}

static void test_header(void)
{
    bredr_frame_t f;
    memset(&f, 0, sizeof(f));
    f.has_header = 1u;
    f.header_raw = test_encode_header(5u, BREDR_PT_DM3, 1u, 1u, 0u, UAP, CLK6);

    bredr_decoded_header_t h;
    TEST_ASSERT(bredr_header_decode(&f, CLK6, BREDR_HEADER_FEC_STRICT, &h) == 0);
    TEST_ASSERT(h.lt_addr == 5u && h.type == BREDR_PT_DM3);
    TEST_ASSERT(h.flow == 1u && h.arqn == 1u && h.seqn == 0u);
    TEST_ASSERT(bredr_header_uap(&h) == UAP);
    TEST_ASSERT(bredr_header_hec_ok(&f, UAP, CLK6, BREDR_HEADER_FEC_STRICT));
    TEST_ASSERT(!bredr_header_hec_ok(&f, UAP ^ 1u, CLK6, BREDR_HEADER_FEC_STRICT));

    /* One flipped bit in each of three groups: 3 corrections. */
    f.header_raw ^= (1ull << 0) | (1ull << 10) | (1ull << 50);
    TEST_ASSERT(bredr_header_decode(&f, CLK6, BREDR_HEADER_FEC_TOLERANT, &h) == 3);
    TEST_ASSERT(bredr_header_hec_ok(&f, UAP, CLK6, BREDR_HEADER_FEC_TOLERANT));
    TEST_ASSERT(!bredr_header_hec_ok(&f, UAP, CLK6, BREDR_HEADER_FEC_STRICT));
    /* A fourth exceeds the tolerant limit, and the output is zeroed. */
    f.header_raw ^= 1ull << 30;
    TEST_ASSERT(bredr_header_decode(&f, CLK6, BREDR_HEADER_FEC_TOLERANT, &h) == -1);
    TEST_ASSERT(h.lt_addr == 0u && h.type == 0u && h.hec == 0u);

    f.has_header = 0u;
    TEST_ASSERT(bredr_header_decode(&f, CLK6, BREDR_HEADER_FEC_TOLERANT, &h) == -1);
    TEST_ASSERT(bredr_header_decode(NULL, CLK6, BREDR_HEADER_FEC_TOLERANT, &h) == -1);
}

static void test_whitening_and_fec_counts(void)
{
    uint8_t src[8] = {0x12, 0x34, 0x56, 0x78, 0x9A, 0xBC, 0xDE, 0xF0};
    uint8_t white[8], back[8];
    TEST_ASSERT(bredr_whiten(src, 64u, 9u, 18u, white, sizeof(white)) == 8u);
    TEST_ASSERT(memcmp(src, white, 8) != 0);
    bredr_whiten(white, 64u, 9u, 18u, back, sizeof(back));
    TEST_ASSERT(memcmp(src, back, 8) == 0);
    /* Capacity clamps the output. */
    TEST_ASSERT(bredr_whiten(src, 64u, 9u, 18u, white, 3u) == 3u);

    uint8_t rep[2] = {0x07u, 0x00u}; /* groups 111, 000, 000 (+ 000 000) */
    TEST_ASSERT(bredr_fec_count_valid_blocks(BREDR_FEC_MODE_1_3, rep, 15u) == 5);
    rep[0] = 0x0Bu; /* 011 + 1.. : first group invalid */
    TEST_ASSERT(bredr_fec_count_valid_blocks(BREDR_FEC_MODE_1_3, rep, 15u) < 5);
    uint8_t zeros[4] = {0};
    TEST_ASSERT(bredr_fec_count_valid_blocks(BREDR_FEC_MODE_2_3, zeros, 30u) == 2);
    TEST_ASSERT(bredr_fec_count_valid_blocks(BREDR_FEC_MODE_2_3, zeros, 20u) == -1);
    TEST_ASSERT(bredr_fec_count_valid_blocks(BREDR_FEC_MODE_NONE, zeros, 30u) == -1);
}

static void test_format(void)
{
    char buf[16];
    bredr_format_bdaddr(buf, sizeof(buf), 0x1FC475u, 0x15u, true);
    TEST_ASSERT(strcmp(buf, "0x151FC475") == 0);
    bredr_format_bdaddr(buf, sizeof(buf), 0x11FC475u, 0x15u, false);
    TEST_ASSERT(strcmp(buf, "0x??1FC475") == 0);
    /* UAP 0x00 is a real UAP: validity is the flag, never the value. */
    bredr_format_bdaddr(buf, sizeof(buf), 0x1FC475u, 0x00u, true);
    TEST_ASSERT(strcmp(buf, "0x001FC475") == 0);
    bredr_format_bdaddr(buf, sizeof(buf), BREDR_LAP_LIAC, 0x99u, false);
    TEST_ASSERT(strcmp(buf, "0x009E8B00") == 0);

    TEST_ASSERT(bredr_lap_is_inquiry(BREDR_LAP_GIAC));
    TEST_ASSERT(bredr_lap_is_inquiry(0x1000000u | BREDR_LAP_LIAC));
    TEST_ASSERT(!bredr_lap_is_inquiry(0x1FC475u));
}

static void test_decode_frame(void)
{
    const uint8_t user[5] = {0xDE, 0xAD, 0xBE, 0xEF, 0x01};
    bredr_frame_t f;
    bredr_packet_t pkt;

    build_acl_frame(&f, BREDR_PT_DH1, user, sizeof(user));
    TEST_ASSERT(bredr_decode_frame(&f, UAP, CLK6, &pkt) == 0);
    TEST_ASSERT(pkt.header.hec_ok == 1u);
    TEST_ASSERT(pkt.header.type == BREDR_PT_DH1 && pkt.header.lt_addr == 3u);
    TEST_ASSERT(pkt.family == BREDR_PAYLOAD_FAMILY_ACL);
    TEST_ASSERT(pkt.status == BREDR_DECODE_FULL_PAYLOAD);
    TEST_ASSERT(pkt.limit == BREDR_DECODE_LIMIT_NONE);
    TEST_ASSERT(pkt.payload.acl.llid == 2u && pkt.payload.acl.flow == 1u);
    TEST_ASSERT(pkt.payload.acl.length == sizeof(user));
    TEST_ASSERT(memcmp(pkt.payload.acl.user_payload, user, sizeof(user)) == 0);
    TEST_ASSERT(pkt.payload.acl.has_crc && pkt.payload.acl.crc_ok);

    /* Wrong UAP: the HEC fails. */
    TEST_ASSERT(bredr_decode_frame(&f, UAP ^ 0x10u, CLK6, &pkt) == -1);
    TEST_ASSERT(pkt.limit == BREDR_DECODE_LIMIT_HEC_FAILED);

    /* AUX1 carries no CRC. */
    build_acl_frame(&f, BREDR_PT_AUX1, user, sizeof(user));
    TEST_ASSERT(bredr_decode_frame(&f, UAP, CLK6, &pkt) == 0);
    TEST_ASSERT(pkt.status == BREDR_DECODE_FULL_PAYLOAD);
    TEST_ASSERT(!pkt.payload.acl.has_crc);

    /* DM1: 2/3-FEC coded; decodes and CRC-checks like DH1, and survives a
     * single bit error per FEC block. */
    build_acl_frame(&f, BREDR_PT_DM1, user, sizeof(user));
    TEST_ASSERT(f.air_payload_bits % 15u == 0u);
    f.air_payload[0] ^= 0x04u;
    TEST_ASSERT(bredr_decode_frame(&f, UAP, CLK6, &pkt) == 0);
    TEST_ASSERT(pkt.status == BREDR_DECODE_FULL_PAYLOAD);
    TEST_ASSERT(pkt.payload.acl.length == sizeof(user));
    TEST_ASSERT(memcmp(pkt.payload.acl.user_payload, user, sizeof(user)) == 0);
    TEST_ASSERT(pkt.payload.acl.has_crc && pkt.payload.acl.crc_ok);

    /* As captured: the air bits run on past the packet to the type's
     * maximum, and that tail is noise that fails FEC. The packet still
     * decodes from the codewords it actually occupies. */
    build_acl_frame(&f, BREDR_PT_DM1, user, sizeof(user));
    for (unsigned int bit = f.air_payload_bits; bit < 240u; bit++)
        bt_bit_or(f.air_payload, bit, (uint8_t)((bit * 7u) % 3u == 0u));
    f.air_payload_bits = 240u;
    TEST_ASSERT(bredr_decode_frame(&f, UAP, CLK6, &pkt) == 0);
    TEST_ASSERT(pkt.status == BREDR_DECODE_FULL_PAYLOAD);
    TEST_ASSERT(pkt.payload.acl.has_crc && pkt.payload.acl.crc_ok);
    {
        uint8_t dec[32];
        unsigned int nb = 0u;
        TEST_ASSERT(bredr_fec_decode_2_3(f.air_payload, 240u, dec, &nb) == -1);
    }

    /* DM3 (two-byte payload header) round-trips too. */
    test_build_acl_frame(&f, BREDR_PT_DM3, 3u, UAP, CLK6, user, sizeof(user), 0u);
    TEST_ASSERT(bredr_decode_frame(&f, UAP, CLK6, &pkt) == 0);
    TEST_ASSERT(pkt.payload.acl.length == sizeof(user));
    TEST_ASSERT(pkt.payload.acl.has_crc && pkt.payload.acl.crc_ok);

    /* Truncated: drop the CRC and half the data. */
    build_acl_frame(&f, BREDR_PT_DH1, user, sizeof(user));
    f.air_payload_bits = 3u * 8u;
    TEST_ASSERT(bredr_decode_frame(&f, UAP, CLK6, &pkt) == 0);
    TEST_ASSERT(pkt.status == BREDR_DECODE_PARTIAL_PAYLOAD);
    TEST_ASSERT(pkt.limit == BREDR_DECODE_LIMIT_TRUNCATED_PAYLOAD);

    /* Shortened access code. */
    f.has_header = 0u;
    TEST_ASSERT(bredr_decode_frame(&f, UAP, CLK6, &pkt) == -1);
    TEST_ASSERT(pkt.limit == BREDR_DECODE_LIMIT_NO_HEADER);
    TEST_ASSERT(bredr_decode_frame(NULL, UAP, CLK6, &pkt) == -1);
}

/* EDR: names and rates per TYPE (Core Vol 2 Part B 6.5), the reconciliation
 * of the signal's verdict with the decoded TYPE, and the decode path. */
static void test_edr_types(void)
{
    static const struct { uint8_t type; const char *name; receiver_phy_t phy; } edr[] = {
        {0x4, "2-DH1", RECEIVER_PHY_EDR_2M}, {0x6, "2-EV3", RECEIVER_PHY_EDR_2M},
        {0x7, "3-EV3", RECEIVER_PHY_EDR_3M}, {0x8, "3-DH1", RECEIVER_PHY_EDR_3M},
        {0xA, "2-DH3", RECEIVER_PHY_EDR_2M}, {0xB, "3-DH3", RECEIVER_PHY_EDR_3M},
        {0xC, "2-EV5", RECEIVER_PHY_EDR_2M}, {0xD, "3-EV5", RECEIVER_PHY_EDR_3M},
        {0xE, "2-DH5", RECEIVER_PHY_EDR_2M}, {0xF, "3-DH5", RECEIVER_PHY_EDR_3M},
    };
    for (unsigned int i = 0; i < sizeof(edr) / sizeof(edr[0]); i++)
    {
        CHECK(bredr_edr_type_phy(edr[i].type) == edr[i].phy, "type %u rate", edr[i].type);
        /* Either EDR verdict names the packet by TYPE. */
        CHECK(strcmp(bredr_packet_type_name_phy(edr[i].type, RECEIVER_PHY_EDR_2M),
                     edr[i].name) == 0, "type %u name", edr[i].type);
        CHECK(bredr_phy_for_type(RECEIVER_PHY_EDR_3M, edr[i].type) == edr[i].phy,
              "type %u reconcile", edr[i].type);
    }
    /* Always GFSK: an EDR verdict is overridden, the BR name kept. */
    static const uint8_t gfsk[] = {0x0, 0x1, 0x2, 0x3, 0x5, 0x9};
    for (unsigned int i = 0; i < sizeof(gfsk); i++)
    {
        CHECK(bredr_edr_type_phy(gfsk[i]) == RECEIVER_PHY_BR, "type %u", gfsk[i]);
        CHECK(bredr_phy_for_type(RECEIVER_PHY_EDR_2M, gfsk[i]) == RECEIVER_PHY_BR,
              "type %u override", gfsk[i]);
        CHECK(strcmp(bredr_packet_type_name_phy(gfsk[i], RECEIVER_PHY_EDR_3M),
                     bredr_packet_type_name(gfsk[i])) == 0, "type %u name", gfsk[i]);
    }
    /* EDR of unknown rate takes it from TYPE. */
    TEST_ASSERT(bredr_phy_for_type(RECEIVER_PHY_EDR, 0xB) == RECEIVER_PHY_EDR_3M);
    TEST_ASSERT(bredr_phy_for_type(RECEIVER_PHY_EDR, 0xE) == RECEIVER_PHY_EDR_2M);
    TEST_ASSERT(bredr_phy_for_type(RECEIVER_PHY_EDR, 0x1) == RECEIVER_PHY_BR);
    TEST_ASSERT(strcmp(bredr_packet_type_name_phy(0xB, RECEIVER_PHY_EDR), "3-DH3") == 0);
    /* BR / UNKNOWN verdicts are kept and use the basic-rate names. */
    TEST_ASSERT(bredr_phy_for_type(RECEIVER_PHY_BR, 0xF) == RECEIVER_PHY_BR);
    TEST_ASSERT(bredr_phy_for_type(RECEIVER_PHY_UNKNOWN, 0xF) == RECEIVER_PHY_UNKNOWN);
    TEST_ASSERT(strcmp(bredr_packet_type_name_phy(0xF, RECEIVER_PHY_BR), "DH5") == 0);
    TEST_ASSERT(strcmp(bredr_packet_type_name_phy(0xF, RECEIVER_PHY_UNKNOWN), "DH5") == 0);

    /* Decode: an EDR-tagged DH5 code is 3-DH5, its (DPSK) payload is not
     * parsed; the same frame tagged BR still decodes its CRC. */
    uint8_t user[40];
    for (unsigned int i = 0; i < sizeof(user); i++)
        user[i] = (uint8_t)(i * 7u);
    bredr_frame_t f;
    bredr_packet_t pkt;
    build_acl_frame(&f, BREDR_PT_DH5, user, sizeof(user));
    TEST_ASSERT(bredr_decode_frame(&f, UAP, CLK6, &pkt) == 0);
    TEST_ASSERT(pkt.phy == RECEIVER_PHY_BR);
    TEST_ASSERT(pkt.payload.acl.crc_ok);

    f.phy = RECEIVER_PHY_EDR_2M; /* signal said DQPSK; TYPE says 3 Mb/s */
    TEST_ASSERT(bredr_decode_frame(&f, UAP, CLK6, &pkt) == 0);
    TEST_ASSERT(pkt.phy == RECEIVER_PHY_EDR_3M);
    TEST_ASSERT(pkt.family == BREDR_PAYLOAD_FAMILY_ACL);
    TEST_ASSERT(pkt.status == BREDR_DECODE_FAMILY_ONLY);
    TEST_ASSERT(pkt.limit == BREDR_DECODE_LIMIT_EDR_PAYLOAD);
    TEST_ASSERT(!pkt.payload.acl.has_crc);

    /* DM1 is GFSK even on an EDR link: decoded normally. */
    build_acl_frame(&f, BREDR_PT_DM1, user, 10u);
    f.phy = RECEIVER_PHY_EDR_3M;
    TEST_ASSERT(bredr_decode_frame(&f, UAP, CLK6, &pkt) == 0);
    TEST_ASSERT(pkt.phy == RECEIVER_PHY_BR);
    TEST_ASSERT(pkt.payload.acl.crc_ok);
}

static void test_bt_bits(void)
{
    TEST_ASSERT(bt_reverse8(0x01u) == 0x80u);
    TEST_ASSERT(bt_reverse8(0xB4u) == 0x2Du);

    uint8_t buf[4] = {0};
    bt_bit_or(buf, 0u, 1u);
    bt_bit_or(buf, 9u, 1u);
    bt_bit_or(buf, 10u, 0u);
    TEST_ASSERT(buf[0] == 0x01u && buf[1] == 0x02u);
    TEST_ASSERT(bt_bit_get(buf, 9u) == 1u && bt_bit_get(buf, 10u) == 0u);
    TEST_ASSERT(bt_bits_read(buf, 8u, 4u) == 0x2u);

    uint8_t out[2] = {0xFF, 0xFF};
    bt_bits_copy(buf, 9u, 3u, out);
    TEST_ASSERT(out[0] == 0x01u);

    const uint8_t le[4] = {0x78, 0x56, 0x34, 0x12};
    TEST_ASSERT(bt_le16(le) == 0x5678u);
    TEST_ASSERT(bt_le24(le) == 0x345678u);
    TEST_ASSERT(bt_le32(le) == 0x12345678u);
    TEST_ASSERT(bt_popcount64(0xF0F0ull) == 8u);

    TEST_ASSERT(bt_sample_to_ticks(1000u, 2000000u, 1600u) == 1u);
    TEST_ASSERT(bt_sample_to_ticks(2000000u, 2000000u, 1600u) == 1600u);
    TEST_ASSERT(bt_sample_to_ticks(5u, 0u, 1600u) == 0u);
}

/* bredr_type_fits_signal against a table written out independently. */
static bool in_set(const uint8_t *set, size_t n, uint8_t t)
{
    for (size_t i = 0; i < n; i++)
        if (set[i] == t)
            return true;
    return false;
}

static void test_type_fits_signal(void)
{
    /* Core Vol 2 Part B 6.5: always GFSK; EDR 2M / 3M codes on ptt=1. */
    static const uint8_t gfsk_only[] = {0x0, 0x1, 0x2, 0x3, 0x5, 0x9};
    static const uint8_t rate2[] = {0x4, 0x6, 0xA, 0xC, 0xE};
    static const uint8_t rate3[] = {0x7, 0x8, 0xB, 0xD, 0xF};
    static const receiver_phy_t phys[] = {RECEIVER_PHY_UNKNOWN, RECEIVER_PHY_BR,
                                          RECEIVER_PHY_EDR, RECEIVER_PHY_EDR_2M,
                                          RECEIVER_PHY_EDR_3M};
#define IN(set, t) in_set(set, sizeof(set), t)
    for (uint8_t t = 0; t < 16u; t++)
    {
        for (unsigned int pi = 0; pi < sizeof(phys) / sizeof(phys[0]); pi++)
        {
            for (uint8_t pres = EDR_PAYLOAD_UNKNOWN; pres <= EDR_PAYLOAD_PRESENT; pres++)
            {
                const receiver_phy_t phy = phys[pi];
                bool want = true;
                const bool control = t <= 0x1u;
                if (pres == EDR_PAYLOAD_ABSENT && !control)
                    want = false;
                if (pres == EDR_PAYLOAD_PRESENT && control)
                    want = false;
                if (phy == RECEIVER_PHY_EDR && IN(gfsk_only, t))
                    want = false;
                if (phy == RECEIVER_PHY_EDR_2M && !IN(rate2, t))
                    want = false;
                if (phy == RECEIVER_PHY_EDR_3M && !IN(rate3, t))
                    want = false;
                CHECK(bredr_type_fits_signal(t, phy, pres) == want,
                      "type 0x%X %s presence %u: want %d", t,
                      receiver_phy_name(phy), pres, want);
            }
        }
    }
#undef IN
    /* Only the low 4 bits are the TYPE. */
    CHECK(!bredr_type_fits_signal(0x13u, RECEIVER_PHY_EDR, EDR_PAYLOAD_UNKNOWN),
          "type masks to 4 bits");
}

int main(void)
{
    test_clk6_alias();
    test_type_table();
    test_header();
    test_whitening_and_fec_counts();
    test_format();
    test_decode_frame();
    test_edr_types();
    test_type_fits_signal();
    test_bt_bits();
    return test_finish("test_bredr_codec");
}
