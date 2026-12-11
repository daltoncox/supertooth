/* FHS address extraction (bredr_fhs.c) and the registry learning the
 * central's NAP / Class of Device from it. Synthetic frames: FHS data +
 * UAP-seeded CRC, whitened, 2/3-FEC coded, behind a type-FHS header. */
#include <stdio.h>
#include <string.h>

#include "bredr_fhs.h"
#include "bredr_registry.h"
#include "bredr_test_frames.h"
#include "test_assert.h"

#define LAP 0x1FC475u
#define UAP 0x15u
#define NAP 0xA4C1u
#define COD 0x7A020Cu /* phone, smartphone, with service bits */

static void build_fhs_frame(bredr_frame_t *f, const bredr_fhs_t *fields,
                            uint8_t crc_uap, uint8_t clk6)
{
    memset(f, 0, sizeof(*f));
    f->phy = RECEIVER_PHY_BR;
    f->has_header = 1u;
    f->header_raw = test_encode_header(0u, BREDR_PT_FHS, 0u, 0u, 0u, crc_uap, clk6);

    uint8_t payload[BREDR_FHS_DATA_BYTES + BREDR_CRC_BYTES];
    bredr_fhs_pack(fields, payload);
    uint16_t crc = bredr_payload_crc(payload, BREDR_FHS_DATA_BYTES * 8u, crc_uap);
    payload[BREDR_FHS_DATA_BYTES] = (uint8_t)crc;
    payload[BREDR_FHS_DATA_BYTES + 1u] = (uint8_t)(crc >> 8);

    uint8_t white[sizeof(payload)];
    bredr_whiten(payload, sizeof(payload) * 8u, clk6, BREDR_PAYLOAD_WHITENING_OFFSET,
                 white, sizeof(white));
    f->air_payload_bits = (uint16_t)test_fec_2_3_encode(white, sizeof(payload) * 8u,
                                                        f->air_payload,
                                                        sizeof(f->air_payload));
}

static bredr_fhs_t sample(void)
{
    bredr_fhs_t f = {.lap = LAP, .uap = UAP, .nap = NAP, .cod = COD,
                     .lt_addr = 3u, .clk27_2 = 0x1234567u};
    return f;
}

static void test_parse(void)
{
    bredr_fhs_t in = sample(), out;
    uint8_t data[BREDR_FHS_DATA_BYTES];
    bredr_fhs_pack(&in, data);
    CHECK_TRUE("round trip parses", bredr_fhs_parse(data, &out) == 0);
    CHECK_TRUE("round trip fields", out.lap == LAP && out.uap == UAP && out.nap == NAP &&
                                        out.cod == COD && out.lt_addr == 3u &&
                                        out.clk27_2 == 0x1234567u);
    data[0] ^= 0x01u; /* parity no longer matches the LAP */
    CHECK_TRUE("bad parity rejected", bredr_fhs_parse(data, &out) != 0);
}

static void test_extract(void)
{
    bredr_fhs_t in = sample(), out;
    bredr_frame_t f;
    build_fhs_frame(&f, &in, UAP, 21u);

    memset(&out, 0, sizeof(out));
    CHECK_TRUE("known clock", bredr_fhs_extract(&f, UAP, 21, &out) == 0 &&
                                  out.nap == NAP && out.lap == LAP && out.uap == UAP);
    memset(&out, 0, sizeof(out));
    CHECK_TRUE("unknown clock", bredr_fhs_extract(&f, UAP, -1, &out) == 0 &&
                                    out.nap == NAP);
    CHECK_TRUE("wrong UAP", bredr_fhs_extract(&f, 0x47u, -1, &out) != 0);
    CHECK_TRUE("wrong clock", bredr_fhs_extract(&f, UAP, 22, &out) != 0);

    /* Inquiry response: on the GIAC (DCI 0x00 CRC seed), carrying the
     * responder's own address. */
    build_fhs_frame(&f, &in, BREDR_DCI, 40u);
    CHECK_TRUE("inquiry response", bredr_fhs_extract(&f, BREDR_DCI, -1, &out) == 0 &&
                                       out.lap == LAP && out.nap == NAP);

    /* Not an FHS. */
    const uint8_t user[10] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10};
    test_build_acl_frame(&f, BREDR_PT_DM1, 1u, UAP, 21u, user, sizeof(user), 0u);
    CHECK_TRUE("DM1 ignored", bredr_fhs_extract(&f, UAP, -1, &out) != 0);
}

static void make_event(bredr_event_t *ev, uint32_t lap, uint32_t clkn)
{
    memset(ev, 0, sizeof(*ev));
    ev->meta.radio_sample_rate_hz = 3200u;
    ev->meta.radio_start_sample_index = clkn;
    ev->frame.lap = lap;
}

static const bredr_device_snapshot_t *central_of(bredr_device_snapshot_t *d, size_t n,
                                                 uint32_t lap)
{
    for (size_t i = 0; i < n; i++)
        if (d[i].lt_addr == BREDR_DEVICE_LT_CENTRAL && d[i].lap == lap)
            return &d[i];
    return NULL;
}

static void test_registry_learns_nap(void)
{
    bredr_registry_t reg;
    bredr_registry_config_t rc;
    memset(&rc, 0, sizeof(rc));
    rc.promote_threshold = 1u;
    rc.hop_solver = BREDR_HOP_SOLVER_OFF;
    bredr_registry_init(&reg, &rc);

    bredr_event_t ev;
    make_event(&ev, LAP, 100u);
    bredr_registry_submit(&reg, &ev, NULL, NULL);
    reg.conns[0].link->uap = UAP;
    reg.conns[0].link->uap_valid = 1;
    reg.conns[0].link->central_pkts = 1u;
    bredr_registry_submit(&reg, &ev, NULL, NULL);

    bredr_device_snapshot_t d[4];
    size_t n = bredr_registry_get_devices(&reg, d, 4);
    const bredr_device_snapshot_t *c = central_of(d, n, LAP);
    CHECK_TRUE("NAP unknown at first", c && c->nap_source == BREDR_NAP_UNKNOWN &&
                                           c->nap == 0u && c->device_class[0] == 0);

    /* The central sends its FHS (e.g. a role switch) on its piconet. */
    bredr_fhs_t in = sample();
    make_event(&ev, LAP, 200u);
    build_fhs_frame(&ev.frame, &in, UAP, 9u);
    ev.frame.lap = LAP;
    bredr_registry_submit(&reg, &ev, NULL, NULL);

    n = bredr_registry_get_devices(&reg, d, 4);
    c = central_of(d, n, LAP);
    CHECK_TRUE("NAP from FHS", c && c->nap_source == BREDR_NAP_FHS && c->nap == NAP);
    CHECK(c && strstr(c->device_class, "Phone") != NULL, "CoD '%s'",
          c ? c->device_class : "(none)");

    /* An FHS for a different UAP does not apply. */
    reg.conns[0].link->uap = 0x47u;
    n = bredr_registry_get_devices(&reg, d, 4);
    c = central_of(d, n, LAP);
    CHECK_TRUE("other UAP: unknown", c && c->nap_source == BREDR_NAP_UNKNOWN);

    bredr_registry_free(&reg);
}

/* A role switch on our adapter's piconet: the remote's FHS is sent with
 * our access code and our UAP as CRC seed, but carries its own address.
 * Read even before our LAP is promoted, and filed under the remote. */
static void test_local_piconet_fhs(void)
{
    bredr_registry_t reg;
    bredr_registry_config_t rc;
    memset(&rc, 0, sizeof(rc));
    rc.promote_threshold = 100u; /* a short burst never promotes */
    rc.hop_solver = BREDR_HOP_SOLVER_OFF;
    bredr_registry_init(&reg, &rc);
    bredr_local_adapter_t a;
    memset(&a, 0, sizeof(a));
    a.lap = 0xACE9C4u;
    a.uap = 0xA9u;
    bredr_registry_set_local_adapters(&reg, &a, 1);

    CHECK_TRUE("remote NAP unknown", !bredr_registry_nap_known(&reg, LAP, UAP));
    CHECK_TRUE("local NAP known", bredr_registry_nap_known(&reg, 0xACE9C4u, 0xA9u));

    bredr_fhs_t in = sample();
    bredr_event_t ev;
    make_event(&ev, a.lap, 300u);
    build_fhs_frame(&ev.frame, &in, a.uap, 33u);
    ev.frame.lap = a.lap;
    bredr_registry_submit(&reg, &ev, NULL, NULL);
    CHECK_TRUE("learned from our piconet", bredr_registry_nap_known(&reg, LAP, UAP));
    CHECK_TRUE("other UAP still unknown", !bredr_registry_nap_known(&reg, LAP, 0x47u));
    CHECK_U64("our LAP not promoted", reg.conns_count, 0u);

    /* The same frame on a non-local, unpromoted LAP is not decoded (its
     * UAP is unknown). */
    bredr_registry_free(&reg);
    bredr_registry_init(&reg, &rc);
    bredr_registry_submit(&reg, &ev, NULL, NULL);
    CHECK_TRUE("non-local candidate ignored", !bredr_registry_nap_known(&reg, LAP, UAP));
    bredr_registry_free(&reg);
}

/* Our adapters' piconets are never hop-solved: the flag is set when the
 * LAP is promoted after the adapter is registered, and when the adapter is
 * registered after the LAP is already tracked; other LAPs are untouched. */
static void test_local_piconet_not_hop_solved(void)
{
    bredr_registry_t reg;
    bredr_registry_config_t rc;
    memset(&rc, 0, sizeof(rc));
    rc.promote_threshold = 1u;
    rc.hop_solver = BREDR_HOP_SOLVER_INLINE;
    bredr_registry_init(&reg, &rc);
    bredr_local_adapter_t a;
    memset(&a, 0, sizeof(a));
    a.lap = 0xACE9C4u;
    a.uap = 0xA9u;
    bredr_registry_set_local_adapters(&reg, &a, 1);

    bredr_event_t ev;
    make_event(&ev, a.lap, 100u);
    bredr_registry_submit(&reg, &ev, NULL, NULL);
    make_event(&ev, LAP, 110u);
    bredr_registry_submit(&reg, &ev, NULL, NULL);
    CHECK_U64("both promoted", reg.conns_count, 2u);
    for (size_t i = 0; i < reg.conns_count; i++)
    {
        int local = reg.conns[i].link->lap == a.lap;
        CHECK(reg.conns[i].link->hop_disabled == local, "LAP %06X: hop_disabled %d",
              (unsigned)reg.conns[i].link->lap, reg.conns[i].link->hop_disabled);
    }

    /* Registering an adapter later turns it off on its existing piconet;
     * dropping it turns it back on. */
    bredr_local_adapter_t b = a;
    b.lap = LAP;
    b.uap = UAP;
    bredr_registry_set_local_adapters(&reg, &b, 1);
    for (size_t i = 0; i < reg.conns_count; i++)
    {
        int local = reg.conns[i].link->lap == LAP;
        CHECK(reg.conns[i].link->hop_disabled == local, "re-registered %06X: %d",
              (unsigned)reg.conns[i].link->lap, reg.conns[i].link->hop_disabled);
    }
    bredr_registry_free(&reg);
}

int main(void)
{
    test_parse();
    test_extract();
    test_registry_learns_nap();
    test_local_piconet_fhs();
    test_local_piconet_not_hop_solved();
    return test_finish("test_fhs");
}
