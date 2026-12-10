/* LMP version / feature names (bt_lmp.c), checked against `hcitool info`
 * output for a real phone. */
#include <stdio.h>
#include <string.h>

#include "bt_lmp.h"
#include "test_assert.h"

/* hcitool info, page 0 of an iPhone 14 (LMP 5.3, Broadcom). */
static const unsigned char k_iphone_p0[8] = {0xbf, 0xfe, 0xcf, 0xfe,
                                             0xdb, 0xff, 0x7b, 0x87};
static const char *k_iphone_p0_text =
    "<3-slot packets> <5-slot packets> <encryption> <slot offset> "
    "<timing accuracy> <role switch> <sniff mode> <RSSI> "
    "<channel quality> <SCO link> <HV2 packets> <HV3 packets> "
    "<u-law log> <A-law log> <CVSD> <paging scheme> <power control> "
    "<transparent SCO> <broadcast encrypt> <EDR ACL 2 Mbps> "
    "<EDR ACL 3 Mbps> <enhanced iscan> <interlaced iscan> "
    "<interlaced pscan> <inquiry with RSSI> <extended SCO> "
    "<EV4 packets> <EV5 packets> <AFH cap. perip.> "
    "<AFH cls. perip.> <LE support> <3-slot EDR ACL> "
    "<5-slot EDR ACL> <sniff subrating> <pause encryption> "
    "<AFH cap. central> <AFH cls. central> <EDR eSCO 2 Mbps> "
    "<EDR eSCO 3 Mbps> <3-slot EDR eSCO> <extended inquiry> "
    "<LE and BR/EDR> <simple pairing> <encapsulated PDU> "
    "<err. data report> <non-flush flag> <LSTO> <inquiry TX power> "
    "<EPC> <extended features>";

static void test_cod_parts(void)
{
    char maj[96], min[96], svc[160];
    bt_cod_format_parts(0x002548u, maj, sizeof(maj), min, sizeof(min), svc, sizeof(svc));
    CHECK(strcmp(maj, "Peripheral (mouse, joystick, keyboard, ...)") == 0, "major \"%s\"", maj);
    CHECK(strcmp(min, "Keyboard, Gamepad") == 0, "minor \"%s\"", min);
    CHECK(strcmp(svc, "Limited Discoverable Mode") == 0, "services \"%s\"", svc);
    bt_cod_format_parts(0x00020Cu, maj, sizeof(maj), min, sizeof(min), svc, sizeof(svc));
    CHECK(strncmp(maj, "Phone (", 7) == 0 && strcmp(min, "Smartphone") == 0 && svc[0] == 0,
          "phone \"%s\" / \"%s\" / \"%s\"", maj, min, svc);
}

int main(void)
{
    test_cod_parts();
    char buf[2048];

    size_t n = bt_lmp_features_format(0, k_iphone_p0, buf, sizeof(buf));
    CHECK(strcmp(buf, k_iphone_p0_text) == 0, "page 0 text:\n%s", buf);
    CHECK_U64("page 0 named bits", n, 50u);

    /* Page 1 0x0f: SSP / LE / simultaneous / SC host. */
    const unsigned char p1[8] = {0x0f};
    n = bt_lmp_features_format(1, p1, buf, sizeof(buf));
    CHECK_U64("page 1 named bits", n, 4u);
    CHECK(strstr(buf, "<SC host>") != NULL, "page 1: %s", buf);

    /* Reserved bits are skipped; empty input gives an empty string. */
    const unsigned char zero[8] = {0};
    n = bt_lmp_features_format(0, zero, buf, sizeof(buf));
    CHECK_U64("no bits", n, 0u);
    CHECK_TRUE("empty string", buf[0] == '\0');
    CHECK_TRUE("reserved bit unnamed", bt_lmp_feature_name(0, 24) == NULL);
    CHECK_TRUE("bad page unnamed", bt_lmp_feature_name(5, 0) == NULL);

    /* Truncation keeps whole entries and terminates. */
    char small[20];
    n = bt_lmp_features_format(0, k_iphone_p0, small, sizeof(small));
    CHECK(strcmp(small, "<3-slot packets>") == 0, "truncated: '%s'", small);
    CHECK_U64("truncated count", n, 1u);

    CHECK(strcmp(bt_lmp_version_name(0x0c), "5.3") == 0, "0x0c");
    CHECK(strcmp(bt_lmp_version_name(0x00), "1.0b") == 0, "0x00");
    CHECK(strcmp(bt_lmp_version_name(0x7f), "?") == 0, "0x7f");

    return test_finish("test_bt_lmp");
}
