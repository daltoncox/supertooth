/* BLE display tests: PDU/LLID names and the full-view packet printer.
 *
 * ble_print_packet() writes to stdout; the printer tests capture its output
 * through a temp file and check the decoded lines. */
#include <fcntl.h>
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <unistd.h>

#include "ble_codec.h"
#include "ble_display.h"
#include "test_assert.h"
#include "test_util.h"

/* Run ble_print_packet(@p pkt) with stdout captured into @p out. */
static void capture_print(const ble_packet_t *pkt, char *out, size_t cap)
{
    char path[256];
    test_tmp_path(path, sizeof(path), "ble_display");
    fflush(stdout);
    int saved = dup(STDOUT_FILENO);
    int fd = open(path, O_CREAT | O_TRUNC | O_WRONLY, 0600);
    dup2(fd, STDOUT_FILENO);
    close(fd);

    ble_print_packet(pkt);

    fflush(stdout);
    dup2(saved, STDOUT_FILENO);
    close(saved);

    out[0] = '\0';
    FILE *f = fopen(path, "rb");
    if (f)
    {
        size_t n = fread(out, 1u, cap - 1u, f);
        out[n] = '\0';
        fclose(f);
    }
    unlink(path);
}

static void test_pdu_names(void)
{
    TEST_ASSERT(strcmp(ble_pdu_type_name(BLE_PDU_ADV_IND), "ADV_IND") == 0);
    TEST_ASSERT(strcmp(ble_pdu_type_name(BLE_PDU_ADV_DIRECT_IND),
                       "ADV_DIRECT_IND") == 0);
    TEST_ASSERT(strcmp(ble_pdu_type_name(BLE_PDU_ADV_NONCONN_IND),
                       "ADV_NONCONN_IND") == 0);
    TEST_ASSERT(strcmp(ble_pdu_type_name(BLE_PDU_SCAN_REQ), "SCAN_REQ") == 0);
    TEST_ASSERT(strcmp(ble_pdu_type_name(BLE_PDU_SCAN_RSP), "SCAN_RSP") == 0);
    TEST_ASSERT(strcmp(ble_pdu_type_name(BLE_PDU_CONNECT_IND),
                       "CONNECT_IND") == 0);
    TEST_ASSERT(strcmp(ble_pdu_type_name(BLE_PDU_ADV_SCAN_IND),
                       "ADV_SCAN_IND") == 0);
    /* Reserved values still produce a non-NULL label. */
    TEST_ASSERT(ble_pdu_type_name(0x07u) != NULL);
    TEST_ASSERT(ble_pdu_type_name(0x0Fu) != NULL);
    /* Descriptions are non-NULL for every nibble. */
    for (unsigned int t = 0u; t < 16u; t++)
    {
        TEST_ASSERT(ble_pdu_type_desc((uint8_t)t) != NULL);
        TEST_ASSERT(ble_pdu_type_desc((uint8_t)t)[0] != '\0');
    }
    TEST_ASSERT(strstr(ble_pdu_type_desc(BLE_PDU_ADV_IND),
                       "Undirected") != NULL);
}

static void test_llid_names(void)
{
    TEST_ASSERT(ble_llid_name(0u) != NULL);
    TEST_ASSERT(ble_llid_name(1u) != NULL);
    TEST_ASSERT(ble_llid_name(2u) != NULL);
    TEST_ASSERT(ble_llid_name(3u) != NULL);
    /* Masked to 2 bits: 4 aliases 0. */
    TEST_ASSERT(ble_llid_name(4u) == ble_llid_name(0u));
    TEST_ASSERT(strcmp(ble_llid_name(2u), "START") == 0);
    TEST_ASSERT(strcmp(ble_llid_name(3u), "CTRL") == 0);
}

static void test_print_adv(void)
{
    static char out[8192];
    ble_packet_t pkt;
    memset(&pkt, 0, sizeof(pkt));
    pkt.is_adv_pdu = 1u;
    pkt.crc_ok = 1u;
    pkt.crc = 0x123456u;
    pkt.access_address = BLE_ADVERTISING_AA;
    pkt.pdu.adv.pdu_type = BLE_PDU_ADV_IND;
    ble_adv_data_t *a = &pkt.pdu.adv.payload.adv_ind;
    const uint8_t addr[BLE_ADDR_LEN] = {0x01, 0x02, 0x03, 0x04, 0x05, 0xC6};
    memcpy(a->adv_addr.addr, addr, sizeof(addr));
    a->adv_addr.kind = BLE_ADDR_PUBLIC;
    const uint8_t ad[] = {
        0x02, BLE_AD_FLAGS, 0x06,
        0x03, BLE_AD_UUID16_COMPLETE, 0x0F, 0x18,
        0x05, BLE_AD_UUID32_COMPLETE, 0x78, 0x56, 0x34, 0x12,
        0x11, BLE_AD_UUID128_COMPLETE,
        0x00, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77,
        0x88, 0x99, 0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF,
        0x02, BLE_AD_TX_POWER, 0xF6,
        0x03, BLE_AD_APPEARANCE, 0x40, 0x00,
        0x04, BLE_AD_CLASS_OF_DEVICE, 0x0C, 0x02, 0x5A,
        0x04, BLE_AD_MANUFACTURER, 0x4C, 0x00, 0x02,
    };
    memcpy(a->adv_data, ad, sizeof(ad));
    a->adv_data_len = sizeof(ad);
    pkt.pdu.adv.payload_len = (uint8_t)(BLE_ADDR_LEN + sizeof(ad));

    capture_print(&pkt, out, sizeof(out));
    TEST_ASSERT(strstr(out, "[BLE Advertising Packet]") != NULL);
    TEST_ASSERT(strstr(out, "PDU Type : 0 [ADV_IND]") != NULL);
    TEST_ASSERT(strstr(out, "AdvA     : C6:05:04:03:02:01 (Public)") != NULL);
    TEST_ASSERT(strstr(out, "Flags    : LE-GeneralDisc, BR/EDR-NotSupp (0x06)") != NULL);
    TEST_ASSERT(strstr(out, "Service  : Battery") != NULL);
    TEST_ASSERT(strstr(out, "Service  : 0x12345678") != NULL);
    TEST_ASSERT(strstr(out, "Service  : FFEEDDCC-BBAA-9988-7766-554433221100") != NULL);
    TEST_ASSERT(strstr(out, "Tx Power : -10 dBm") != NULL);
    TEST_ASSERT(strstr(out, "Appear   : ") != NULL);
    TEST_ASSERT(strstr(out, "CoD      : ") != NULL);
    TEST_ASSERT(strstr(out, "(0x5A020C)") != NULL);
    TEST_ASSERT(strstr(out, "Manuf    : Apple") != NULL);
    TEST_ASSERT(strstr(out, "CRC      : 0x123456 [PASS]") != NULL);

    /* Directed advertising prints both addresses and no AdvData. */
    memset(&pkt, 0, sizeof(pkt));
    pkt.is_adv_pdu = 1u;
    pkt.pdu.adv.pdu_type = BLE_PDU_ADV_DIRECT_IND;
    pkt.pdu.adv.payload.adv_direct_ind.target_addr.kind = BLE_ADDR_RANDOM;
    capture_print(&pkt, out, sizeof(out));
    TEST_ASSERT(strstr(out, "TargetA  : ") != NULL);
    TEST_ASSERT(strstr(out, "AdvData") == NULL);
    TEST_ASSERT(strstr(out, "[FAIL]") != NULL);
}

/* Random-address subtype from the top two bits of the MSB (Core Vol 6
 * Part B 1.3): 11 static, 01 resolvable, 00 non-resolvable, 10 reserved.
 * The full view must agree with ble_addr_subtype_name(). */
static void test_print_addr_subtypes(void)
{
    static const struct { uint8_t msb; const char *full; const char *core; } cases[] = {
        {0xC6u, "(Random Static)", "STATIC"},
        {0x46u, "(Random Private Resolvable)", "RESOLVABLE"},
        {0x16u, "(Random Private Non-Resolvable)", "NONRESOLVABLE"},
        {0x86u, "(Random (Reserved))", "RESERVED"},
    };
    static char out[4096];
    for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); i++)
    {
        ble_packet_t pkt;
        memset(&pkt, 0, sizeof(pkt));
        pkt.is_adv_pdu = 1u;
        pkt.pdu.adv.pdu_type = BLE_PDU_ADV_NONCONN_IND;
        ble_address_t *addr = &pkt.pdu.adv.payload.adv_nonconn_ind.adv_addr;
        addr->kind = BLE_ADDR_RANDOM;
        addr->addr[5] = cases[i].msb;
        capture_print(&pkt, out, sizeof(out));
        CHECK(strstr(out, cases[i].full) != NULL, "MSB 0x%02X full view", cases[i].msb);
        CHECK(strcmp(ble_addr_subtype_name(addr), cases[i].core) == 0,
              "MSB 0x%02X core label", cases[i].msb);
    }
}

static void test_print_data(void)
{
    static char out[4096];
    ble_packet_t pkt;
    memset(&pkt, 0, sizeof(pkt));
    pkt.crc_ok = 1u;
    pkt.crc_init = 0xABCDEFu;
    pkt.pdu.data.llid = 2u;
    pkt.pdu.data.sn = 1u;
    pkt.pdu.data.payload_len = 3u;
    pkt.pdu.data.payload[0] = 0xDE;
    pkt.pdu.data.payload[1] = 0xAD;
    pkt.pdu.data.payload[2] = 0x01;
    capture_print(&pkt, out, sizeof(out));
    TEST_ASSERT(strstr(out, "[BLE Data Packet]") != NULL);
    TEST_ASSERT(strstr(out, "CRCInit  : 0xABCDEF") != NULL);
    TEST_ASSERT(strstr(out, "LLID     : 2 [START]") != NULL);
    TEST_ASSERT(strstr(out, "SN       : 1") != NULL);
    TEST_ASSERT(strstr(out, "Payload  : DE AD 01") != NULL);

    pkt.pdu.data.payload_len = 0u;
    capture_print(&pkt, out, sizeof(out));
    TEST_ASSERT(strstr(out, "Payload  : (empty)") != NULL);

    capture_print(NULL, out, sizeof(out)); /* NULL prints nothing */
    TEST_ASSERT(out[0] == '\0');
}

int main(void)
{
    test_pdu_names();
    test_llid_names();
    test_print_adv();
    test_print_addr_subtypes();
    test_print_data();

    return test_finish("test_ble_display");
}
