/* BLE advertising-info tests: AD parsing, cross-packet service merging,
 * and assigned-numbers spot checks (refreshed 2026-09-15 from SIG YAML). */
#include <stdio.h>
#include <stdint.h>
#include <string.h>

#include "ble_codec.h"
#include "bt_assigned_numbers.h"
#include "device_models.h"
#include "test_assert.h"

static void test_flags_tx_power(void)
{
    /* Flags=0x06 (GeneralDisc + BR/EDR-NotSupp), TxPower=-12 (0xF4). */
    const uint8_t adv[] = {0x02, 0x01, 0x06, 0x02, 0x0A, 0xF4};
    ble_adv_info_t info;
    ble_adv_parse_info(adv, sizeof(adv), &info);
    TEST_ASSERT(info.has_flags && info.flags == 0x06);
    TEST_ASSERT(info.has_tx_power && info.tx_power == -12);
    char flags[64];
    ble_adv_flags_format(info.flags, flags, sizeof(flags));
    TEST_ASSERT(strstr(flags, "GeneralDisc") != NULL);
    TEST_ASSERT(strstr(flags, "BR/EDR-NotSupp") != NULL);
}

static void test_service_lists_and_merge(void)
{
    /* Packet 1: incomplete 16-bit list {0x180D Heart Rate, 0x180F Battery},
     * solicitation {0x180A Device Information}. */
    const uint8_t p1[] = {
        0x05, 0x02, 0x0D, 0x18, 0x0F, 0x18,
        0x03, 0x14, 0x0A, 0x18,
    };
    /* Packet 2 (e.g. SCAN_RSP): complete list {0x180A}, service data 0x180D,
     * appearance Phone (0x0040), URI "hr". */
    const uint8_t p2[] = {
        0x03, 0x03, 0x0A, 0x18,
        0x04, 0x16, 0x0D, 0x18, 0x01,
        0x03, 0x19, 0x40, 0x00,
        0x03, 0x24, 'h', 'r',
    };
    ble_adv_info_t a, b;
    ble_adv_parse_info(p1, sizeof(p1), &a);
    ble_adv_parse_info(p2, sizeof(p2), &b);
    TEST_ASSERT(a.service_count == 3); /* 180D, 180F, 180A via solicitation */
    TEST_ASSERT(a.has_incomplete_list && a.has_solicitation);
    TEST_ASSERT(b.has_complete_list && b.has_service_data);
    TEST_ASSERT(b.has_appearance && b.appearance == 0x0040);
    TEST_ASSERT(strcmp(b.uri, "hr") == 0);

    ble_adv_info_merge(&a, &b);
    TEST_ASSERT(a.service_count == 3);
    TEST_ASSERT(a.has_complete_list && a.has_incomplete_list);
    TEST_ASSERT(a.has_appearance && a.has_service_data);

    char services[DEVICE_SERVICES_MAX + 64];
    ble_adv_info_format_services(&a, services, sizeof(services));
    TEST_ASSERT(strstr(services, "Heart Rate (0x180D)") != NULL);
    TEST_ASSERT(strstr(services, "Battery (0x180F)") != NULL);
    TEST_ASSERT(strstr(services, "Device Information (0x180A)") != NULL);

    /* Merging the same packet again must not duplicate. */
    ble_adv_info_merge(&a, &b);
    TEST_ASSERT(a.service_count == 3);
}

static void test_uuid128_base_alias(void)
{
    /* 128-bit Heart Rate in BT-base form, LE air order. */
    const uint8_t adv[] = {
        0x11, 0x07,
        0xFB, 0x34, 0x9B, 0x5F, 0x80, 0x00, 0x00, 0x80,
        0x00, 0x10, 0x00, 0x00, 0x0D, 0x18, 0x00, 0x00,
    };
    ble_adv_info_t info;
    ble_adv_parse_info(adv, sizeof(adv), &info);
    TEST_ASSERT(info.service_count == 1 && info.service_uuids[0] == 0x180D);
    TEST_ASSERT(info.uuid128_total == 0);
}

static void test_uuid128_custom(void)
{
    const uint8_t adv[] = {
        0x11, 0x07,
        0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08,
        0x09, 0x0A, 0x0B, 0x0C, 0x0D, 0x0E, 0x0F, 0x10,
    };
    ble_adv_info_t info;
    ble_adv_parse_info(adv, sizeof(adv), &info);
    TEST_ASSERT(info.service_count == 0);
    TEST_ASSERT(info.uuid128_total == 1 && info.uuid128_count == 1);
    char services[160];
    ble_adv_info_format_services(&info, services, sizeof(services));
    TEST_ASSERT(strstr(services, "128-bit") != NULL);
}

static void test_uuid32_lists(void)
{
    /* Complete 32-bit list {0x12345678}, solicitation {0x11223344},
     * service-data for 0x55667788. */
    const uint8_t adv[] = {
        0x05, 0x05, 0x78, 0x56, 0x34, 0x12,
        0x05, 0x1F, 0x44, 0x33, 0x22, 0x11,
        0x06, 0x20, 0x88, 0x77, 0x66, 0x55, 0x01,
    };
    ble_adv_info_t info;
    ble_adv_parse_info(adv, sizeof(adv), &info);
    TEST_ASSERT(info.service32_count == 3);
    TEST_ASSERT(info.service_uuids32[0] == 0x12345678u);
    TEST_ASSERT(info.has_complete_list && info.has_solicitation);
    TEST_ASSERT(info.has_service_data);

    /* Merge dedups 32-bit UUIDs. */
    ble_adv_info_t dst;
    memset(&dst, 0, sizeof(dst));
    ble_adv_info_merge(&dst, &info);
    ble_adv_info_merge(&dst, &info);
    TEST_ASSERT(dst.service32_count == 3);
}

static void test_intervals_and_role(void)
{
    /* Conn interval 24..40 (0x12), adv interval 160 (0x1A), role 2 (0x1C). */
    const uint8_t adv[] = {
        0x05, 0x12, 0x18, 0x00, 0x28, 0x00,
        0x03, 0x1A, 0xA0, 0x00,
        0x02, 0x1C, 0x02,
    };
    ble_adv_info_t info;
    ble_adv_parse_info(adv, sizeof(adv), &info);
    TEST_ASSERT(info.has_conn_interval);
    TEST_ASSERT(info.conn_interval_min == 24u && info.conn_interval_max == 40u);
    TEST_ASSERT(info.has_adv_interval && info.adv_interval == 160u);
    TEST_ASSERT(info.has_le_role && info.le_role == 2u);
}

static void test_malformed_ad(void)
{
    ble_adv_info_t info;

    /* Zero-length terminator stops parsing; trailing bytes ignored. */
    const uint8_t term[] = {0x02, 0x01, 0x06, 0x00, 0xFF, 0xFF};
    ble_adv_parse_info(term, sizeof(term), &info);
    TEST_ASSERT(info.has_flags && info.flags == 0x06);

    /* Truncated field (ad_len overruns the buffer) stops parsing safely. */
    const uint8_t trunc[] = {0x02, 0x01, 0x06, 0x10, 0x01};
    ble_adv_parse_info(trunc, sizeof(trunc), &info);
    TEST_ASSERT(info.has_flags && info.flags == 0x06);

    /* Unknown AD type is skipped; known fields around it still parse. */
    const uint8_t unk[] = {
        0x02, 0x01, 0x06,
        0x03, 0x77, 0xAA, 0xBB,
        0x02, 0x0A, 0xF4,
    };
    ble_adv_parse_info(unk, sizeof(unk), &info);
    TEST_ASSERT(info.has_flags && info.has_tx_power);

    /* Empty / NULL input zeroes the output without crashing. */
    ble_adv_parse_info(NULL, 0u, &info);
    TEST_ASSERT(info.service_count == 0 && !info.has_flags);
    ble_adv_parse_info(term, 0u, &info);
    TEST_ASSERT(info.service_count == 0 && !info.has_flags);
    ble_adv_parse_info(term, sizeof(term), NULL); /* must not crash */

    /* Merge/format guards. */
    ble_adv_info_merge(NULL, &info);
    ble_adv_info_merge(&info, NULL);
    char buf[16];
    ble_adv_info_format_services(NULL, buf, sizeof(buf));
    TEST_ASSERT(buf[0] == '\0');
    ble_adv_info_format_services(&info, NULL, 0u);
    ble_adv_flags_format(0x06, NULL, 0u);
}

static void test_service_cap_overflow(void)
{
    /* 17 distinct 16-bit UUIDs 0x1800..0x1810: only BLE_ADV_MAX_SERVICES
     * (16) are kept. Each AD field is {len=0x03, type=0x02, lo, hi}. */
    uint8_t adv[17 * 4];
    for (unsigned int i = 0u; i < 17u; i++)
    {
        adv[4u * i + 0u] = 0x03;
        adv[4u * i + 1u] = 0x02;
        adv[4u * i + 2u] = (uint8_t)i;
        adv[4u * i + 3u] = 0x18u;
    }
    ble_adv_info_t info;
    ble_adv_parse_info(adv, sizeof(adv), &info);
    TEST_ASSERT(info.service_count == BLE_ADV_MAX_SERVICES);
}

static void test_cod(void)
{
    /* CoD 0x200404: service Audio(21), major Audio/Video(4), minor Headset(6). */
    const uint8_t adv[] = {0x04, 0x0D, 0x04, 0x04, 0x20};
    ble_adv_info_t info;
    ble_adv_parse_info(adv, sizeof(adv), &info);
    TEST_ASSERT(info.has_cod && info.cod == 0x200404u);
    char cod[DEVICE_COD_MAX + 32];
    bt_cod_format(info.cod, cod, sizeof(cod));
    TEST_ASSERT(strstr(cod, "Audio/Video") != NULL);
    TEST_ASSERT(strstr(cod, "Headphones") != NULL || strstr(cod, "Headset") != NULL);
}

static void check_cod(uint32_t cod, const char *want)
{
    char out[DEVICE_COD_MAX + 32];
    bt_cod_format(cod, out, sizeof(out));
    CHECK(strcmp(out, want) == 0, "CoD 0x%06X: got \"%s\", want \"%s\"",
          (unsigned)cod, out, want);
}

/* Subsplit minor classes (LAN, Peripheral, Imaging) per the SIG layout. */
static void test_cod_subsplit(void)
{
    check_cod(0x002548u, "Peripheral (mouse, joystick, keyboard, ...) / Keyboard, Gamepad (services: Limited Discoverable Mode)");
    check_cod(0x000540u, "Peripheral (mouse, joystick, keyboard, ...) / Keyboard");
    check_cod(0x000580u, "Peripheral (mouse, joystick, keyboard, ...) / Pointing Device");
    check_cod(0x000508u, "Peripheral (mouse, joystick, keyboard, ...) / Gamepad");
    check_cod(0x000500u, "Peripheral (mouse, joystick, keyboard, ...) / Uncategorized");
    check_cod(0x00057Cu, "Peripheral (mouse, joystick, keyboard, ...) / Keyboard, Unknown");
    check_cod(0x000360u, "LAN/Network Access Point / 33% to 50% utilized");
    check_cod(0x000300u, "LAN/Network Access Point / Fully available");
    check_cod(0x000690u, "Imaging (printer, scanner, camera, display, ...) / Display, Printer");
    check_cod(0x000680u, "Imaging (printer, scanner, camera, display, ...) / Printer");
    check_cod(0x000600u, "Imaging (printer, scanner, camera, display, ...) / Uncategorized");
    /* Non-subsplit majors are unchanged. */
    check_cod(0x00010Cu, "Computer (desktop, notebook, PDA, organizer, ...) / Laptop");
}

static void test_assigned_numbers(void)
{
    TEST_ASSERT(strcmp(bt_assigned_company_name(0x004C), "Apple, Inc.") == 0);
    TEST_ASSERT(strcmp(bt_assigned_company_name(0x1121), "Unknown") != 0);
    TEST_ASSERT(strstr(bt_assigned_ad_type_name(0x03), "16-bit") != NULL);
    TEST_ASSERT(strcmp(bt_assigned_service_uuid_name(0x180D), "Heart Rate") == 0);
    TEST_ASSERT(strcmp(bt_assigned_service_uuid_name(0x1108), "Headset") == 0);
    TEST_ASSERT(strcmp(bt_assigned_appearance_category(0x0040), "Phone") == 0);
    char app[48];
    bt_assigned_appearance_format(0x00C2, app, sizeof(app));
    TEST_ASSERT(strstr(app, "Watch") != NULL);
    TEST_ASSERT(strstr(bt_cod_major_device_name(4), "Audio/Video") != NULL);
}

int main(void)
{
    test_flags_tx_power();
    test_cod_subsplit();
    test_service_lists_and_merge();
    test_uuid128_base_alias();
    test_uuid128_custom();
    test_uuid32_lists();
    test_intervals_and_role();
    test_malformed_ad();
    test_service_cap_overflow();
    test_cod();
    test_assigned_numbers();
    return test_finish("test_ble_adv_info");
}
