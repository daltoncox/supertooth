/**
 * @file bt_assigned_numbers.h
 * @brief Bluetooth SIG assigned-number lookups (generated tables) plus UUID
 *        formatting.
 */

#ifndef BT_ASSIGNED_NUMBERS_H
#define BT_ASSIGNED_NUMBERS_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

const char *bt_assigned_company_name(uint16_t company_id);
const char *bt_assigned_ad_type_name(uint8_t ad_type);

/* 16-bit Service / Service Class UUID name (GATT + Classic merged). */
const char *bt_assigned_service_uuid_name(uint16_t uuid);

/* GAP Appearance: category/subcategory decode (value = category<<6|sub). */
const char *bt_assigned_appearance_category(uint16_t appearance);
const char *bt_assigned_appearance_subcategory(uint16_t appearance);
void bt_assigned_appearance_format(uint16_t appearance, char *out, size_t cap);

/* Class of Device (AD 0x0D, 24-bit). */
const char *bt_cod_major_service_name(unsigned int bit);
const char *bt_cod_major_device_name(unsigned int major);
/** Minor device class label for a 6-bit @p minor under @p major. Subsplit
 * classes (LAN, Peripheral, Imaging) list their parts joined with ", ",
 * omitting "Uncategorized" parts (e.g. "Keyboard, Gamepad"). */
void bt_cod_minor_format(unsigned int major, unsigned int minor, char *out, size_t cap);
void bt_cod_format(uint32_t cod, char *out, size_t cap);

/** "XXXXXXXX-XXXX-XXXX-XXXX-XXXXXXXXXXXX" plus NUL. */
#define BT_UUID128_STR_LEN 37u

/** Format a 128-bit UUID given in on-air (little-endian) byte order. */
void bt_format_uuid128(const uint8_t u[16], char out[BT_UUID128_STR_LEN]);

#ifdef __cplusplus
}
#endif

#endif /* BT_ASSIGNED_NUMBERS_H */
