/**
 * @file bt_lmp.h
 * @brief LMP version names and LMP feature-bit names (Core Spec Vol 2,
 *        Part C, 3.3), for showing a remote's identity.
 */
#ifndef BT_LMP_H
#define BT_LMP_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Class of Device split into its major device class, minor class and the
 *  comma-separated major service classes ("" when none). Any output may be
 *  NULL. The one-line form is bt_cod_format(). */
void bt_cod_format_parts(uint32_t cod, char *major, size_t major_cap, char *minor,
                         size_t minor_cap, char *services, size_t services_cap);

/** "5.3" for LMP version 0x0C; "?" when unknown. */
const char *bt_lmp_version_name(uint8_t version);

/** Name of feature @p bit (0..63) on page @p page (0..2), NULL when the
 *  bit is reserved / unnamed. */
const char *bt_lmp_feature_name(unsigned int page, unsigned int bit);

/**
 * Space-separated "<name>" list of the set, named bits of @p bytes (8) on
 * @p page (hcitool's format). Truncates to @p len. Returns the number of
 * named bits written.
 */
size_t bt_lmp_features_format(unsigned int page, const uint8_t bytes[8],
                              char *buf, size_t len);

#ifdef __cplusplus
}
#endif

#endif /* BT_LMP_H */
