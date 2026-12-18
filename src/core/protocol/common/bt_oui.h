/**
 * @file bt_oui.h
 * @brief IEEE OUI (MA-L/MA-M/MA-S) vendor lookup for full BD_ADDRs.
 *
 * Reads the registry the OS already ships instead of embedding one: the
 * systemd hwdb source (20-OUI.hwdb, "OUI:<hex prefix>*" + ID_OUI_FROM_DATABASE)
 * or an IEEE oui.txt ("XX-XX-XX   (hex)  Name", hwdata / ieee-data). Loaded
 * lazily on first lookup; longest prefix wins. Thread-safe.
 */
#ifndef BT_OUI_H
#define BT_OUI_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Load the registry from @p path, or when NULL from $SUPERTOOTH_OUI_DB and
 * then the standard system locations. Replaces any loaded registry.
 * Returns the entry count, or -1 when no file could be read.
 */
int bt_oui_load(const char *path);

/**
 * Vendor of the 48-bit address @p addr (NAP:UAP:LAP, most significant byte
 * first, i.e. as printed). Returns NULL when unregistered or when no
 * registry is available (see bt_oui_available()). The string stays valid
 * until the next bt_oui_load().
 */
const char *bt_oui_lookup(uint64_t addr);

/** Whether a registry was found (loads it on first call). */
int bt_oui_available(void);

#ifdef __cplusplus
}
#endif

#endif /* BT_OUI_H */
