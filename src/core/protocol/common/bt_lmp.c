/**
 * @file bt_lmp.c
 * @brief LMP version / feature names (see bt_lmp.h). Page 0 names follow
 *        BlueZ's hcitool output so the two can be compared directly.
 */

#include "bt_lmp.h"
#include "bt_assigned_numbers.h"

#include <stdio.h>
#include <string.h>

const char *bt_lmp_version_name(uint8_t version)
{
    static const char *const names[] = {
        "1.0b", "1.1", "1.2", "2.0", "2.1", "3.0", "4.0", "4.1",
        "4.2",  "5.0", "5.1", "5.2", "5.3", "5.4", "6.0", "6.1",
    };
    return version < sizeof(names) / sizeof(names[0]) ? names[version] : "?";
}

/* Page 0: LMP features (bit = byte * 8 + bit-in-byte). */
static const char *const page0[64] = {
    /* byte 0 */
    "3-slot packets", "5-slot packets", "encryption", "slot offset",
    "timing accuracy", "role switch", "hold mode", "sniff mode",
    /* byte 1 */
    "park state", "RSSI", "channel quality", "SCO link",
    "HV2 packets", "HV3 packets", "u-law log", "A-law log",
    /* byte 2 (bits 4-6: flow control lag, not a feature) */
    "CVSD", "paging scheme", "power control", "transparent SCO",
    NULL, NULL, NULL, "broadcast encrypt",
    /* byte 3 */
    NULL, "EDR ACL 2 Mbps", "EDR ACL 3 Mbps", "enhanced iscan",
    "interlaced iscan", "interlaced pscan", "inquiry with RSSI", "extended SCO",
    /* byte 4 */
    "EV4 packets", "EV5 packets", NULL, "AFH cap. perip.",
    "AFH cls. perip.", "BR/EDR not supp.", "LE support", "3-slot EDR ACL",
    /* byte 5 */
    "5-slot EDR ACL", "sniff subrating", "pause encryption", "AFH cap. central",
    "AFH cls. central", "EDR eSCO 2 Mbps", "EDR eSCO 3 Mbps", "3-slot EDR eSCO",
    /* byte 6 */
    "extended inquiry", "LE and BR/EDR", NULL, "simple pairing",
    "encapsulated PDU", "err. data report", "non-flush flag", NULL,
    /* byte 7 */
    "LSTO", "inquiry TX power", "EPC", NULL,
    NULL, NULL, NULL, "extended features",
};

/* Page 1: host-controlled features. */
static const char *const page1[64] = {
    "SSP host", "LE host", "LE and BR/EDR host", "SC host",
};

/* Page 2: CSB / Secure Connections controller features. */
static const char *const page2[64] = {
    /* byte 0 */
    "CSB central", "CSB peripheral", "sync train", "sync scan",
    "inquiry resp. notify", "generalized iscan", "coarse clock adj.", NULL,
    /* byte 1 */
    "SC controller", "ping", "slot avail. mask", "train nudging",
};

const char *bt_lmp_feature_name(unsigned int page, unsigned int bit)
{
    if (bit >= 64u)
        return NULL;
    switch (page)
    {
    case 0: return page0[bit];
    case 1: return page1[bit];
    case 2: return page2[bit];
    default: return NULL;
    }
}

size_t bt_lmp_features_format(unsigned int page, const uint8_t bytes[8],
                              char *buf, size_t len)
{
    if (!buf || len == 0u)
        return 0u;
    buf[0] = '\0';
    if (!bytes)
        return 0u;
    size_t used = 0u, count = 0u;
    for (unsigned int bit = 0; bit < 64u; bit++)
    {
        if (!(bytes[bit / 8u] & (1u << (bit % 8u))))
            continue;
        const char *name = bt_lmp_feature_name(page, bit);
        if (!name)
            continue;
        int n = snprintf(buf + used, len - used, "%s<%s>", count ? " " : "", name);
        if (n < 0 || (size_t)n >= len - used)
        {
            buf[used] = '\0';
            break;
        }
        used += (size_t)n;
        count++;
    }
    return count;
}

void bt_cod_format_parts(uint32_t cod, char *major, size_t major_cap, char *minor,
                         size_t minor_cap, char *services, size_t services_cap)
{
    unsigned int maj = (cod >> 8u) & 0x1Fu;
    if (major && major_cap)
        snprintf(major, major_cap, "%s", bt_cod_major_device_name(maj));
    if (minor && minor_cap)
        bt_cod_minor_format(maj, (cod >> 2u) & 0x3Fu, minor, minor_cap);
    if (services && services_cap)
    {
        size_t pos = 0u;
        services[0] = '\0';
        for (unsigned int bit = 13u; bit <= 23u; bit++)
        {
            const char *n = ((cod >> bit) & 1u) ? bt_cod_major_service_name(bit) : NULL;
            if (!n || pos >= services_cap)
                continue;
            int w = snprintf(services + pos, services_cap - pos, "%s%s",
                             pos ? ", " : "", n);
            if (w > 0)
                pos += (size_t)w;
        }
    }
}
