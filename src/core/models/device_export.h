/**
 * @file models/device_export.h
 * @brief Write device-list records (models/device_record.h) as CSV, JSON or
 *        a plain-text list of one field (TXT).
 *
 * CSV: one header row, then one row per record with every scalar field
 * (RFC 4180 quoting, UTF-8, empty cell = unknown / not applicable). Text
 * cells that a spreadsheet would read as a formula (leading = + - @ TAB CR)
 * get a leading apostrophe: names and services come from the air.
 *
 * JSON: {"format":"supertooth-devices","format_version":1,...,"devices":[...]}
 * with the same fields as typed values (null = unknown / not applicable),
 * comma-separated lists as arrays, plus the nested data the CSV leaves out:
 * packet_types, lmp_features (with feature names), phy_packets and
 * afh_channels.
 */
#ifndef DEVICE_EXPORT_H
#define DEVICE_EXPORT_H

#include <stddef.h>
#include <stdio.h>

#include "device_record.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
    DEVICE_EXPORT_CSV = 0,
    DEVICE_EXPORT_JSON = 1,
    /* Plain text, one value per line, unique, in device-list order. */
    DEVICE_EXPORT_TXT_IDENTIFIER = 2, /**< identifier of every row except
                                           piconet members and GIAC/LIAC
                                           inquiry rows */
    DEVICE_EXPORT_TXT_BDADDR = 3,     /**< "NN:NN:UU:LL:LL:LL" per known
                                           LAP+UAP; NAP 00:00 if unknown */
    DEVICE_EXPORT_TXT_LAP = 4,        /**< "LL:LL:LL" per BR/EDR LAP
                                           (GIAC/LIAC rows left out) */
    DEVICE_EXPORT_TXT_ADVA = 5,       /**< LE advertiser addresses */
} device_export_format_t;

#define DEVICE_EXPORT_FORMAT_NAME    "supertooth-devices"
#define DEVICE_EXPORT_FORMAT_VERSION 1

/** CSV columns (header names), in order. */
size_t device_export_csv_column_count(void);
const char *device_export_csv_column_name(size_t i);

/** Write @p n records to @p f. Returns 0, or -1 on a write error. */
int device_export_csv(FILE *f, const device_record_t *recs, size_t n);

/** Write @p n records to @p f; @p version is the app version (may be NULL)
 *  and @p exported_ms the export time in Unix epoch ms. */
int device_export_json(FILE *f, const device_record_t *recs, size_t n,
                       const char *version, uint64_t exported_ms);

/** Write @p n records to @p f as one of the DEVICE_EXPORT_TXT_* lists
 *  (@p fmt). Returns 0, or -1 on a write error or a non-TXT format. */
int device_export_txt(FILE *f, const device_record_t *recs, size_t n,
                      device_export_format_t fmt);

/**
 * Write @p n records to @p path in @p fmt: to "<path>.tmp" first, renamed
 * over @p path once complete, so a failed export never leaves a partial
 * file. Returns 0, or -1 with a message in @p err.
 */
int device_export_to_path(const char *path, device_export_format_t fmt,
                          const device_record_t *recs, size_t n,
                          const char *version, char *err, size_t errcap);

/** Format from a file name: ".json" (any case) is JSON, anything else CSV. */
device_export_format_t device_export_format_for_path(const char *path);

#ifdef __cplusplus
}
#endif

#endif /* DEVICE_EXPORT_H */
