/**
 * @file cli_options.h
 * @brief Command-line parsing shared by every `supertooth` mode: one option
 *        table gated by per-mode feature flags, one getopt loop, the value
 *        parsers, and the usage text generated from the same flags.
 */
#ifndef CLI_OPTIONS_H
#define CLI_OPTIONS_H

#include <stdbool.h>
#include <stdint.h>

#include "app_common.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Highest BR/EDR channel number (the band is 0..78). */
#define CLI_BREDR_MAX_CHANNEL 78u

/** Highest LE channel number (0..39). */
#define CLI_LE_MAX_CHANNEL 39u

/** Highest --ac-errors value (the sync word is 64 bits). */
#define CLI_MAX_AC_ERRORS 64u

/** Option groups a mode accepts (device, gain, --debug and -c/-b are
 *  common to every capture mode). */
enum
{
    CLI_F_VIEW      = 1u << 0, /**< -v/--view */
    CLI_F_DECODE    = 1u << 1, /**< --exhaustive, --pfb-threads */
    CLI_F_LE        = 1u << 2, /**< --enforce-crc, --le-phy */
    CLI_F_BREDR     = 1u << 3, /**< --ac-errors, --full-clock-solving,
                                    --probe-names, --probe-extended-info,
                                    --probe-discoverable,
                                    --page-discoverable,
                                    --discover-interval,
                                    --hci */
    CLI_F_LAP       = 1u << 4, /**< -l/--lap */
    CLI_F_LE_WINDOW = 1u << 5, /**< -c/-b count LE channels, not BR/EDR */
};

/** One `supertooth` capture mode. */
typedef struct
{
    const char *name;     /**< mode word, e.g. "le" */
    const char *title;    /**< banner title, e.g. "Supertooth LE" */
    unsigned int features; /**< CLI_F_* */
} cli_mode_t;

/** Everything a capture mode reads from its command line. */
typedef struct
{
    app_output_mode_t view;
    bool debug;
    bool exhaustive;
    unsigned int pfb_threads;  /**< 0 = auto */

    bool list_devices;         /**< -d given (bare = list) */
    const char *device_spec;   /**< -d argument, NULL when bare */
    const char *gain_raw;      /**< -g argument, NULL = device defaults */
    /** --export-devices file: device list written at session end (NULL = off). */
    const char *export_devices;

    unsigned int channels;     /**< -c (LE or BR/EDR channels, per mode) */
    unsigned int bottom;       /**< -b (LE or BR/EDR channel number) */
    bool channels_explicit;
    bool bottom_explicit;
    /** -c had a missing or invalid value. Reported by the mode once the
     *  device is resolved, because the valid counts depend on the radio. */
    bool channels_invalid;
    const char *channels_bad_arg; /**< offending -c value, NULL = missing */

    bool enforce_crc;
    unsigned int le_phys;      /**< LE_PHY_MASK_* (default: all) */
    unsigned int ac_errors;
    bool full_clock_solving;   /**< hop-sequence CLK27 / AFH (default on) */
    bool probe_names;          /**< query central names over HCI (default off) */
    bool probe_extended;       /**< query LMP version / features (default off) */
    bool probe_discoverable;   /**< HCI inquiry for discoverable devices (default off) */
    bool page_discoverable; /**< probes page found devices too
                                    (default off: inquiry/EIR only) */
    unsigned int discover_interval_s; /**< --discover-interval (default 30) */
    int hci_dev;               /**< --hci adapter index (default 0 = hci0) */
    bool list_hci;             /**< bare --hci: list adapters and exit */
    bool lap_filter_enabled;
    uint32_t lap_filter;
} cli_opts_t;

typedef enum
{
    CLI_PARSE_OK = 0,      /**< continue into the mode */
    CLI_PARSE_EXIT_OK,     /**< --help / --version handled */
    CLI_PARSE_EXIT_FAIL,   /**< bad input (diagnostic printed) */
} cli_parse_result_t;

/** Fill @p opts with the defaults for @p mode (summary view, CRC
 *  enforcement on, the build-default device's channel count). */
void cli_opts_defaults(const cli_mode_t *mode, cli_opts_t *opts);

/** Parse argv[1..] for @p mode into @p opts (call cli_opts_defaults
 *  first). argv[0] is used as the program name in diagnostics. Stray
 *  positional arguments are rejected. */
cli_parse_result_t cli_parse_args(const cli_mode_t *mode, int argc,
                                  char *argv[], cli_opts_t *opts);

/** Print @p mode's usage text to stderr. */
void cli_print_usage(const cli_mode_t *mode, const char *prog);

/** Name of a view mode ("full", "summary", "devices"). */
const char *cli_view_name(app_output_mode_t view);

/* Value parsers: 0 on success (@p out written), -1 on a bad value. */
int cli_parse_bredr_channel_count(const char *arg, unsigned int *out);
int cli_parse_bredr_bottom(const char *arg, unsigned int *out);
int cli_parse_le_channel_count(const char *arg, unsigned int *out);
int cli_parse_le_bottom(const char *arg, unsigned int *out);
int cli_parse_lap(const char *arg, uint32_t *out);
int cli_parse_ac_errors(const char *arg, unsigned int *out);
/** "hciN" or "N" -> N. */
int cli_parse_hci(const char *arg, int *out);
/** "on"/"1"/NULL -> true, "off"/"0" -> false. */
int cli_parse_on_off(const char *arg, bool *out);
/** Parse a --le-phy list ("1m,2m,coded" / "all") into LE_PHY_MASK_*. */
int cli_parse_le_phys(const char *arg, unsigned int *out);

#ifdef __cplusplus
}
#endif

#endif /* CLI_OPTIONS_H */
