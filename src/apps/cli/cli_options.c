#include "cli_options.h"

#include <getopt.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

#include "ble_bitstream_decoder.h"
#include "hci_raw.h"
#include "channelizer_service.h"
#include "version.h"

/* Long-only options use codes above the ASCII range of the short options. */
enum
{
    OPT_DEBUG = 0x100,
    OPT_ENFORCE_CRC,
    OPT_AC_ERRORS,
    OPT_EXHAUSTIVE,
    OPT_PFB_THREADS,
    OPT_FULL_CLOCK,
    OPT_PROBE_NAMES,
    OPT_PROBE_EXTENDED,
    OPT_PROBE_DISCOVERABLE,
    OPT_PAGE_DISCOVERABLE,
    OPT_DISCOVER_INTERVAL,
    OPT_HCI,
    OPT_LE_PHY,
    OPT_EXPORT_DEVICES,
};

/* Every option any mode accepts; a mode sees the rows whose feature it
 * has (0 = every mode). */
typedef struct
{
    struct option opt;
    const char *short_spec; /* getopt short form, NULL for long-only */
    unsigned int feature;
} cli_option_row_t;

static const cli_option_row_t s_options[] = {
    {{"view", required_argument, NULL, 'v'}, "v:", CLI_F_VIEW},
    {{"lap", required_argument, NULL, 'l'}, "l:", CLI_F_LAP},
    {{"channels", optional_argument, NULL, 'c'}, "c::", 0u},
    {{"bottom", required_argument, NULL, 'b'}, "b:", 0u},
    {{"device", optional_argument, NULL, 'd'}, "d::", 0u},
    {{"gain", required_argument, NULL, 'g'}, "g:", 0u},
    {{"debug", no_argument, NULL, OPT_DEBUG}, NULL, 0u},
    {{"exhaustive", no_argument, NULL, OPT_EXHAUSTIVE}, NULL, CLI_F_DECODE},
    {{"pfb-threads", required_argument, NULL, OPT_PFB_THREADS}, NULL, CLI_F_DECODE},
    {{"export-devices", required_argument, NULL, OPT_EXPORT_DEVICES}, NULL, CLI_F_DECODE},
    {{"ac-errors", required_argument, NULL, OPT_AC_ERRORS}, NULL, CLI_F_BREDR},
    {{"full-clock-solving", required_argument, NULL, OPT_FULL_CLOCK}, NULL, CLI_F_BREDR},
    {{"probe-names", required_argument, NULL, OPT_PROBE_NAMES}, NULL, CLI_F_BREDR},
    {{"probe-extended-info", required_argument, NULL, OPT_PROBE_EXTENDED}, NULL, CLI_F_BREDR},
    {{"probe-discoverable", required_argument, NULL, OPT_PROBE_DISCOVERABLE}, NULL, CLI_F_BREDR},
    {{"page-discoverable", required_argument, NULL, OPT_PAGE_DISCOVERABLE}, NULL, CLI_F_BREDR},
    {{"discover-interval", required_argument, NULL, OPT_DISCOVER_INTERVAL}, NULL, CLI_F_BREDR},
    {{"hci", optional_argument, NULL, OPT_HCI}, NULL, CLI_F_BREDR},
    {{"enforce-crc", required_argument, NULL, OPT_ENFORCE_CRC}, NULL, CLI_F_LE},
    {{"le-phy", required_argument, NULL, OPT_LE_PHY}, NULL, CLI_F_LE},
    {{"version", no_argument, NULL, 'V'}, "V", 0u},
    {{"help", no_argument, NULL, 'h'}, "h", 0u},
};
#define CLI_OPTION_COUNT (sizeof(s_options) / sizeof(s_options[0]))

static const struct
{
    app_output_mode_t mode;
    const char *name;
} s_views[] = {
    {APP_OUTPUT_MODE_FULL, "full"},
    {APP_OUTPUT_MODE_SUMMARY, "summary"},
    {APP_OUTPUT_MODE_DEVICES, "devices"},
};

/* ---- value parsers ---------------------------------------------------- */

/* Strict whole-string unsigned parse (decimal, 0x hex or 0 octal) into
 * [lo, hi]. */
static int parse_ulong_range(const char *arg, unsigned long lo,
                             unsigned long hi, unsigned long *out)
{
    char *end = NULL;
    if (!arg || !out || arg[0] == '-')
        return -1;
    unsigned long v = strtoul(arg, &end, 0);
    if (end == arg || *end != '\0' || v < lo || v > hi)
        return -1;
    *out = v;
    return 0;
}

static int parse_uint_range(const char *arg, unsigned int lo, unsigned int hi,
                            unsigned int *out)
{
    unsigned long v;
    if (!out || parse_ulong_range(arg, lo, hi, &v) != 0)
        return -1;
    *out = (unsigned int)v;
    return 0;
}

int cli_parse_bredr_channel_count(const char *arg, unsigned int *out)
{
    if (!arg || !out)
        return -1;
    /* "all" is the full 0..78 band (79 channels at 80 Msps). */
    if (strcasecmp(arg, "all") == 0)
    {
        *out = BREDR_SESSION_MAX_CHANNELS;
        return 0;
    }
    unsigned int v;
    if (parse_uint_range(arg, 2u, BREDR_SESSION_MAX_CHANNELS, &v) != 0)
        return -1;
    /* 79 ("all") is the odd exception; every other count must be even. */
    if (v != BREDR_SESSION_MAX_CHANNELS && (v & 1u) != 0u)
        return -1;
    *out = v;
    return 0;
}

int cli_parse_bredr_bottom(const char *arg, unsigned int *out)
{
    return parse_uint_range(arg, 0u, CLI_BREDR_MAX_CHANNEL, out);
}

int cli_parse_le_channel_count(const char *arg, unsigned int *out)
{
    return parse_uint_range(arg, 1u, BLE_SESSION_MAX_CHANNELS, out);
}

int cli_parse_le_bottom(const char *arg, unsigned int *out)
{
    return parse_uint_range(arg, 0u, CLI_LE_MAX_CHANNEL, out);
}

int cli_parse_lap(const char *arg, uint32_t *out)
{
    unsigned long v;
    if (!out || parse_ulong_range(arg, 0ul, 0xFFFFFFul, &v) != 0)
        return -1;
    *out = (uint32_t)v;
    return 0;
}

int cli_parse_ac_errors(const char *arg, unsigned int *out)
{
    return parse_uint_range(arg, 0u, CLI_MAX_AC_ERRORS, out);
}

int cli_parse_hci(const char *arg, int *out)
{
    int dev = hci_parse_dev(arg);
    if (dev < 0 || !out)
        return -1;
    *out = dev;
    return 0;
}

int cli_parse_on_off(const char *arg, bool *out)
{
    const char *v = arg ? arg : "on";
    if (!out)
        return -1;
    if (strcmp(v, "on") == 0 || strcmp(v, "1") == 0)
        *out = true;
    else if (strcmp(v, "off") == 0 || strcmp(v, "0") == 0)
        *out = false;
    else
        return -1;
    return 0;
}

int cli_parse_le_phys(const char *arg, unsigned int *out)
{
    if (!arg || !out || !arg[0])
        return -1;
    unsigned int mask = 0u;
    const char *p = arg;
    while (*p)
    {
        const char *end = strchr(p, ',');
        size_t n = end ? (size_t)(end - p) : strlen(p);
        if (n == 2u && strncasecmp(p, "1m", 2u) == 0)
            mask |= LE_PHY_MASK_1M;
        else if (n == 2u && strncasecmp(p, "2m", 2u) == 0)
            mask |= LE_PHY_MASK_2M;
        else if (n == 5u && strncasecmp(p, "coded", 5u) == 0)
            mask |= LE_PHY_MASK_CODED;
        else if (n == 3u && strncasecmp(p, "all", 3u) == 0)
            mask |= LE_PHY_MASK_ALL;
        else
            return -1;
        if (!end)
            break;
        p = end + 1;
        if (!*p)
            return -1;   /* trailing comma */
    }
    *out = mask;
    return 0;
}

static int parse_view(const char *arg, app_output_mode_t *out)
{
    for (size_t i = 0u; arg && i < sizeof(s_views) / sizeof(s_views[0]); i++)
    {
        if (strcmp(arg, s_views[i].name) == 0)
        {
            *out = s_views[i].mode;
            return 0;
        }
    }
    return -1;
}

const char *cli_view_name(app_output_mode_t view)
{
    for (size_t i = 0u; i < sizeof(s_views) / sizeof(s_views[0]); i++)
        if (s_views[i].mode == view)
            return s_views[i].name;
    return "";
}

/* ---- usage ------------------------------------------------------------ */

static void usage_line(const char *flag, const char *text)
{
    fprintf(stderr, "  %-30s %s\n", flag, text);
}

void cli_print_usage(const cli_mode_t *mode, const char *prog)
{
    const unsigned int f = mode->features;
    const radio_device_type_t dtype = app_default_device_type();
    char text[160];

    fprintf(stderr, "Usage: %s [options]\n", prog);
    fprintf(stderr, "\nGeneral Options:\n");
    if (f & CLI_F_VIEW)
        usage_line("-v, --view", "Packet view style: full, summary, devices (default: summary)");
    if (f & CLI_F_LE_WINDOW)
    {
        snprintf(text, sizeof(text),
                 "Number of consecutive LE RF channels (1-%u, default: %u)",
                 BLE_SESSION_MAX_CHANNELS, session_default_ble_count(dtype));
        usage_line("-c, --channels N", text);
        usage_line("-b, --bottom CH", "Bottom LE channel of the window (0-39, default: 37)");
    }
    else
    {
        snprintf(text, sizeof(text),
                 "Number of BR/EDR channels from bottom (even 2-78, 79/\"all\" = "
                 "full band, default: %u)",
                 session_default_bredr_count(dtype));
        usage_line("-c, --channels N", text);
        snprintf(text, sizeof(text),
                 "Lowest BR/EDR channel to process (0-%u, default: 0)",
                 CLI_BREDR_MAX_CHANNEL);
        usage_line("-b, --bottom CH", text);
    }
    usage_line("-d, --device <selection>",
               "List available devices, or select one by number, type, or <type>:<id>");
    radio_print_gain_usage();
    usage_line("--debug", "Print block-drop diagnostics");
    if (f & CLI_F_DECODE)
    {
        usage_line("--exhaustive",
                   "Replay as fast as consumers allow, never drop (default: realtime)");
        usage_line("--pfb-threads <n>",
                   "PFB channelizer worker threads (default: auto from sample rate)");
        usage_line("--export-devices <file>",
                   "Write the device list when the session ends (.json: JSON, else CSV)");
    }
    if (f & (CLI_F_LAP | CLI_F_BREDR))
    {
        fprintf(stderr, "\nBR/EDR Options:\n");
        if (f & CLI_F_LAP)
            usage_line("-l, --lap LAP", "Only track/report this LAP (e.g. 0x1FC475)");
        if (f & CLI_F_BREDR)
        {
            usage_line("--ac-errors N", "Max access-code bit errors (default: 0, strict)");
            usage_line("--full-clock-solving on|off",
                       "Recover each piconet's full clock and AFH map from its hops (default: on)");
            usage_line("--probe-names on|off",
                       "Ask each central for its name over a local Bluetooth adapter "
                       "once its UAP is known (no privileges needed; default: off)");
            usage_line("--probe-extended-info on|off",
                       "Also read each central's LMP version, manufacturer and features "
                       "(needs root/CAP_NET_RAW; prompts via polkit; default: off)");
            usage_line("--probe-discoverable on|off",
                       "While no probe is due, scan (HCI inquiry) for discoverable "
                       "devices: name, class and RSSI from their responses (no "
                       "privileges needed; default: off)");
            usage_line("--page-discoverable on|off",
                       "Also run --probe-names / --probe-extended-info on found "
                       "devices, which pages them (default: off: a device only the "
                       "inquiry found is never paged, so it is not put in a "
                       "piconet)");
            usage_line("--discover-interval S",
                       "Seconds between inquiries: 10, 30, 60, 120 or 300 (default: 30)");
            usage_line("--hci [hciN]",
                       "Adapter for the probes (default: hci0); bare --hci lists adapters");
        }
    }
    if (f & CLI_F_LE)
    {
        fprintf(stderr, "\nLE Options:\n");
        usage_line("--enforce-crc on|off", "Drop LE frames whose CRC fails (default: on)");
        usage_line("--le-phy LIST",
                   "LE PHYs to decode: comma list of 1m, 2m, coded, or all (default: all)");
    }
    fprintf(stderr, "\nOther Options:\n");
    usage_line("-V, --version", "Print version and exit");
    usage_line("-h, --help", "Print this help and exit");
}

/* ---- parsing ---------------------------------------------------------- */

void cli_opts_defaults(const cli_mode_t *mode, cli_opts_t *opts)
{
    const radio_device_type_t dtype = app_default_device_type();

    memset(opts, 0, sizeof(*opts));
    opts->view = APP_OUTPUT_MODE_SUMMARY;
    opts->enforce_crc = true;
    opts->le_phys = LE_PHY_MASK_ALL;
    opts->full_clock_solving = true;
    opts->discover_interval_s = SESSION_DISCOVER_INTERVAL_DEFAULT_S;
    if (mode->features & CLI_F_LE_WINDOW)
    {
        opts->channels = session_default_ble_count(dtype);
        opts->bottom = BLE_CH37_INDEX;
    }
    else
    {
        opts->channels = session_default_bredr_count(dtype);
    }
}

/* Report a bad option value and fail. */
static cli_parse_result_t bad_value(const cli_mode_t *mode, const char *prog,
                                    const char *flag, const char *arg,
                                    const char *expected)
{
    fprintf(stderr, "Invalid %s value: %s (expected %s)\n", flag,
            arg ? arg : "(none)", expected);
    cli_print_usage(mode, prog);
    return CLI_PARSE_EXIT_FAIL;
}

cli_parse_result_t cli_parse_args(const cli_mode_t *mode, int argc,
                                  char *argv[], cli_opts_t *o)
{
    struct option long_opts[CLI_OPTION_COUNT + 1u];
    char short_opts[2u * CLI_OPTION_COUNT + 1u];
    const char *prog = argv[0];
    const bool le_window = (mode->features & CLI_F_LE_WINDOW) != 0u;
    char expected[64];
    size_t nl = 0u;
    int opt;

    short_opts[0] = '\0';
    for (size_t i = 0u; i < CLI_OPTION_COUNT; i++)
    {
        if (s_options[i].feature && !(mode->features & s_options[i].feature))
            continue;
        long_opts[nl++] = s_options[i].opt;
        if (s_options[i].short_spec)
            strcat(short_opts, s_options[i].short_spec);
    }
    memset(&long_opts[nl], 0, sizeof(long_opts[nl]));

    while ((opt = getopt_long(argc, argv, short_opts, long_opts, NULL)) != -1)
    {
        switch (opt)
        {
        case 'v':
            if (parse_view(optarg, &o->view) != 0)
                return bad_value(mode, prog, "--view", optarg,
                                 "full, summary or devices");
            break;
        case 'l':
            if (cli_parse_lap(optarg, &o->lap_filter) != 0)
                return bad_value(mode, prog, "--lap", optarg,
                                 "a 24-bit LAP, e.g. 0x1FC475");
            o->lap_filter_enabled = true;
            break;
        case 'c':
        {
            /* Optional argument (so a bare -c gets a useful message rather
             * than getopt's): take a spaced value as -d does. A bad value
             * is only recorded here; the valid counts depend on the radio,
             * which is known once -d has been resolved. */
            const char *arg = optarg;
            if (!arg && optind < argc && argv[optind][0] != '-')
                arg = argv[optind++];
            if (!arg || (le_window
                    ? cli_parse_le_channel_count(arg, &o->channels) != 0
                    : cli_parse_bredr_channel_count(arg, &o->channels) != 0))
            {
                o->channels_invalid = true;
                o->channels_bad_arg = arg;
                break;
            }
            o->channels_explicit = true;
            break;
        }
        case 'b':
            if (le_window ? cli_parse_le_bottom(optarg, &o->bottom) != 0
                          : cli_parse_bredr_bottom(optarg, &o->bottom) != 0)
            {
                snprintf(expected, sizeof(expected), "0-%u",
                         le_window ? CLI_LE_MAX_CHANNEL : CLI_BREDR_MAX_CHANNEL);
                return bad_value(mode, prog, "--bottom", optarg, expected);
            }
            o->bottom_explicit = true;
            break;
        case 'd':
            /* getopt's optional_argument doesn't attach a spaced argument to
             * a short option: take the next token unless it is an option. */
            o->list_devices = true;
            o->device_spec = optarg;
            if (!o->device_spec && optind < argc && argv[optind][0] != '-')
                o->device_spec = argv[optind++];
            break;
        case 'g':
            o->gain_raw = optarg;
            break;
        case OPT_EXPORT_DEVICES:
            if (!optarg || !optarg[0])
                return bad_value(mode, prog, "--export-devices", optarg, "a file name");
            o->export_devices = optarg;
            break;
        case OPT_DEBUG:
            o->debug = true;
            break;
        case OPT_EXHAUSTIVE:
            o->exhaustive = true;
            break;
        case OPT_PFB_THREADS:
            if (parse_uint_range(optarg, 1u, CHANNELIZER_SERVICE_MAX_WORKERS,
                                 &o->pfb_threads) != 0)
            {
                snprintf(expected, sizeof(expected), "1-%u",
                         CHANNELIZER_SERVICE_MAX_WORKERS);
                return bad_value(mode, prog, "--pfb-threads", optarg, expected);
            }
            break;
        case OPT_AC_ERRORS:
            if (cli_parse_ac_errors(optarg, &o->ac_errors) != 0)
            {
                snprintf(expected, sizeof(expected), "0-%u", CLI_MAX_AC_ERRORS);
                return bad_value(mode, prog, "--ac-errors", optarg, expected);
            }
            break;
        case OPT_FULL_CLOCK:
            if (cli_parse_on_off(optarg, &o->full_clock_solving) != 0)
                return bad_value(mode, prog, "--full-clock-solving", optarg, "on or off");
            break;
        case OPT_PROBE_NAMES:
            if (cli_parse_on_off(optarg, &o->probe_names) != 0)
                return bad_value(mode, prog, "--probe-names", optarg, "on or off");
            break;
        case OPT_PROBE_EXTENDED:
            if (cli_parse_on_off(optarg, &o->probe_extended) != 0)
                return bad_value(mode, prog, "--probe-extended-info", optarg, "on or off");
            break;
        case OPT_PROBE_DISCOVERABLE:
            if (cli_parse_on_off(optarg, &o->probe_discoverable) != 0)
                return bad_value(mode, prog, "--probe-discoverable", optarg, "on or off");
            break;
        case OPT_PAGE_DISCOVERABLE:
            if (cli_parse_on_off(optarg, &o->page_discoverable) != 0)
                return bad_value(mode, prog, "--page-discoverable", optarg,
                                 "on or off");
            break;
        case OPT_DISCOVER_INTERVAL:
        {
            char *end = NULL;
            unsigned long v = strtoul(optarg, &end, 10);
            if (!end || end == optarg || *end != '\0' || v > 100000ul ||
                !session_discover_interval_valid((unsigned int)v))
                return bad_value(mode, prog, "--discover-interval", optarg,
                                 "10, 30, 60, 120 or 300");
            o->discover_interval_s = (unsigned int)v;
            break;
        }
        case OPT_HCI:
        {
            /* Optional argument: take a spaced value as -d does; none at
             * all lists the adapters. */
            const char *arg = optarg;
            if (!arg && optind < argc && argv[optind][0] != '-')
                arg = argv[optind++];
            if (!arg)
            {
                o->list_hci = true;
                break;
            }
            if (cli_parse_hci(arg, &o->hci_dev) != 0)
                return bad_value(mode, prog, "--hci", arg, "an adapter, e.g. hci0");
            break;
        }
        case OPT_LE_PHY:
            if (cli_parse_le_phys(optarg, &o->le_phys) != 0)
                return bad_value(mode, prog, "--le-phy", optarg,
                                 "a comma list of 1m, 2m, coded, all");
            break;
        case OPT_ENFORCE_CRC:
            if (cli_parse_on_off(optarg, &o->enforce_crc) != 0)
                return bad_value(mode, prog, "--enforce-crc", optarg, "on or off");
            break;
        case 'V':
            printf("supertooth %s %s\n", mode->name, supertooth_get_version());
            return CLI_PARSE_EXIT_OK;
        case 'h':
            cli_print_usage(mode, prog);
            return CLI_PARSE_EXIT_OK;
        default:
            cli_print_usage(mode, prog);
            return CLI_PARSE_EXIT_FAIL;
        }
    }
    if (optind != argc)
    {
        fprintf(stderr, "Unexpected argument: %s\n", argv[optind]);
        cli_print_usage(mode, prog);
        return CLI_PARSE_EXIT_FAIL;
    }
    return CLI_PARSE_OK;
}
