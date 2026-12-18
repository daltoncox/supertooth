/* `supertooth` operating modes.
 *
 * The three decode modes (le, bredr, hybrid) share one flow, driven by the
 * mode's feature flags (cli_options.h):
 *
 *   parse -> resolve device -> resolve window -> tune / replay / gain
 *         -> banner -> session open + run (with the selected view) -> summary
 *
 * `record` reuses the same parsing and BR/EDR window resolution, then
 * streams raw IQ to a WAV file instead of decoding. `devices` only lists
 * radios.
 *
 * Entry points (declared in supertooth.c, which strips the mode word before
 * dispatching; `ble` and `classic` are hidden aliases of `le` and `bredr`):
 *   ble_main, bredr_main, hybrid_main, devices_main, record_main.
 *
 * Only one mode runs per process, so the packet callbacks read the parsed
 * options and the packet counter from file-scope state.
 */

#include <getopt.h>
#include <inttypes.h>
#include <signal.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>

#include "app_active_info.h"
#include "app_common.h"
#include "app_device_view.h"
#include "app_summary_view.h"
#include "ble_bitstream_decoder.h"
#include "ble_display.h"
#include "bredr_display.h"
#include "bt_assigned_numbers.h"
#include "cli_options.h"
#include "device_export.h"
#include "device_records.h"
#include "file.h"
#include "session.h"
#include "version.h"
#include "wav.h"

/* Debug progress line every this many recorded blocks. */
#define RECORD_DEBUG_EVERY_BLOCKS 500ul

static const cli_mode_t s_mode_le = {
    "le", "Supertooth LE",
    CLI_F_VIEW | CLI_F_DECODE | CLI_F_LE | CLI_F_LE_WINDOW,
};
static const cli_mode_t s_mode_bredr = {
    "bredr", "Supertooth BR/EDR",
    CLI_F_VIEW | CLI_F_DECODE | CLI_F_BREDR | CLI_F_LAP,
};
static const cli_mode_t s_mode_hybrid = {
    "hybrid", "Supertooth Hybrid",
    CLI_F_VIEW | CLI_F_DECODE | CLI_F_LE | CLI_F_BREDR,
};
static const cli_mode_t s_mode_record = {
    "record", "Supertooth Record", 0u,
};

static bool mode_decodes_le(const cli_mode_t *m)
{
    return (m->features & CLI_F_LE) != 0u;
}

static bool mode_decodes_bredr(const cli_mode_t *m)
{
    return (m->features & CLI_F_BREDR) != 0u;
}


static bool mode_le_window(const cli_mode_t *m)
{
    return (m->features & CLI_F_LE_WINDOW) != 0u;
}

/* Resolved capture plan: everything derived from the options before the
 * session opens. */
typedef struct
{
    app_device_spec_t device;
    radio_gain_spec_t gain;
    session_protocol_ref_t ref;
    unsigned int tune_bottom;   /* RF index (LE) or BR/EDR channel */
    uint32_t lo_hz;
    uint32_t rate_hz;
    bool is_file;
    uint32_t file_rate_hz;
    uint64_t file_center_hz;
} cli_plan_t;

/* -------------------------------------------------------------------------
 * Packet output (callbacks run on the session's collector threads)
 * -------------------------------------------------------------------------*/

static cli_opts_t g_opts;

/* "LE PHYs     : 1M, 2M, Coded" */
static void print_le_phys(const cli_mode_t *mode)
{
    (void)mode;
    unsigned int phys = g_opts.le_phys;
    printf("LE PHYs     :");
    const char *sep = " ";
    if (phys & LE_PHY_MASK_1M) { printf("%s1M", sep); sep = ", "; }
    if (phys & LE_PHY_MASK_2M) { printf("%s2M", sep); sep = ", "; }
    if (phys & LE_PHY_MASK_CODED) { printf("%sCoded", sep); sep = ", "; }
    if (sep[0] == ' ')
        printf(" none");
    printf("\n");
}
/* Packets accepted for display (same filters in every view; the devices
 * view counts them without printing). Collector threads of both protocols
 * bump it; printing views do so under the output lock so numbers follow
 * print order. */
static _Atomic unsigned long g_packet_count = 0ul;

static const char *const PACKET_RULE =
    "--------------------------------------------------\n";

/* Full view: the RX block shared by both protocols. */
static void print_rx_info(unsigned long packet_no, const rx_metadata_t *meta,
                          const char *type)
{
    printf("\n------------------ Packet #%lu --------------------\n", packet_no);
    printf("[RX Info]\n");
    printf("Radio Sample : %" PRIu64 " (%u Msps input)\n",
           meta->radio_start_sample_index,
           (unsigned int)(meta->radio_sample_rate_hz / 1000000u));
    printf("Type         : %s\n", type);
    printf("Frequency    : %u MHz (Channel %u)\n",
           (unsigned int)(meta->center_frequency_hz / 1000000u),
           meta->channel_index);
    printf("RSSI         : %.2f dBr\n\n", meta->rssi_dbr);
}

/* In the devices view the live table thread owns stdout, so packets are
 * only counted. The summary and full views print one record per packet
 * under the output lock. */
static void handle_ble_packet(const ble_event_t *event, void *user)
{
    ble_packet_t pkt;
    int decoded;
    (void)user;

    decoded = ble_decode_frame(&event->frame, event->meta.channel_index, &pkt);
    if (g_opts.enforce_crc && (decoded != 0 || !ble_verify_crc(&pkt)))
        return;
    if (g_opts.view == APP_OUTPUT_MODE_DEVICES)
    {
        atomic_fetch_add(&g_packet_count, 1ul);
        return;
    }

    app_output_lock();
    unsigned long packet_no = atomic_fetch_add(&g_packet_count, 1ul) + 1ul;
    if (g_opts.view == APP_OUTPUT_MODE_SUMMARY)
    {
        app_summary_view_print_ble(packet_no, event);
    }
    else
    {
        print_rx_info(packet_no, &event->meta, "BLE");
        if (decoded == 0)
            ble_print_packet(&pkt);
        else
            printf("[BLE Decode Error]\n");
        fputs(PACKET_RULE, stdout);
    }
    fflush(stdout);
    app_output_unlock();
}

/* New active info for a central: shown inline in the packet views (the
 * devices view table shows the name on the Central row instead). */
static void handle_remote_info(uint32_t lap, uint8_t uap,
                               const bredr_remote_info_t *info, void *user)
{
    (void)user;
    if (g_opts.view == APP_OUTPUT_MODE_DEVICES)
        return;
    app_output_lock();
    if (app_active_info_report(stdout, lap, uap, info))
        fflush(stdout);
    app_output_unlock();
}

static void handle_discovered(const bredr_discovered_t *d, void *user)
{
    (void)user;
    if (g_opts.view == APP_OUTPUT_MODE_DEVICES)
        return;
    char cod[DEVICE_COD_MAX] = "";
    if (d->cod)
        bt_cod_format(d->cod, cod, sizeof(cod));
    char rssi[16] = "";
    if (d->rssi_valid)
        snprintf(rssi, sizeof(rssi), "  %d dBm", d->rssi);
    app_output_lock();
    printf("[discoverable] %02X:%02X:%02X:%02X:%02X:%02X%s%s%s%s%s%s\n",
           (unsigned)(d->nap >> 8), (unsigned)(d->nap & 0xFFu), d->uap,
           (unsigned)((d->lap >> 16) & 0xFFu), (unsigned)((d->lap >> 8) & 0xFFu),
           (unsigned)(d->lap & 0xFFu), d->name[0] ? "  \"" : "", d->name,
           d->name[0] ? "\"" : "", cod[0] ? "  " : "", cod, rssi);
    fflush(stdout);
    app_output_unlock();
}

static void handle_bredr_packet(const bredr_event_t *event,
                                const bredr_connection_snapshot_t *connection,
                                void *user)
{
    (void)user;

    if (g_opts.view == APP_OUTPUT_MODE_DEVICES)
    {
        atomic_fetch_add(&g_packet_count, 1ul);
        return;
    }

    app_output_lock();
    unsigned long packet_no = atomic_fetch_add(&g_packet_count, 1ul) + 1ul;
    if (g_opts.view == APP_OUTPUT_MODE_SUMMARY)
    {
        app_summary_view_print_bredr(packet_no, event, connection);
    }
    else
    {
        print_rx_info(packet_no, &event->meta, "BR/EDR");
        bredr_print_packet_details(&event->frame, connection, &event->meta);
        fputs(PACKET_RULE, stdout);
    }
    fflush(stdout);
    app_output_unlock();
}

/* -------------------------------------------------------------------------
 * Device, window and tune resolution
 * -------------------------------------------------------------------------*/

/* Bare `-d` lists devices, `-d <n>|<type>|<type>:<id>` selects one, and no
 * `-d` picks the default device (so the session always opens hardware that
 * is present). Returns 0 to continue, 1 when the mode is done (listing
 * printed), -1 on error. */
static int resolve_device(const cli_mode_t *mode, const char *prog,
                          app_device_spec_t *out)
{
    if (g_opts.list_devices && !g_opts.device_spec)
        return app_print_available_devices(prog) == EXIT_SUCCESS ? 1 : -1;
    if (g_opts.device_spec)
    {
        if (app_resolve_device_arg(prog, g_opts.device_spec, out) != 0)
        {
            cli_print_usage(mode, prog);
            return -1;
        }
        return 0;
    }
    return app_pick_default_device(prog, out) == 0 ? 0 : -1;
}

/* Print every valid --channels count for @p dtype on @p ref's grid (the
 * same validity session_tune() enforces, so the list cannot drift). */
static void print_valid_counts(radio_device_type_t dtype,
                               session_protocol_ref_t ref)
{
    unsigned int counts[BREDR_SESSION_MAX_CHANNELS];
    size_t n = session_supported_counts(dtype, ref, counts,
                                        sizeof(counts) / sizeof(counts[0]));
    fprintf(stderr, "Valid options for %s:", session_device_type_name(dtype));
    for (size_t i = 0u; i < n; i++)
        fprintf(stderr, " %u", counts[i]);
    fprintf(stderr, "\n");
}

/* Report a session_validate_layout() failure. */
static void print_layout_error(session_layout_status_t rc,
                               radio_device_type_t dtype,
                               session_protocol_ref_t ref)
{
    const bool le = ref == SESSION_REF_BLE;
    const uint32_t per_channel_hz = le ? 2000000u : 1000000u;

    switch (rc)
    {
    case SESSION_LAYOUT_RATE_EXCEEDED:
    {
        uint32_t max_count = session_device_max_rate_hz(dtype) / per_channel_hz;
        fprintf(stderr, "Invalid --channels %u for %s (max %u %s): choose <= %u.\n",
                g_opts.channels, session_device_type_name(dtype), max_count,
                le ? "LE channels" : "channels", max_count);
        break;
    }
    case SESSION_LAYOUT_NO_LANE_SPLIT:
        fprintf(stderr, "Invalid --channels %u: not a supported width.\n",
                g_opts.channels);
        print_valid_counts(dtype, ref);
        break;
    case SESSION_LAYOUT_RATE_UNSUPPORTED:
        fprintf(stderr, "Invalid --channels %u: %s has no sample rate for that width.\n",
                g_opts.channels, session_device_type_name(dtype));
        print_valid_counts(dtype, ref);
        break;
    case SESSION_LAYOUT_BAD_RANGE:
    default:
        fprintf(stderr, "Invalid --channels %u (bottom %u): outside the %s band.\n",
                g_opts.channels, g_opts.bottom, le ? "LE" : "BR/EDR");
        break;
    }
}

/* Check the LE window (-b is an LE channel number) and map it to RF. */
static int resolve_le_window(cli_plan_t *plan)
{
    unsigned int rf = ble_rf_for_channel_number(g_opts.bottom);
    if (rf >= BLE_RF_CHANNEL_COUNT ||
        rf + g_opts.channels > BLE_RF_CHANNEL_COUNT)
    {
        fprintf(stderr,
                "Invalid window: LE ch%u with %u channel%s exceeds the LE band.\n",
                g_opts.bottom, g_opts.channels,
                g_opts.channels == 1u ? "" : "s");
        return -1;
    }
    plan->ref = SESSION_REF_BLE;
    plan->tune_bottom = rf;
    return 0;
}

/* Check the BR/EDR window (-b is the lowest BR/EDR channel). */
static int resolve_bredr_window(cli_plan_t *plan)
{
    /* "all" covers the whole band, so it always starts at 0. */
    if (g_opts.channels == BREDR_SESSION_MAX_CHANNELS && g_opts.bottom != 0u)
    {
        fprintf(stderr,
                "Invalid --bottom %u for --channels all: "
                "full-band capture always starts at 0.\n",
                g_opts.bottom);
        return -1;
    }
    unsigned int max_bottom = CLI_BREDR_MAX_CHANNEL + 1u - g_opts.channels;
    if (g_opts.bottom > max_bottom)
    {
        fprintf(stderr,
                "Invalid --bottom %u for --channels %u: out of BR/EDR band (0-%u).\n"
                "For %u channels, the highest bottom channel would be %u.\n",
                g_opts.bottom, g_opts.channels, CLI_BREDR_MAX_CHANNEL,
                g_opts.channels, max_bottom);
        return -1;
    }
    plan->ref = SESSION_REF_BREDR;
    plan->tune_bottom = g_opts.bottom;
    return 0;
}

/* Validate the -c/-b window for the selected device and fill the tune in
 * @p plan. Returns 0 or -1 (diagnostic printed). */
static int resolve_window(const cli_mode_t *mode, const char *prog,
                          cli_plan_t *plan)
{
    const radio_device_type_t dtype = plan->device.type;
    const bool le_window = mode_le_window(mode);

    if (g_opts.channels_invalid)
    {
        if (g_opts.channels_bad_arg)
            fprintf(stderr, "Invalid --channels value: %s\n",
                    g_opts.channels_bad_arg);
        else
            fprintf(stderr, "--channels requires a channel count.\n");
        print_valid_counts(dtype, le_window ? SESSION_REF_BLE : SESSION_REF_BREDR);
        cli_print_usage(mode, prog);
        return -1;
    }
    if (!g_opts.channels_explicit)
        g_opts.channels = le_window ? session_default_ble_count(dtype)
                                    : session_default_bredr_count(dtype);
    if ((le_window ? resolve_le_window(plan) : resolve_bredr_window(plan)) != 0)
        return -1;

    session_layout_status_t rc = session_validate_layout(
        dtype, le_window || mode_decodes_le(mode), !le_window, plan->ref,
        plan->tune_bottom, g_opts.channels);
    if (rc != SESSION_LAYOUT_OK)
    {
        print_layout_error(rc, dtype, plan->ref);
        return -1;
    }
    session_compute_tune(plan->ref, plan->tune_bottom, g_opts.channels,
                         &plan->lo_hz, &plan->rate_hz);
    return 0;
}

/* Parse argv and resolve everything up to (not including) the session.
 * Returns CLI_PARSE_OK to continue, otherwise how the mode should exit. */
static cli_parse_result_t cli_prepare(const cli_mode_t *mode, int argc,
                                      char *argv[], cli_plan_t *plan)
{
    const char *prog = argv[0];
    cli_parse_result_t pr;
    int rc;

    memset(plan, 0, sizeof(*plan));
    cli_opts_defaults(mode, &g_opts);
    pr = cli_parse_args(mode, argc, argv, &g_opts);
    if (pr != CLI_PARSE_OK)
        return pr;
    if (g_opts.list_hci)
        return app_print_hci_adapters() == EXIT_SUCCESS ? CLI_PARSE_EXIT_OK
                                                        : CLI_PARSE_EXIT_FAIL;

    rc = resolve_device(mode, prog, &plan->device);
    if (rc != 0)
        return rc > 0 ? CLI_PARSE_EXIT_OK : CLI_PARSE_EXIT_FAIL;
    if (resolve_window(mode, prog, plan) != 0)
        return CLI_PARSE_EXIT_FAIL;

    plan->is_file = plan->device.type == RADIO_DEVICE_FILE;
    if (g_opts.exhaustive && !plan->is_file)
    {
        fprintf(stderr, "--exhaustive is only meaningful with file replay input (-d file:...).\n");
        return CLI_PARSE_EXIT_FAIL;
    }
    if (plan->is_file &&
        file_radio_check_compatible(plan->device.id, plan->rate_hz,
                                    &plan->file_rate_hz,
                                    &plan->file_center_hz) != 0)
        return CLI_PARSE_EXIT_FAIL;
    if (app_resolve_gain_spec(prog, plan->device.type, g_opts.gain_raw,
                              &plan->gain) != 0)
        return CLI_PARSE_EXIT_FAIL;
    if ((g_opts.probe_names || g_opts.probe_extended || g_opts.probe_discoverable) &&
        session_device_owns_hci(plan->device.type, plan->device.id, g_opts.hci_dev))
    {
        fprintf(stderr,
                "hci%d is the %s receiver's own Bluetooth controller, which the "
                "session takes over; pick another adapter with --hci (list: --hci).\n",
                g_opts.hci_dev, session_device_type_name(plan->device.type));
        return CLI_PARSE_EXIT_FAIL;
    }
    return CLI_PARSE_OK;
}

static int exit_status(cli_parse_result_t pr)
{
    return pr == CLI_PARSE_EXIT_OK ? EXIT_SUCCESS : EXIT_FAILURE;
}

/* -------------------------------------------------------------------------
 * Banner and summary
 * -------------------------------------------------------------------------*/

static const char *on_off(bool v)
{
    return v ? "on" : "off";
}

static const char *enabled_disabled(bool v)
{
    return v ? "enabled" : "disabled";
}

/* "<n> LE channels from chX (RF a-b)" or "<n> (a..b)", no newline. */
static void print_window(const cli_mode_t *mode, const cli_plan_t *plan)
{
    if (mode_le_window(mode))
        printf("%u LE channel%s from ch%u (RF %u-%u)", g_opts.channels,
               g_opts.channels == 1u ? "" : "s", g_opts.bottom,
               plan->tune_bottom, plan->tune_bottom + g_opts.channels - 1u);
    else
        printf("%u (%u..%u)", g_opts.channels, g_opts.bottom,
               g_opts.bottom + g_opts.channels - 1u);
}

static void print_lap_filter(const char *label)
{
    if (g_opts.lap_filter_enabled)
        printf("%s%06" PRIX32 "\n", label, g_opts.lap_filter);
    else
        printf("%s(none)\n", label);
}

/* LE window: its channel numbers, then the advertising ones among them. */
static void print_le_window_channels(const cli_plan_t *plan)
{
    const unsigned int end = plan->tune_bottom + g_opts.channels;
    bool any_adv = false;

    for (unsigned int rf = plan->tune_bottom; rf < end; rf++)
        printf(" %u", ble_channel_number_for_rf(rf));
    printf("\nAdvertising :");
    for (unsigned int rf = plan->tune_bottom; rf < end; rf++)
    {
        if (ble_rf_is_advertising(rf))
        {
            printf(" %u", ble_channel_number_for_rf(rf));
            any_adv = true;
        }
    }
    printf("%s\n", any_adv ? "" : " (none in window)");
}

/* LE channels the hybrid session fans out over the BR/EDR span. */
static unsigned int le_fanout_count(const cli_plan_t *plan)
{
    unsigned int count = 0u;
    for (unsigned int rf = 0u; rf < BLE_RF_CHANNEL_COUNT; rf++)
        if (ble_rf_in_capture_span(rf, plan->lo_hz, plan->rate_hz))
            count++;
    return count;
}

static void print_replay_banner(const cli_plan_t *plan)
{
    printf("Replay      : %s, single pass, %u Hz",
           g_opts.exhaustive ? "exhaustive" : "realtime", plan->file_rate_hz);
    if (plan->file_center_hz != 0u)
        printf(", capture LO %llu Hz", (unsigned long long)plan->file_center_hz);
    else
        printf(" (capture LO unknown: no auxi/filename tag)");
    printf("\n");
    if (plan->file_center_hz != 0u && plan->file_center_hz != plan->lo_hz)
        printf("Warning     : tuned LO %.1f MHz differs from capture LO %.3f MHz\n",
               (double)plan->lo_hz / 1e6, (double)plan->file_center_hz / 1e6);
}

static void print_banner(const cli_mode_t *mode, const cli_plan_t *plan)
{
    printf("%s\n", mode->title);
    for (size_t i = 0u; mode->title[i] != '\0'; i++)
        putchar('=');
    printf("\n");
    if (mode_le_window(mode))
    {
        printf("Window      : ");
        print_window(mode, plan);
        printf(":");
        print_le_window_channels(plan);
    }
    else
    {
        printf("Channels    : ");
        print_window(mode, plan);
        printf("\n");
        if (mode_decodes_le(mode))
            printf("LE fan-out  : up to %u LE channels in window\n",
                   le_fanout_count(plan));
    }
    printf("View mode   : %s\n", cli_view_name(g_opts.view));
    if (mode->features & CLI_F_LAP)
        print_lap_filter("LAP filter  : ");
    if (mode_decodes_le(mode))
    {
        printf("Enforce CRC : %s\n", on_off(g_opts.enforce_crc));
        print_le_phys(mode);
    }
    if (mode_decodes_bredr(mode))
    {
        printf("AC errors   : %u\n", g_opts.ac_errors);
        if (g_opts.probe_names || g_opts.probe_extended || g_opts.probe_discoverable)
        {
            char what[96] = "";
            if (g_opts.probe_names)
                snprintf(what, sizeof(what), "names");
            if (g_opts.probe_extended)
                snprintf(what + strlen(what), sizeof(what) - strlen(what), "%sextended info",
                         what[0] ? " + " : "");
            if (g_opts.probe_discoverable)
                snprintf(what + strlen(what), sizeof(what) - strlen(what),
                         "%sdiscoverable (every %u s, %s)", what[0] ? " + " : "",
                         g_opts.discover_interval_s,
                         g_opts.page_discoverable && (g_opts.probe_names ||
                                                         g_opts.probe_extended)
                             ? "probed too" : "inquiry only");
            printf("Probing     : %s (hci%d)\n", what, g_opts.hci_dev);
        }
        else
            printf("Probing     : off\n");
    }
    printf("Device      : %s:%s\n",
           session_device_type_name(plan->device.type), plan->device.id);
    app_print_gain_summary(plan->device.type, &plan->gain);
    if (plan->device.type == RADIO_DEVICE_BIRRIA)
        printf("Takeover    : the dongle's Wi-Fi/Bluetooth pause until exit "
               "(may ask for an admin password)\n");
    if (plan->is_file)
        print_replay_banner(plan);
    printf("Debug       : %s\n", enabled_disabled(g_opts.debug));
    printf("Press Ctrl+C to stop.\n\n");
}


static void print_debug_summary(session_t *session, bool want_ble,
                                bool want_bredr)
{
    session_drop_breakdown_t drops;
    unsigned long ble_dropped = 0ul, bredr_dropped = 0ul;

    printf("\n=== Debug Summary ===\n");
    session_dropped_blocks_breakdown(session, &drops);
    app_print_drop_breakdown(&drops);
    if (want_ble)
    {
        unsigned long emitted = 0ul, confirmed = 0ul;
        session_ble_frame_counts(session, &emitted, &confirmed);
        printf("  BLE frames emitted   : %lu\n", emitted);
        printf("  BLE frames confirmed : %lu\n", confirmed);
        ble_registry_stats_t st;
        session_ble_discovery_stats(session, &st);
        printf("  BLE connection discovery:\n");
        printf("    junk gated          : %lu   (noise-like preamble/AA, unknown AA)\n",
               st.junk_gated);
        printf("    new AAs seen        : %lu   (first-sight table inserts; mostly junk)\n",
               st.pending_inserts);
        printf("    AAs forgotten       : %lu   (evicted before a second sighting)\n",
               st.pending_evictions);
        printf("    promoted            : %lu\n", st.promoted);
        printf("    confirmed (2 pkts)  : %lu\n", st.confirmed_vote);
        printf("    confirmed (CONNECT) : %lu\n", st.confirmed_seed);
        printf("    AA bit-error merges : %lu   (frames folded into their link)\n",
               st.ghost_aa_merged);
        printf("    shadow frames       : %lu   (bit-error copies of a link, dropped)\n",
               st.shadow_rejected);
        printf("    shadow links removed: %lu\n", st.shadow_removed);
        printf("    busy AAs deferred   : %lu   (2 agreeing packets refused, %lu later confirmed by a 3rd)\n",
               st.busy_deferred, st.confirmed_busy);
        if (st.confirmed_busy)
            printf("    busy confirm delay  : mean %.3f s / %.1f frames, max %.3f s\n",
                   st.busy_delay_sum_s / (double)st.confirmed_busy,
                   (double)st.busy_delay_frames / (double)st.confirmed_busy,
                   st.busy_delay_max_s);
        if (st.confirm_latency_n)
            printf("    time to confirm     : mean %.2f s, max %.2f s\n",
                   st.confirm_latency_sum_s / (double)st.confirm_latency_n,
                   st.confirm_latency_max_s);
    }
    if (want_bredr)
    {
        unsigned long hop_jobs = 0;
        double hop_ms = 0.0;
        printf("  BR/EDR frames emitted: %lu\n", session_bredr_frame_count(session));
        session_bredr_hop_stats(session, &hop_jobs, &hop_ms);
        printf("  BR/EDR hop windows   : %lu solved, %.0f ms CPU (%.1f ms each)\n",
               hop_jobs, hop_ms, hop_jobs ? hop_ms / (double)hop_jobs : 0.0);
    }
    session_collector_dropped(session, want_ble ? &ble_dropped : NULL,
                              want_bredr ? &bredr_dropped : NULL);
    if (want_ble)
        printf("  BLE collector drops  : %lu\n", ble_dropped);
    if (want_bredr)
        printf("  BR/EDR collector drops: %lu\n", bredr_dropped);
}

static void print_session_summary(const cli_mode_t *mode,
                                  const cli_plan_t *plan, session_t *session)
{
    printf("\n\n=== Session Summary ===\n");
    printf("  Output mode    : %s\n", cli_view_name(g_opts.view));
    printf(mode_le_window(mode) ? "  Window         : " : "  Channels       : ");
    print_window(mode, plan);
    printf("\n");
    if (mode->features & CLI_F_LAP)
        print_lap_filter("  LAP filter     : ");
    if (mode_decodes_le(mode))
        printf("  Enforce CRC    : %s\n", on_off(g_opts.enforce_crc));
    printf("  Total packets  : %lu\n", atomic_load(&g_packet_count));
    printf("  Debug mode     : %s\n", enabled_disabled(g_opts.debug));
    if (g_opts.debug)
        print_debug_summary(session, mode_decodes_le(mode),
                            mode_decodes_bredr(mode));
}

/* -------------------------------------------------------------------------
 * Decode modes
 * -------------------------------------------------------------------------*/

/* --export-devices: the device list as the session ended, taken in
 * teardown (session_run() frees the registries before it returns). */
static device_record_t *g_export_recs;
static size_t g_export_count;

static void export_snapshot(const session_t *session, void *user)
{
    (void)user;
    free(g_export_recs);
    g_export_recs = device_records_snapshot(session, &g_export_count);
}

static void export_devices(const char *path)
{
    device_export_format_t fmt = device_export_format_for_path(path);
    char err[512];
    size_t n = g_export_count;
    if (device_export_to_path(path, fmt, g_export_recs, n, supertooth_get_version(),
                              err, sizeof(err)) == 0)
        printf("Exported %zu device%s to %s (%s)\n", n, n == 1u ? "" : "s", path,
               fmt == DEVICE_EXPORT_JSON ? "JSON" : "CSV");
    else
        fprintf(stderr, "Device export failed: %s\n", err);
    free(g_export_recs);
    g_export_recs = NULL;
    g_export_count = 0u;
}

/* Open, run and tear down the session for a resolved plan. */
static int run_decode_session(const cli_mode_t *mode, const cli_plan_t *plan)
{
    const session_config_t config = {
        .device_type     = plan->device.type,
        .device_id       = plan->device.id,
        .debug           = g_opts.debug,
        .gain            = plan->gain,
        .file_exhaustive = g_opts.exhaustive,
        .pfb_workers     = g_opts.pfb_threads,
    };
    session_t *session = calloc(1, sizeof(*session));
    app_device_view_t *device_view = NULL;
    int result = -1;

    if (!session || session_init(session, &config) != 0)
    {
        fprintf(stderr, "Failed to initialize session.\n");
        free(session);
        return EXIT_FAILURE;
    }
    /* Ctrl+C / SIGTERM stop the capture loop once the session exists. */
    app_install_sigint_handler(session);
    if (g_opts.export_devices)
        session_set_teardown_cb(session, export_snapshot, NULL);

    if (mode_decodes_bredr(mode))
    {
        const session_bredr_config_t bredr_cfg = {
            .max_ac_errors      = (uint8_t)g_opts.ac_errors,
            .lap_filter_enabled = g_opts.lap_filter_enabled,
            .lap_filter         = g_opts.lap_filter,
        };
        session_enable_bredr(session, &bredr_cfg, handle_bredr_packet, NULL);
        session_set_bredr_full_clock_solving(session, g_opts.full_clock_solving);
        const unsigned int probes =
            (g_opts.probe_names ? SESSION_PROBE_NAMES : 0u) |
            (g_opts.probe_extended ? SESSION_PROBE_EXTENDED : 0u) |
            (g_opts.probe_discoverable ? SESSION_PROBE_DISCOVERABLE : 0u) |
            (g_opts.page_discoverable ? SESSION_PROBE_DISCOVERABLE_PAGE : 0u);
        if (g_opts.page_discoverable &&
            !(g_opts.probe_discoverable && (g_opts.probe_names || g_opts.probe_extended)))
            fprintf(stderr, "Warning: --page-discoverable needs --probe-discoverable "
                            "on and --probe-names or --probe-extended-info on; "
                            "ignored\n");
        if (probes)
        {
            session_set_bredr_discover_interval(session, g_opts.discover_interval_s);
            session_set_bredr_remote_info_cb(session, handle_remote_info, NULL);
            session_set_bredr_discovered_cb(session, handle_discovered, NULL);
            /* Extended info may show a polkit prompt (pkexec) before
             * capture starts. */
            char msg[320];
            fflush(stdout);
            int rc = session_enable_bredr_active_info(session, g_opts.hci_dev,
                                                      probes, msg, sizeof(msg));
            if (rc == 0)
                printf("Probing     : %s\n\n", msg);
            else if (rc > 0)
                fprintf(stderr, "Warning: extended info disabled, other probes "
                                "go on: %s\n\n", msg);
            else
                fprintf(stderr, "Warning: probing disabled: %s\n\n", msg);
        }
    }
    if (mode_decodes_le(mode))
    {
        const session_ble_config_t ble_cfg = {
            .enforce_crc = g_opts.enforce_crc ? 1u : 0u,
            .phys = g_opts.le_phys,
        };
        session_enable_ble(session, &ble_cfg, handle_ble_packet, NULL);
    }

    if (session_tune(session, plan->ref, plan->tune_bottom, g_opts.channels) != 0)
    {
        fprintf(stderr, "Failed to tune session.\n");
    }
    else
    {
        if (g_opts.view == APP_OUTPUT_MODE_SUMMARY)
            app_summary_view_print_header(mode_decodes_bredr(mode) &&
                                          !mode_decodes_le(mode));
        else if (g_opts.view == APP_OUTPUT_MODE_DEVICES)
            device_view = app_device_view_start(
                session, mode_decodes_bredr(mode) && !mode_decodes_le(mode));

        result = session_run(session);

        app_device_view_stop(device_view);
        if (result != 0)
            fprintf(stderr, "%s receiver failed.\n", mode->title);
        print_session_summary(mode, plan, session);
        if (g_opts.export_devices)
            export_devices(g_opts.export_devices);
    }

    /* Detach the signal handler before the session goes away. */
    app_install_sigint_handler(NULL);
    session_destroy(session);
    free(session);
    return result == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}

static int decode_main(const cli_mode_t *mode, int argc, char *argv[])
{
    cli_plan_t plan;
    cli_parse_result_t pr = cli_prepare(mode, argc, argv, &plan);
    if (pr != CLI_PARSE_OK)
        return exit_status(pr);
    print_banner(mode, &plan);
    return run_decode_session(mode, &plan);
}

int ble_main(int argc, char *argv[])
{
    argv[0] = (char *)"supertooth le";
    return decode_main(&s_mode_le, argc, argv);
}

int bredr_main(int argc, char *argv[])
{
    argv[0] = (char *)"supertooth bredr";
    return decode_main(&s_mode_bredr, argc, argv);
}

int hybrid_main(int argc, char *argv[])
{
    argv[0] = (char *)"supertooth hybrid";
    return decode_main(&s_mode_hybrid, argc, argv);
}

/* -------------------------------------------------------------------------
 * Devices mode
 * -------------------------------------------------------------------------*/

/* `supertooth devices` lists radios, mirroring bare `-d` in the capture
 * modes; `-d <selection>` (also `--devices` / `--device`) resolves one
 * device the same way the capture modes do and prints just that one. */
static void devices_print_usage(const char *argv0)
{
    fprintf(stderr, "Usage: %s [options]\n", argv0);
    fprintf(stderr, "\nDevice Options:\n");
    fprintf(stderr, "  %-30s List available devices, or show one by number, type, or <type>:<id>\n",
            "-d, --devices <selection>");
    fprintf(stderr, "\nOther Options:\n");
    fprintf(stderr, "  %-30s Print version and exit\n", "-V, --version");
    fprintf(stderr, "  %-30s Print this help and exit\n", "-h, --help");
}

int devices_main(int argc, char *argv[])
{
    static const struct option long_opts[] = {
        {"devices", optional_argument, NULL, 'd'},
        {"device", optional_argument, NULL, 'd'},
        {"version", no_argument, NULL, 'V'},
        {"help", no_argument, NULL, 'h'},
        {0, 0, 0, 0}
    };
    const char *device_spec = NULL;
    app_device_spec_t spec;
    int opt;

    argv[0] = (char *)"supertooth devices";
    while ((opt = getopt_long(argc, argv, "d::Vh", long_opts, NULL)) != -1)
    {
        switch (opt)
        {
        case 'd':
            device_spec = optarg;
            if (!device_spec && optind < argc && argv[optind][0] != '-')
                device_spec = argv[optind++];
            break;
        case 'V':
            printf("supertooth devices %s\n", supertooth_get_version());
            return EXIT_SUCCESS;
        case 'h':
            devices_print_usage(argv[0]);
            return EXIT_SUCCESS;
        default:
            devices_print_usage(argv[0]);
            return EXIT_FAILURE;
        }
    }
    if (optind != argc)
    {
        devices_print_usage(argv[0]);
        return EXIT_FAILURE;
    }

    if (!device_spec)
        return app_print_available_devices(argv[0]);
    if (app_resolve_device_arg(argv[0], device_spec, &spec) != 0)
        return EXIT_FAILURE;
    printf("%s:%s\n", radio_device_type_name(spec.type), spec.id);
    return EXIT_SUCCESS;
}

/* -------------------------------------------------------------------------
 * Record mode: raw IQ to a self-describing WAV in the current directory
 * -------------------------------------------------------------------------*/

static _Atomic unsigned int g_record_stop = 0u;
static sample_reader_t *g_record_reader = NULL;

static void record_handle_signal(int sig)
{
    (void)sig;
    atomic_store_explicit(&g_record_stop, 1u, memory_order_release);
    /* Wake the blocked pop so the loop sees the flag promptly. */
    sample_reader_signal(g_record_reader);
}

/* Open, configure and start the radio, then write blocks to @p writer
 * until Ctrl+C. Returns 0 on a clean stop. */
static int record_stream(const cli_plan_t *plan, sample_dispatcher_t *dispatcher,
                         sample_reader_t *reader, wav_writer_t *writer,
                         uint64_t *samples_written)
{
    const radio_stream_config_t rcfg = {
        .lo_freq_hz  = plan->lo_hz,
        .sample_rate = plan->rate_hz,
        .gain        = plan->gain,
    };
    radio_device_t *device = NULL;
    unsigned long blocks = 0ul;
    int result = -1;

    if (radio_open(&device, plan->device.type, plan->device.id, dispatcher,
                   g_opts.debug) != RADIO_SUCCESS)
    {
        fprintf(stderr, "record: cannot open radio\n");
        return -1;
    }
    if (radio_configure(device, &rcfg) != RADIO_SUCCESS)
    {
        fprintf(stderr, "record: radio configure failed\n");
        goto done;
    }
    if (radio_start_rx(device) != RADIO_SUCCESS)
    {
        fprintf(stderr, "record: radio start failed\n");
        goto done;
    }

    atomic_store_explicit(&g_record_stop, 0u, memory_order_release);
    g_record_reader = reader;
    signal(SIGINT, record_handle_signal);
    signal(SIGTERM, record_handle_signal);
    printf("Press Ctrl+C to stop.\n");
    fflush(stdout);

    result = 0;
    while (atomic_load_explicit(&g_record_stop, memory_order_acquire) == 0u)
    {
        const float complex *samples;
        unsigned int count;
        uint64_t base;

        /* Raw reader: next() hands out pool blocks directly (zero copy);
         * each call releases the previous block. */
        if (sample_reader_next(reader, &g_record_stop, &samples, &count,
                               &base) != 0)
            break;
        if (count == 0u)
            continue;
        if (wav_write_frames(writer, samples, count) != 0)
        {
            fprintf(stderr, "record: write failed\n");
            result = -1;
            break;
        }
        *samples_written += count;
        if (g_opts.debug && (++blocks % RECORD_DEBUG_EVERY_BLOCKS) == 0ul)
            fprintf(stderr, "[record] blocks=%lu samples=%llu\n", blocks,
                    (unsigned long long)*samples_written);
    }
    signal(SIGINT, SIG_DFL);
    signal(SIGTERM, SIG_DFL);
    g_record_reader = NULL;

done:
    radio_stop_rx(device);
    radio_close(device);
    return result;
}

static int record_run(const cli_plan_t *plan)
{
    sample_dispatcher_t *dispatcher = NULL;
    sample_reader_t reader;
    wav_writer_t writer;
    char name[256];
    char path[sizeof(name) + 2u];
    uint64_t samples_written = 0u;
    int result;

    if (wav_build_recording_filename(plan->lo_hz, plan->rate_hz, name,
                                     sizeof(name)) != 0)
    {
        fprintf(stderr, "record: cannot build filename\n");
        return EXIT_FAILURE;
    }
    snprintf(path, sizeof(path), "./%s", name);

    if (sample_dispatcher_create(&dispatcher) != 0)
    {
        fprintf(stderr, "record: dispatcher init failed\n");
        return EXIT_FAILURE;
    }
    if (sample_reader_init(&reader, dispatcher) != 0)
    {
        fprintf(stderr, "record: reader init failed\n");
        sample_dispatcher_free(&dispatcher);
        return EXIT_FAILURE;
    }
    if (wav_write_open(path, plan->rate_hz, WAV_SAMP_S16, plan->lo_hz,
                       &writer) != 0)
    {
        fprintf(stderr, "record: cannot create '%s'\n", path);
        sample_reader_destroy(&reader);
        sample_dispatcher_free(&dispatcher);
        return EXIT_FAILURE;
    }

    printf("Recording raw IQ (no decoding)\n");
    printf("  Output : %s\n", path);
    printf("  LO     : %u Hz\n", plan->lo_hz);
    printf("  Rate   : %u Hz (16-bit stereo WAV + auxi)\n", plan->rate_hz);

    result = record_stream(plan, dispatcher, &reader, &writer, &samples_written);
    if (wav_write_close(&writer) != 0)
    {
        fprintf(stderr, "record: finalize failed\n");
        result = -1;
    }
    sample_reader_destroy(&reader);
    sample_dispatcher_free(&dispatcher);

    if (result != 0)
    {
        /* Don't leave an empty capture behind when the radio never ran. */
        if (samples_written == 0u)
            remove(path);
        return EXIT_FAILURE;
    }

    struct stat st;
    printf("\n=== Record Summary ===\n");
    printf("  File    : %s\n", path);
    printf("  Samples : %llu (%.1f s @ %u Hz)\n",
           (unsigned long long)samples_written,
           (double)samples_written / (double)plan->rate_hz, plan->rate_hz);
    if (stat(path, &st) == 0)
        printf("  Size    : %lld bytes\n", (long long)st.st_size);
    return EXIT_SUCCESS;
}

int record_main(int argc, char *argv[])
{
    cli_plan_t plan;
    cli_parse_result_t pr;

    argv[0] = (char *)"supertooth record";
    pr = cli_prepare(&s_mode_record, argc, argv, &plan);
    if (pr != CLI_PARSE_OK)
        return exit_status(pr);
    if (plan.is_file)
    {
        fprintf(stderr, "record cannot be used with file replay input.\n");
        return EXIT_FAILURE;
    }
    return record_run(&plan);
}
