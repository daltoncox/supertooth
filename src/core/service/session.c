#include "session.h"
#if HAVE_BIRRIASDR
#include "birria_sysfs.h"
#endif
#include "flag_util.h"
#include "time_util.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "ble_codec.h"
#include "ble_channel_processor.h"
#include "bt_assigned_numbers.h"
#include "channelizer_bank.h"
#include "radio_common.h"
#include "collector.h"

/* Decoded events buffered per protocol between the channel workers and the
 * collector thread. */
#define SESSION_COLLECTOR_DEPTH 4096u

/* The channelizer's output dispatcher holds no blocks (drain probe). A
 * service that never initialised is idle. */
static bool session_service_idle(const channelizer_service_t *svc)
{
    const sample_dispatcher_t *out = channelizer_service_out(svc);
    return !out || sample_dispatcher_all_free(out);
}

static void session_signal_readers(session_t *session)
{
    if (!session) return;
    for (size_t w = 0u; w < session->ble_channel_count; w++)
        sample_reader_signal(&session->ble_channels[w].rx.reader);
    for (size_t w = 0u; w < session->bredr_channel_count; w++)
        sample_reader_signal(&session->bredr_channels[w].rx.reader);
    if (session->chan_svc_running)
        channelizer_service_signal(session->chan_svc);
}

/* Exhaustive replay solves hop windows inline, so results land at the same
 * packet on every run; live sessions keep the background thread. */
static bredr_hop_solver_t session_hop_solver_on(const session_t *session)
{
    return session->config.file_exhaustive ? BREDR_HOP_SOLVER_INLINE
                                            : BREDR_HOP_SOLVER_THREAD;
}

int session_init(session_t *session, const session_config_t *cfg)
{
    if (!session || !cfg) return -1;
    memset(session, 0, sizeof(*session));

    session->config = *cfg;

    session->torn_down = 0;
    atomic_store_explicit(&session->shutdown_requested, 0u, memory_order_release);

    session->dispatcher = NULL;
    if (sample_dispatcher_create(&session->dispatcher) != 0)
        return -1;
    session->chan_svc = NULL;
    session->chan_svc_running = 0;

    ble_registry_init(&session->ble_registry, NULL);
    bredr_registry_init(&session->bredr_registry, NULL);
    if (session->config.file_exhaustive)
        bredr_registry_set_hop_solver(&session->bredr_registry,
                                      session_hop_solver_on(session));

    /* Collector queues: drained by dedicated per-protocol threads spawned in
     * session_run(). Bounded at SESSION_COLLECTOR_DEPTH events;
     * overwrite-oldest on overflow keeps the newest packets (the ones the
     * tracker prefers). */
    if (collector_init(&session->ble_collector, sizeof(ble_event_t),
                       SESSION_COLLECTOR_DEPTH,
                       &session->shutdown_requested) != 0)
    {
        sample_dispatcher_free(&session->dispatcher);
        return -1;
    }
    if (collector_init(&session->bredr_collector, sizeof(bredr_event_t),
                       SESSION_COLLECTOR_DEPTH,
                       &session->shutdown_requested) != 0)
    {
        collector_destroy(&session->ble_collector);
        sample_dispatcher_free(&session->dispatcher);
        return -1;
    }

    return 0;
}

void session_enable_ble(session_t *session,
                        const session_ble_config_t *cfg,
                        session_ble_packet_fn cb, void *user)
{
    if (!session) return;
    ble_registry_set_enforce_crc(&session->ble_registry,
                                 cfg ? (int)cfg->enforce_crc : 0);
    session->ble_cb   = cb;
    session->ble_user = user;
    session->ble_enabled = 1;
    session->ble_phys = (cfg && cfg->phys) ? cfg->phys : LE_PHY_MASK_ALL;
}

void session_set_bredr_full_clock_solving(session_t *session, bool on)
{
    if (!session) return;
    bredr_registry_set_hop_solver(&session->bredr_registry,
                                  on ? session_hop_solver_on(session)
                                     : BREDR_HOP_SOLVER_OFF);
}

static uint32_t session_active_query(void *ctx, uint32_t lap, uint8_t uap,
                                     uint32_t want, hci_remote_info_t *info)
{
    /* Paging uses only LAP+UAP: the NAP is unknown and sent as 0. */
    hci_bdaddr_t addr = hci_bdaddr_make(lap, uap, 0u);
    return hci_backend_query((hci_backend_t *)ctx, &addr, want, info);
}

static void session_active_idle(void *ctx)
{
    hci_backend_keepalive((hci_backend_t *)ctx);
}

static void session_active_cancel(void *ctx)
{
    hci_backend_cancel((hci_backend_t *)ctx);
}

static void session_active_sink(void *ctx, uint32_t lap, uint8_t uap,
                                const bredr_remote_info_t *info)
{
    session_t *session = (session_t *)ctx;
    /* Refused when the link has moved to another UAP: stale, not shown. */
    if (bredr_registry_set_remote_info(&session->bredr_registry, lap, uap, info) == 0 &&
        session->remote_info_cb)
        session->remote_info_cb(lap, uap, info, session->remote_info_user);
}

static int session_nap_known(void *ctx, uint32_t lap, uint8_t uap)
{
    return bredr_registry_nap_known((bredr_registry_t *)ctx, lap, uap);
}

void session_set_bredr_remote_info_cb(session_t *session,
                                      session_bredr_remote_info_fn cb, void *user)
{
    if (!session)
        return;
    session->remote_info_cb = cb;
    session->remote_info_user = user;
}

void session_set_started_cb(session_t *session, session_started_fn cb,
                            void *user)
{
    if (!session)
        return;
    session->started_cb = cb;
    session->started_user = user;
}

void session_set_bredr_discovered_cb(session_t *session,
                                     session_bredr_discovered_fn cb, void *user)
{
    if (!session)
        return;
    session->discovered_cb = cb;
    session->discovered_user = user;
}

static bool session_lap_is_local(const session_t *session, uint32_t lap)
{
    for (size_t i = 0; i < session->local_lap_count; i++)
        if (session->local_laps[i] == lap)
            return true;
    return false;
}

/* Register this machine's adapters with the registry (UAP seeding, central
 * labels) and remember their LAPs so they are never probed. */
static void session_register_local_adapters(session_t *session)
{
    hci_adapter_t ads[HCI_MAX_ADAPTERS];
    bredr_local_adapter_t local[BREDR_REGISTRY_MAX_LOCAL];
    int n = hci_list_adapters(ads, HCI_MAX_ADAPTERS);
    size_t k = 0u;
    for (int i = 0; i < n && k < BREDR_REGISTRY_MAX_LOCAL; i++)
    {
        const hci_bdaddr_t *a = &ads[i].bdaddr;
        uint32_t lap = (uint32_t)a->b[0] | ((uint32_t)a->b[1] << 8) |
                       ((uint32_t)a->b[2] << 16);
        if (lap == 0u && a->b[3] == 0u)
            continue; /* no address yet */
        bredr_local_adapter_t *l = &local[k++];
        memset(l, 0, sizeof(*l));
        l->lap = lap;
        l->uap = a->b[3];
        l->nap = (uint16_t)(a->b[4] | (a->b[5] << 8));
        l->dev_id = ads[i].dev_id;
        if (ads[i].up)
            hci_read_local_name(ads[i].dev_id, l->name, sizeof(l->name));
        session->local_laps[session->local_lap_count++] = lap;
    }
    bredr_registry_set_local_adapters(&session->bredr_registry, local, k);
}

bool session_discover_interval_valid(unsigned int seconds)
{
    static const unsigned int allowed[] = SESSION_DISCOVER_INTERVALS;
    for (size_t i = 0; i < sizeof(allowed) / sizeof(allowed[0]); i++)
        if (allowed[i] == seconds)
            return true;
    return false;
}

void session_set_bredr_discover_interval(session_t *session, unsigned int seconds)
{
    if (session)
        session->discover_interval_s =
            session_discover_interval_valid(seconds) ? seconds : 0u;
}

static uint8_t session_active_discover(void *ctx, uint8_t length,
                                       int (*preempt)(void *), void *preempt_ctx,
                                       bredr_active_discover_result_fn on_result,
                                       void *result_ctx, int *preempted)
{
    hci_backend_t *b = (hci_backend_t *)ctx;
    const uint8_t st = hci_backend_inquiry(b, length, preempt, preempt_ctx, on_result,
                                           result_ctx, preempted);
    char note[320];
    if (hci_backend_take_inquiry_note(b, note, sizeof(note)))
        fprintf(stderr, "[active] %s\n", note);
    return st;
}

/* An inquiry response: into the registry; queue it for the probes unless
 * it is one of this machine's adapters. */
static int session_discover_sink(void *ctx, const hci_inquiry_result_t *r)
{
    session_t *session = (session_t *)ctx;
    bredr_discovered_t d;
    memset(&d, 0, sizeof(d));
    d.lap = (uint32_t)r->bdaddr.b[0] | ((uint32_t)r->bdaddr.b[1] << 8) |
            ((uint32_t)r->bdaddr.b[2] << 16);
    d.uap = r->bdaddr.b[3];
    d.nap = (uint16_t)(r->bdaddr.b[4] | (r->bdaddr.b[5] << 8));
    d.cod = r->cod;
    d.rssi = r->rssi;
    d.rssi_valid = r->rssi_valid;
    d.tx_power = r->tx_power;
    d.tx_power_valid = r->tx_power_valid;
    if (r->name_valid)
    {
        /* UTF-8-safe truncation to the registry's name size. */
        hci_remote_info_t tmp;
        memset(&tmp, 0, sizeof(tmp));
        memcpy(tmp.name, r->name, sizeof(tmp.name));
        bredr_remote_info_t ri;
        bredr_active_info_to_remote(&tmp, 0, 0u, &ri);
        snprintf(d.name, sizeof(d.name), "%s", ri.name);
        d.name_complete = r->name_complete;
    }
    if (bredr_registry_note_discovered(&session->bredr_registry, &d) == 1 &&
        session->discovered_cb)
        session->discovered_cb(&d, session->discovered_user);
    return !session_lap_is_local(session, d.lap);
}

static void session_active_log(void *ctx, const char *line)
{
    (void)ctx;
    fprintf(stderr, "[active] %s\n", line);
}

int session_enable_bredr_active_info(session_t *session, int hci_dev,
                                     unsigned int probes, char *msg,
                                     size_t msg_len)
{
    if (msg && msg_len)
        msg[0] = '\0';
    probes &= SESSION_PROBE_NAMES | SESSION_PROBE_EXTENDED | SESSION_PROBE_DISCOVERABLE |
              SESSION_PROBE_DISCOVERABLE_PAGE;
    if (!session || session->active_info ||
        (probes & ~SESSION_PROBE_DISCOVERABLE_PAGE) == 0u)
        return -1;
    const uint32_t wanted = ((probes & SESSION_PROBE_NAMES) ? HCI_INFO_NAME : 0u) |
                            ((probes & SESSION_PROBE_EXTENDED) ? HCI_INFO_PRIVILEGED_STEPS : 0u);
    const bool discover = (probes & SESSION_PROBE_DISCOVERABLE) != 0u;
    hci_backend_t *b = hci_backend_open(hci_dev, (probes & SESSION_PROBE_EXTENDED) != 0u,
                                        msg, msg_len);
    if (!b)
        return -1;
    const uint32_t allowed = wanted & hci_backend_allowed_steps(b);
    if (allowed == 0u && !discover)
    {
        /* Extended info only, and no privileges for it. */
        hci_backend_close(b);
        return -1;
    }
    bredr_active_info_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.query = session_active_query;
    cfg.cancel = session_active_cancel;
    cfg.idle = session_active_idle;
    cfg.query_ctx = b;
    cfg.allowed_steps = allowed;
    cfg.sink = session_active_sink;
    cfg.sink_ctx = session;
    cfg.nap_known = session_nap_known;
    cfg.nap_known_ctx = &session->bredr_registry;
    if (discover)
    {
        cfg.discover = session_active_discover;
        cfg.discover_sink = session_discover_sink;
        cfg.discover_sink_ctx = session;
        cfg.discover_interval_ms =
            1000.0 * (session->discover_interval_s ? session->discover_interval_s
                                                   : SESSION_DISCOVER_INTERVAL_DEFAULT_S);
        cfg.discover_length = HCI_INQUIRY_DEFAULT_LENGTH;
        /* Paging found devices off: no step that pages them. */
        if (!(probes & SESSION_PROBE_DISCOVERABLE_PAGE))
        {
            cfg.discovered_exclude_steps = HCI_INFO_ALL | HCI_INFO_ROLE_SWITCH;
            session->protect_discoverable = 1;
        }
    }
    if (session->config.debug)
        cfg.log = session_active_log;
    session->active_info = bredr_active_info_create(&cfg);
    if (!session->active_info)
    {
        hci_backend_close(b);
        if (msg && msg_len)
            snprintf(msg, msg_len, "active info: cannot start worker thread");
        return -1;
    }
    session->hci_backend = b;
    return allowed == wanted ? 0 : 1;
}

void session_enable_bredr(session_t *session,
                           const session_bredr_config_t *cfg,
                           session_bredr_packet_fn cb, void *user)
{
    if (!session) return;
    if (cfg) session->bredr_cfg = *cfg;
    session->bredr_cb   = cb;
    session->bredr_user = user;
    session->bredr_enabled = 1;
    session->local_lap_count = 0u;
    session_register_local_adapters(session);
}

/* Shared layout core behind session_tune() and session_validate_layout()
 * so validation can never drift from tuning. Computes the LO/rate first
 * (band, range and ref checks), then checks the rate against the lane
 * planner and the device ceiling. */

/* Narrowest sample rate any session runs at (a 2 MHz window is
 * oversampled to keep the channelizer's even-bin plan). */
#define SESSION_MIN_RATE_MHZ 4u

/* LO + rate math with band/range/ref checks. rate_mhz is unclamped;
 * session_layout_tune() applies the minimum-rate floor. */
static session_layout_status_t session_layout_rate(
    session_protocol_ref_t ref,
    unsigned int bottom_channel,
    unsigned int channel_count,
    int ble_enabled, int bredr_enabled,
    double *lo_mhz, unsigned int *rate_mhz)
{
    if (channel_count == 0u)
        return SESSION_LAYOUT_BAD_RANGE;

    /* Hybrid sessions (BLE + BR/EDR) run a single shared 1 MHz channelizer
     * anchored to the BR/EDR grid: BLE workers are fed center-bin slices of
     * the same bank, so a BLE-grid tune has no meaning anymore. BLE-only
     * sessions keep SESSION_REF_BLE. Fail loudly so stale callers (e.g. an
     * old --tune-ref ble invocation) cannot silently mis-tune. */
    if (ble_enabled && bredr_enabled && ref != SESSION_REF_BREDR)
        return SESSION_LAYOUT_BAD_RANGE;

    if (ref == SESSION_REF_BLE)
    {
        if (channel_count > BLE_RF_CHANNEL_COUNT ||
            bottom_channel + channel_count > BLE_RF_CHANNEL_COUNT)
            return SESSION_LAYOUT_BAD_RANGE;
        *lo_mhz =
            2401.0 + 2.0 * (double)bottom_channel + (double)channel_count;
        /* BLE channels are 2 MHz apart, so an N-channel BLE window needs a
         * 2*N MHz span; the LO is already a whole-MHz frequency. */
        *rate_mhz = 2u * channel_count;
    }
    else
    {
        if (channel_count > BREDR_SESSION_MAX_CHANNELS ||
            bottom_channel + channel_count > BREDR_SESSION_MAX_CHANNELS)
            return SESSION_LAYOUT_BAD_RANGE;
        /* "all" mode: c == 79 always means the full 0..78 band. It needs an
         * 80 Msps input with the LO on the exact band centre (2441 MHz, on
         * the 1 MHz raster, so no half-channel grid premix), not a 79 MHz
         * window. Any nonzero bottom with 79 channels is out of band. */
        if (channel_count == BREDR_SESSION_MAX_CHANNELS)
        {
            if (bottom_channel != 0u)
                return SESSION_LAYOUT_BAD_RANGE;
            *lo_mhz   = 2441.0;
            *rate_mhz = 80u;
            return SESSION_LAYOUT_OK;
        }
        *lo_mhz   = 2402.0 + (double)bottom_channel +
                    ((double)channel_count - 1.0) / 2.0;
        *rate_mhz = channel_count;
    }
    return SESSION_LAYOUT_OK;
}

/* Lane-split + device-ceiling checks for a (possibly clamped) rate. */
static session_layout_status_t session_layout_check(
    radio_device_type_t device_type,
    session_protocol_ref_t ref,
    unsigned int sample_rate_hz)
{
    /* Reject capture windows no stage can channelize (e.g. counts with no
     * even <=20 MHz lane split: 22, 26, 30, ...). The lane planner encodes
     * the supported set; the grid here mirrors the service that
     * session_create_channels will build (2 MHz desired for BLE-only). */
    uint32_t grid = (ref == SESSION_REF_BLE)
        ? CHANNELIZER_BANK_GRID_BLE_HZ
        : CHANNELIZER_BANK_GRID_BR_EDR_HZ;
    if (!channelizer_service_valid_sample_rate(sample_rate_hz, grid))
        return SESSION_LAYOUT_NO_LANE_SPLIT;

    /* Reject capture windows the selected device cannot sustain. The generic
     * ceiling covers file replay up to 80 Msps; live radios report their own
     * (HackRF stays at 20 Msps). */
    if (sample_rate_hz > session_device_max_rate_hz(device_type))
        return SESSION_LAYOUT_RATE_EXCEEDED;
    /* Radios with a fixed rate set (BirriaSDR: 10/20/40/80 Msps) only take
     * windows whose span is exactly one of them. */
    if (!radio_rate_supported(device_type, sample_rate_hz))
        return SESSION_LAYOUT_RATE_UNSUPPORTED;
    return SESSION_LAYOUT_OK;
}

/* Range-checked LO + rate (with the minimum-rate floor) for a window. */
static session_layout_status_t session_layout_tune(
    session_protocol_ref_t ref, unsigned int bottom_channel,
    unsigned int channel_count, int ble_enabled, int bredr_enabled,
    uint32_t *lo_hz, uint32_t *rate_hz)
{
    double lo_mhz;
    unsigned int rate_mhz;
    session_layout_status_t st =
        session_layout_rate(ref, bottom_channel, channel_count, ble_enabled,
                            bredr_enabled, &lo_mhz, &rate_mhz);
    if (st != SESSION_LAYOUT_OK)
        return st;
    if (rate_mhz < SESSION_MIN_RATE_MHZ)
        rate_mhz = SESSION_MIN_RATE_MHZ;
    *lo_hz   = (uint32_t)((uint64_t)(lo_mhz * 1e6));
    *rate_hz = rate_mhz * 1000000u;
    return SESSION_LAYOUT_OK;
}

session_layout_status_t session_compute_tune(session_protocol_ref_t ref,
                                             unsigned int bottom_channel,
                                             unsigned int channel_count,
                                             uint32_t *lo_hz,
                                             uint32_t *rate_hz)
{
    if (!lo_hz || !rate_hz)
        return SESSION_LAYOUT_BAD_RANGE;
    return session_layout_tune(ref, bottom_channel, channel_count,
                               ref == SESSION_REF_BLE, ref == SESSION_REF_BREDR,
                               lo_hz, rate_hz);
}

int session_tune(session_t *session,
                 session_protocol_ref_t ref,
                 unsigned int bottom_channel,
                 unsigned int channel_count)
{
    if (!session)
        return -1;
    if (session_layout_tune(ref, bottom_channel, channel_count,
                            session->ble_enabled, session->bredr_enabled,
                            &session->lo_frequency_hz,
                            &session->sample_rate_hz) != SESSION_LAYOUT_OK)
        return -1;
    if (session_layout_check(session->config.device_type, ref,
                             session->sample_rate_hz) != SESSION_LAYOUT_OK)
        return -1;
    return 0;
}

session_layout_status_t session_validate_layout(
    radio_device_type_t device_type,
    int ble_enabled, int bredr_enabled,
    session_protocol_ref_t ref,
    unsigned int bottom_channel,
    unsigned int channel_count)
{
    uint32_t lo_hz, rate_hz;
    session_layout_status_t st =
        session_layout_tune(ref, bottom_channel, channel_count, ble_enabled,
                            bredr_enabled, &lo_hz, &rate_hz);
    if (st != SESSION_LAYOUT_OK)
        return st;
    return session_layout_check(device_type, ref, rate_hz);
}

size_t session_supported_counts(radio_device_type_t device_type,
                                session_protocol_ref_t ref,
                                unsigned int *out, size_t max)
{
    const int le = (ref == SESSION_REF_BLE);
    const unsigned int lo = le ? 1u : 2u;
    const unsigned int hi = le ? BLE_SESSION_MAX_CHANNELS : BREDR_SESSION_MAX_CHANNELS;
    size_t n = 0u;

    for (unsigned int c = lo; c <= hi && n < max; c++)
    {
        /* BR/EDR windows are even counts plus 79 ("all"); odd counts can
         * pass the rate check via the minimum-rate floor but are never
         * offered. */
        if (!le && (c & 1u) && c != BREDR_SESSION_MAX_CHANNELS)
            continue;
        if (session_validate_layout(device_type, le, !le, ref, 0u, c) ==
            SESSION_LAYOUT_OK)
            out[n++] = c;
    }
    return n;
}

bool session_device_owns_hci(radio_device_type_t device_type,
                             const char *device_id, int hci_dev)
{
#if HAVE_BIRRIASDR && defined(__linux__)
    if (device_type == RADIO_DEVICE_BIRRIA && device_id)
        return birria_port_owns_hci(NULL, device_id, hci_dev);
#else
    (void)device_type;
    (void)device_id;
    (void)hci_dev;
#endif
    return false;
}

unsigned int session_snap_bredr_count(unsigned int count)
{
    return channelizer_service_snap_bredr_count(count);
}

unsigned int session_default_bredr_count(radio_device_type_t device_type)
{
    uint32_t max_rate_hz = session_device_max_rate_hz(device_type);

    if (max_rate_hz < 1000000u)
        return 2u;
    unsigned int count = channelizer_service_snap_bredr_count(max_rate_hz / 1000000u);
    /* Radios with a fixed rate set (BirriaSDR) need a width that lands on
     * one of their rates: step down to the next valid one. */
    while (count > 2u &&
           session_validate_layout(device_type, 0, 1, SESSION_REF_BREDR,
                                   0u, count) != SESSION_LAYOUT_OK)
        count = channelizer_service_snap_bredr_count(count - 1u);
    return count;
}

/* Default LE window for a device: as many 2 MHz RF channels as the radio
 * can sustain (HackRF -> 10, bladeRF -> 40 via 8-bit oversample, 80 Msps
 * file replay -> 40), snapped down until the lane planner accepts the
 * span. */
unsigned int session_default_ble_count(radio_device_type_t device_type)
{
    uint32_t max_rate_hz = session_device_max_rate_hz(device_type);
    unsigned int count = max_rate_hz / 2000000u;

    if (count < 1u)
        count = 1u;
    if (count > BLE_SESSION_MAX_CHANNELS)
        count = BLE_SESSION_MAX_CHANNELS;
    while (count > 1u &&
           session_validate_layout(device_type, 1, 0, SESSION_REF_BLE,
                                   0u, count) != SESSION_LAYOUT_OK)
        count--;
    return count;
}

uint32_t session_device_max_rate_hz(radio_device_type_t device_type)
{
    uint32_t max_rate_hz = RADIO_MAX_SAMPLE_RATE_HZ;

    if (radio_get_max_sample_rate_for_type(device_type,
                                           &max_rate_hz) == RADIO_SUCCESS)
        return max_rate_hz;
    return RADIO_MAX_SAMPLE_RATE_HZ;
}

const char *session_device_type_name(radio_device_type_t device_type)
{
    return radio_device_type_name(device_type);
}

int session_get_default_device(radio_device_type_t *out_type,
                               char *out_id, size_t out_id_len)
{
    if (out_id && out_id_len == 0u)
        return -1;

    for (int t = 0; t < (int)RADIO_DEVICE_TYPE_COUNT; t++)
    {
        radio_device_type_t type = (radio_device_type_t)t;
        if (type == RADIO_DEVICE_FILE)
            continue;

        char **identifiers = NULL;
        size_t count = 0u;
        if (radio_list_devices(type, &identifiers, &count) != RADIO_SUCCESS)
            continue;
        if (count == 0u || !identifiers || !identifiers[0] ||
            identifiers[0][0] == '\0')
        {
            radio_free_device_list(&identifiers, count);
            continue;
        }

        if (out_type)
            *out_type = type;
        if (out_id)
            snprintf(out_id, out_id_len, "%s", identifiers[0]);
        radio_free_device_list(&identifiers, count);
        return RADIO_SUCCESS;
    }

    return RADIO_DEVICE_NOT_FOUND;
}

/* Build the channelizer service and one processor per channel. On failure
 * the caller tears everything down with session_destroy(). */
static int session_create_channels(session_t *session)
{
    int debug = session->config.debug;
    /* One service for every mode. BLE-only requests the 2 MHz grid (one bin
     * per BLE channel, stride 2); the service transparently falls back to
     * 1 MHz when 2 MHz would yield an odd bin count. Hybrid and BR/EDR
     * sessions share a single 1 MHz service (BLE fans out over the same
     * bins with stride 1). */
    int ble_only = session->ble_enabled && !session->bredr_enabled;
    uint32_t grid = ble_only ? CHANNELIZER_BANK_GRID_BLE_HZ
                             : CHANNELIZER_BANK_GRID_BR_EDR_HZ;

    channelizer_service_config_t svc_cfg;
    memset(&svc_cfg, 0, sizeof(svc_cfg));
    svc_cfg.sample_rate_hz = session->sample_rate_hz;
    svc_cfg.lo_hz          = session->lo_frequency_hz;
    svc_cfg.grid_hz        = grid;
    svc_cfg.debug          = debug;
    svc_cfg.workers        = session->config.pfb_workers;
    svc_cfg.exhaustive     = session->config.file_exhaustive;
    svc_cfg.shutdown       = &session->shutdown_requested;
    svc_cfg.ble_full_rate  = ble_only && (session->ble_phys & LE_PHY_MASK_2M);

    session->chan_svc = channelizer_service_create(session->dispatcher, &svc_cfg);
    if (!session->chan_svc)
    {
        if (debug)
            fprintf(stderr, "[session] channelizer service init failed\n");
        return -1;
    }

    /* BR/EDR processors: the service configures each reader in place
     * (lane dispatcher + channel view); init only wires demod/decoder. */
    if (session->bredr_enabled)
    {
        size_t n = channelizer_service_get_bredr_count(session->chan_svc);

        session->bredr_channel_count = 0u;
        session->bredr_channels = calloc(BREDR_SESSION_MAX_CHANNELS,
                                         sizeof(bredr_channel_processor_t));
        if (!session->bredr_channels)
            return -1;
        for (size_t i = 0u; i < n; i++)
        {
            bredr_channel_processor_t *proc =
                &session->bredr_channels[session->bredr_channel_count];
            uint16_t c = (uint16_t)channelizer_service_bredr_channel(session->chan_svc, i);
            if (channelizer_service_bredr_reader_init(session->chan_svc, i,
                                                      &proc->rx.reader) != 0)
                continue;
            if (bredr_channel_processor_init(proc, c, &session->bredr_cfg,
                                             &session->bredr_collector,
                                             session->config.debug) != 0)
            {
                sample_reader_destroy(&proc->rx.reader);
                continue;
            }
            proc->rx.source = (uint32_t)session->bredr_channel_count;
            session->bredr_channel_count++;
        }
        if (session->bredr_channel_count == 0u)
            return -1;

        /* AFH maps only report channels these processors can hear. */
        uint16_t seen[BREDR_SESSION_MAX_CHANNELS];
        for (size_t i = 0u; i < session->bredr_channel_count; i++)
            seen[i] = session->bredr_channels[i].rf_channel_index;
        bredr_registry_set_visible_channels(&session->bredr_registry, seen,
                                            session->bredr_channel_count);
    }

    /* BLE processors from configured readers (shared 1 MHz lanes in
     * hybrid mode, dedicated 2 MHz lanes when BLE-only). */
    if (session->ble_enabled)
    {
        size_t n = channelizer_service_get_ble_count(session->chan_svc);

        session->ble_channel_count = 0u;
        session->ble_channels = calloc(BLE_RF_CHANNEL_COUNT,
                                       sizeof(ble_channel_processor_t));
        if (!session->ble_channels)
            return -1;
        for (size_t i = 0u; i < n; i++)
        {
            ble_channel_processor_t *proc =
                &session->ble_channels[session->ble_channel_count];
            uint16_t rf = (uint16_t)channelizer_service_ble_rf(session->chan_svc, i);
            if (channelizer_service_ble_reader_init(session->chan_svc, i,
                                                    &proc->rx.reader) != 0)
                continue;
            if (ble_channel_processor_init(proc, rf, &session->ble_collector,
                                           session->config.debug,
                                           session->ble_phys) != 0)
            {
                sample_reader_destroy(&proc->rx.reader);
                continue;
            }
            proc->rx.source = (uint32_t)session->ble_channel_count;
            session->ble_channel_count++;
        }
        if (session->ble_channel_count == 0u)
            return -1;
    }

    if (session->ble_channel_count == 0u && session->bredr_channel_count == 0u)
        return -1;

    /* Exhaustive replay must decode identically on every run, so the
     * collectors hand events to the registries in block order rather than
     * in whatever order the channel threads finish them (live mode keeps
     * the unordered, lower-latency path). */
    if (session->config.file_exhaustive &&
        (collector_set_ordered(&session->bredr_collector,
                               session->bredr_channel_count) != 0 ||
         collector_set_ordered(&session->ble_collector,
                               session->ble_channel_count) != 0))
        return -1;
    if (debug)
    {
        fprintf(stderr,
                "[session] lo=%u Hz rate=%u Hz M=%u workers=%u grid=%u : "
                "%zu BLE + %zu BR/EDR processors\n",
                session->lo_frequency_hz, session->sample_rate_hz,
                channelizer_service_bins(session->chan_svc),
                channelizer_service_worker_count(session->chan_svc),
                channelizer_service_grid_hz(session->chan_svc),
                session->ble_channel_count, session->bredr_channel_count);
    }
    return 0;
}

/* Spawn one worker thread. It is counted immediately, so a later failure's
 * teardown (session_destroy) stops and joins every thread already running.
 * Returns 0 when started, -1 on pthread failure. */
static int session_spawn_worker(session_t *session, void *(*fn)(void *), void *arg)
{
    if (pthread_create(&session->worker_threads[session->worker_count], NULL,
                       fn, arg) != 0)
        return -1;
    session->worker_count++;
    session->workers_running = 1;
    return 0;
}

/* One channel-worker pool thread: owns channels g, g+G, g+2G, ... of the
 * combined [BR/EDR..., BLE...] list (strided so both protocols spread
 * evenly across the pool). */
struct session_chan_group {
    session_t *session;
    size_t     first;
    size_t     step;
};

static void *session_channel_group_worker(void *arg)
{
    struct session_chan_group *g = (struct session_chan_group *)arg;
    session_t *s = g->session;
    const _Atomic unsigned int *shutdown = &s->shutdown_requested;
    const size_t nb = s->bredr_channel_count;
    const size_t total = nb + s->ble_channel_count;

    for (;;)
    {
        for (size_t i = g->first; i < total; i += g->step)
        {
            const float complex *samples;
            unsigned int count;
            uint64_t base;
            if (i < nb)
            {
                bredr_channel_processor_t *p = &s->bredr_channels[i];
                if (sample_reader_next(&p->rx.reader, shutdown,
                                       &samples, &count, &base) != 0)
                    return NULL;
                p->rx.epoch = base;
                bredr_channel_processor_process_stream(p, samples, count, base);
                sample_reader_release_held(&p->rx.reader);
                collector_source_done(p->rx.out, p->rx.source, base);
            }
            else
            {
                ble_channel_processor_t *p = &s->ble_channels[i - nb];
                if (sample_reader_next(&p->rx.reader, shutdown,
                                       &samples, &count, &base) != 0)
                    return NULL;
                p->rx.epoch = base;
                ble_channel_processor_process_stream(p, samples, count, base);
                sample_reader_release_held(&p->rx.reader);
                collector_source_done(p->rx.out, p->rx.source, base);
            }
        }
    }
}

static void session_process_ble_event(session_t *session, ble_event_t *event);
static void session_process_bredr_event(session_t *session,
                                        const bredr_event_t *event);

/* Drains the BLE collector queue and runs the tracker + presentation callback
 * for each event. Single consumer, so the BLE tracker has exactly one writer
 * and never contends with BR/EDR or with the per-channel workers. */
static void *session_ble_collector_shim(void *arg)
{
    session_t *s = (session_t *)arg;
    ble_event_t ev;
    while (collector_pop(&s->ble_collector, &ev) == 0)
        session_process_ble_event(s, &ev);
    return NULL;
}

/* Same as the BLE collector but for BR/EDR events. */
static void *session_bredr_collector_shim(void *arg)
{
    session_t *s = (session_t *)arg;
    bredr_event_t ev;
    while (collector_pop(&s->bredr_collector, &ev) == 0)
        session_process_bredr_event(s, &ev);
    return NULL;
}

/* Run-loop poll interval (stop / end-of-replay checks). */
#define SESSION_POLL_NS 50000000L

/* Quiescence bound for the exhaustive EOF drain: a wedged pipeline warns and
 * tears down instead of hanging forever. */
#define SESSION_DRAIN_TIMEOUT_NS 30000000000ull

/* Wait until every in-flight sample block is released and both event queues
 * are empty (i.e. the whole capture has been processed and surfaced), the
 * drain times out, or shutdown is requested. Exhaustive file replay only;
 * realtime/live teardown discards in-flight data like a Ctrl+C would. */
static void session_drain_exhaustive(session_t *session)
{
    uint64_t start_ns = mono_ns();

    for (;;)
    {
        struct timespec ts = {.tv_sec = 0, .tv_nsec = 10000000L};

        if (flag_is_set(&session->shutdown_requested))
            return;

        if (sample_dispatcher_all_free(session->dispatcher) &&
            session_service_idle(session->chan_svc) &&
            collector_count(&session->ble_collector) == 0u &&
            collector_count(&session->bredr_collector) == 0u)
            return;

        if (mono_ns() - start_ns > SESSION_DRAIN_TIMEOUT_NS)
        {
            if (session->config.debug)
                fprintf(stderr,
                        "[session] exhaustive drain timed out with data in "
                        "flight; tearing down anyway\n");
            return;
        }

        nanosleep(&ts, NULL);
    }
}

/* Start the channel-group pool, the channelizer service and the collector
 * threads. Returns 0, or -1 with whatever started left for session_destroy. */
static int session_start_workers(session_t *session)
{
    const size_t channels =
        session->ble_channel_count + session->bredr_channel_count;
    long cores = sysconf(_SC_NPROCESSORS_ONLN);
    size_t groups = cores >= 1 ? (size_t)cores : 1u;
    if (groups > channels)
        groups = channels;

    size_t total = groups +
                    (session->ble_enabled ? 1u : 0u) +
                    (session->bredr_enabled ? 1u : 0u);
    session->worker_threads = calloc(total, sizeof(pthread_t));
    session->chan_groups = calloc(groups, sizeof(*session->chan_groups));
    if (!session->worker_threads || !session->chan_groups)
        return -1;

    /* Every group owns a fixed share of the channels, so a missing group
     * would silently starve them: any spawn failure is fatal. */
    for (size_t g = 0u; g < groups; g++)
    {
        session->chan_groups[g].session = session;
        session->chan_groups[g].first   = g;
        session->chan_groups[g].step    = groups;
        if (session_spawn_worker(session, session_channel_group_worker,
                                 &session->chan_groups[g]) != 0)
            return -1;
    }

    /* The service owns its feeder/PFB/committer threads (joined in
     * session_destroy). */
    if (channelizer_service_start(session->chan_svc) != 0)
        return -1;
    session->chan_svc_running = 1;

    /* Collector threads are spawned last (joined last) so they drain any
     * remaining events after the channel workers have stopped producing. */
    if (session->ble_enabled &&
        session_spawn_worker(session, session_ble_collector_shim, session) != 0)
        return -1;
    if (session->bredr_enabled &&
        session_spawn_worker(session, session_bredr_collector_shim, session) != 0)
        return -1;
    return 0;
}

/* Open, configure and start the radio. Returns a RADIO_* code. */
static int session_start_radio(session_t *session)
{
    int result = radio_open(&session->device, session->config.device_type,
                            session->config.device_id, session->dispatcher,
                            session->config.debug);
    if (result != RADIO_SUCCESS)
        return result;

    /* File replay mode (realtime default, exhaustive on request); no-op for
     * live radios. Applied before configure/start so the reader thread
     * observes it from its first block. Collector blocking follows the same
     * flag so decoded events also apply backpressure instead of
     * overwrite-oldest. */
    radio_set_replay_mode(session->device, session->config.file_exhaustive);
    collector_set_blocking(&session->ble_collector,
                           session->config.file_exhaustive);
    collector_set_blocking(&session->bredr_collector,
                           session->config.file_exhaustive);

    /* Explicit -g wins, otherwise the device defaults. */
    radio_gain_spec_t gain = session->config.gain;
    if (!gain.present)
        radio_gain_default(&gain);

    radio_stream_config_t radio_config = {
        .lo_freq_hz  = session->lo_frequency_hz,
        .sample_rate = session->sample_rate_hz,
        .gain        = gain,
    };
    result = radio_configure(session->device, &radio_config);
    if (result == RADIO_SUCCESS)
        result = radio_start_rx(session->device);
    return result;
}

/* Poll until stop is requested or a file replay reaches its end. */
static void session_wait_for_end(session_t *session)
{
    while (!flag_is_set(&session->shutdown_requested))
    {
        struct timespec ts = { .tv_sec = 0, .tv_nsec = SESSION_POLL_NS };
        nanosleep(&ts, NULL);
        if (radio_is_finished(session->device))
            break;
    }
}

int session_run(session_t *session)
{
    if (!session || session->workers_running) return -1;

    if (session_create_channels(session) != 0 ||
        session_start_workers(session) != 0)
    {
        session_destroy(session);
        return -1;
    }

    int result = session_start_radio(session);
    if (result != RADIO_SUCCESS)
    {
        session_destroy(session);
        return result;
    }
    if (session->started_cb)
        session->started_cb(session->started_user);

    session_wait_for_end(session);
    /* Only file replay finishes by itself; a live radio that does has
     * failed (its backend recorded why: radio_last_error()). */
    const int radio_failed = !flag_is_set(&session->shutdown_requested) &&
                             radio_device_type_is_live(session->config.device_type) &&
                             radio_is_finished(session->device);

    /* Exhaustive file replay only (never realtime/live): the radio is done
     * but blocks/events may still be in flight. Drain every stage before the
     * teardown stops the workers, so nothing sampled is lost. A shutdown
     * request (Ctrl+C) skips the drain and tears down immediately. */
    if (!flag_is_set(&session->shutdown_requested) &&
        session->config.file_exhaustive &&
        radio_is_finished(session->device))
        session_drain_exhaustive(session);
    session_destroy(session);
    return radio_failed ? RADIO_ERROR : 0;
}

void session_request_stop(session_t *session)
{
    if (!session) return;
    atomic_store_explicit(&session->shutdown_requested, 1u, memory_order_release);
    session_signal_readers(session);
    collector_wake(&session->ble_collector);
    collector_wake(&session->bredr_collector);
}

/* Accumulate a dispatcher's drop counts into pool-exhausted / consumer-full
 * subtotals (the latter is the sum of every reader's dropped_blocks). */
static void dispatcher_accumulate(const sample_dispatcher_t *d,
                                  unsigned long *pool_exhausted,
                                  unsigned long *consumer_full)
{
    if (!d)
        return;
    *pool_exhausted += d->dropped_blocks;
    for (unsigned int i = 0u; i < d->reader_count; i++)
        *consumer_full += d->readers[i]->dropped_blocks;
}

/* Add the service's drops to a running total: the output dispatcher
 * (PFB workers -> channel workers) plus slices the work queue refused. */
static void service_accumulate_total(const channelizer_service_t *svc,
                                     unsigned long *total)
{
    if (!svc || !total)
        return;
    sample_dispatcher_t *out = channelizer_service_out(svc);
    if (out)
        *total += sample_dispatcher_total_dropped(out);
    *total += channelizer_service_work_dropped(svc);
}

/* Fill the work/out stages of a drop breakdown. Assumes @p out is zeroed. */
static void service_accumulate_breakdown(const channelizer_service_t *svc,
                                         session_drop_breakdown_t *out)
{
    if (!svc || !out)
        return;
    out->worker_count = channelizer_service_worker_count(svc);
    out->work_dropped = channelizer_service_work_dropped(svc);
    dispatcher_accumulate(channelizer_service_out(svc),
                          &out->out_pool_exhausted,
                          &out->out_consumer_full);
}

void session_set_teardown_cb(session_t *session, session_teardown_fn cb, void *user)
{
    if (!session)
        return;
    session->teardown_cb = cb;
    session->teardown_user = user;
}

int session_destroy(session_t *session)
{
    if (!session) return -1;

    /* Idempotent: session_run() tears the session down on its worker thread,
     * and the owner may also call this (e.g. on destruction). Guard against a
     * double free / use-after-free. */
    if (session->torn_down)
        return 0;

    session->torn_down = 1;

    /* Snapshot the drop counters now: the dispatcher resets below zero them,
     * and session_run() calls session_destroy() before returning, so any
     * post-run query must read this snapshot rather than the live (now-zero)
     * counters. */
    session->dropped_blocks_total =
        sample_dispatcher_total_dropped(session->dispatcher);
    service_accumulate_total(session->chan_svc,
                             &session->dropped_blocks_total);

    /* Snapshot the per-stage breakdown so the session summary can report WHERE
     * blocks were dropped (the live counters are zeroed by the reset below). */
    memset(&session->dropped_breakdown, 0, sizeof(session->dropped_breakdown));
    dispatcher_accumulate(session->dispatcher,
                           &session->dropped_breakdown.rf_pool_exhausted,
                           &session->dropped_breakdown.rf_consumer_full);
    service_accumulate_breakdown(session->chan_svc,
                                 &session->dropped_breakdown);

    if (session->workers_running || session->chan_svc_running)
        session_request_stop(session);

    if (session->worker_threads)
    {
        for (size_t w = 0u; w < session->worker_count; w++)
            pthread_join(session->worker_threads[w], NULL);
        free(session->worker_threads);
        session->worker_threads = NULL;
    }
    free(session->chan_groups);
    session->chan_groups      = NULL;

    if (session->device)
    {
        radio_stop_rx(session->device);
        session->dropped_breakdown.radio_gaps =
            (unsigned long)radio_get_gap_count(session->device);
        radio_close(session->device);
        session->device = NULL;
    }

    /* Join the service's threads before the channel readers they feed are
     * destroyed below (request_stop already raised the flag). */
    channelizer_service_stop(session->chan_svc);

    if (session->ble_channels)
    {
        for (size_t w = 0u; w < session->ble_channel_count; w++)
            ble_channel_processor_destroy(&session->ble_channels[w]);
        free(session->ble_channels);
        session->ble_channels = NULL;
    }
    session->ble_channel_count = 0u;

    if (session->bredr_channels)
    {
        for (size_t w = 0u; w < session->bredr_channel_count; w++)
            bredr_channel_processor_destroy(&session->bredr_channels[w]);
        free(session->bredr_channels);
        session->bredr_channels = NULL;
    }
    session->bredr_channel_count = 0u;

    session->worker_count    = 0u;
    session->workers_running = 0;
    session->chan_svc_running = 0;
    atomic_store_explicit(&session->shutdown_requested, 0u, memory_order_release);

    /* The active-info worker writes into the registry: stop it first. */
    bredr_active_info_free(session->active_info);
    session->active_info = NULL;
    session->protect_discoverable = 0;
    hci_backend_close(session->hci_backend);
    session->hci_backend = NULL;

    /* Capture and probes are done: the registries are final. */
    if (session->teardown_cb)
        session->teardown_cb(session, session->teardown_user);

    bredr_registry_hop_stats(&session->bredr_registry, &session->bredr_hop_jobs,
                             &session->bredr_hop_ms);
    ble_registry_get_stats(&session->ble_registry,
                           &session->ble_discovery_stats);
    ble_registry_free(&session->ble_registry);
    bredr_registry_free(&session->bredr_registry);
    session->ble_collector_dropped =
        collector_dropped(&session->ble_collector);
    session->bredr_collector_dropped =
        collector_dropped(&session->bredr_collector);
    collector_destroy(&session->ble_collector);
    collector_destroy(&session->bredr_collector);

    /* Frees the banks, the service's readers and its output dispatcher. */
    channelizer_service_free(session->chan_svc);
    session->chan_svc = NULL;
    sample_dispatcher_free(&session->dispatcher);
    return 0;
}

/* --- BLE device/connection correlation: owned by the BLE registry --- */

/* SUPERTOOTH_LE_FEATURES=1: log every LE frame's signal-quality features
 * to stderr (junk-gate tuning). */
static int le_features_debug(void)
{
    static int on = -1;
    if (on < 0)
        on = getenv("SUPERTOOTH_LE_FEATURES") != NULL;
    return on;
}

static void session_process_ble_event(session_t *session, ble_event_t *event)
{
    if (!session || !event) return;

    /* The registry owns all BLE correlation: it parses advertising PDUs
     * (advertiser name/manufacturer, CONNECT_IND linkage) and CRC-gates
     * data frames for CRCInit recovery. It returns whether the frame
     * is surfaced to presentation layers (advertising, or a CRC-valid data
     * frame); pure correlation frames are consumed silently. */
    session->ble_frames_emitted++;
    const uint32_t rx_aa = event->frame.access_address;
    int surface = ble_registry_submit(&session->ble_registry, event, NULL);
    if (surface)
        session->ble_frames_confirmed++;
    if (le_features_debug())
    {
        /* One line per frame for gate tuning: kind, AA as received, channel,
         * PHY, PDU+CRC bytes, preamble+AA quality (valid, dev, dev_cv),
         * and whether the registry accepted it (CRC-valid). */
        const ble_frame_t *f = &event->frame;
        fprintf(stderr,
                "LEQ %c %08X %2u %d %3u %d %.3f %.3f %d\n",
                f->kind == BLE_FRAME_DATA ? 'D' : 'A', (unsigned)rx_aa,
                (unsigned)event->meta.channel_index, (int)f->phy,
                (unsigned)f->raw_pdu_bytes, (int)f->quality_valid,
                (double)f->dev, (double)f->dev_cv, surface);
    }
    if (surface && session->ble_cb)
        session->ble_cb(event, session->ble_user);
}

static void session_process_bredr_event(session_t *session, const bredr_event_t *event)
{
    if (!session || !event) return;

    /* Sole writer is the BR/EDR collector thread, so no mutex is needed here;
     * the registry's own lock still guards the GUI poll readers. The touched
     * connection snapshot is filled by value under the registry lock (never
     * a raw pointer), so it is safe to hand to the presentation callback. */
    session->bredr_frames_emitted++;
    int packet_is_newest = 0;
    bredr_connection_snapshot_t snapshot;
    memset(&snapshot, 0, sizeof(snapshot));
    const bredr_connection_snapshot_t *snapshot_ptr = NULL;
    if (bredr_registry_submit(&session->bredr_registry, event,
                              &snapshot, &packet_is_newest) == 0 &&
        snapshot.id != 0u)
    {
        if (!packet_is_newest)
        {
            /* Clocks are those of the newest packet, not this one. */
            snapshot.clk_known = 0;
            snapshot.clk27_valid = 0;
        }
        snapshot_ptr = &snapshot;
        if (session->active_info && !session_lap_is_local(session, snapshot.lap))
        {
            /* A found device's UAP is seeded from its address, so any packet
             * on its LAP makes it "valid", even a page train (someone, maybe
             * a phone, paging it) with no piconet. With paging them off, it
             * becomes a probe target only once its piconet is clock-tracked. */
            int heard = snapshot.uap_valid;
            if (heard && snapshot.discovered && session->protect_discoverable &&
                !(snapshot.clk_known && snapshot.tracking_state > 0))
                heard = 0;
            bredr_active_info_observe(session->active_info, snapshot.lap,
                                      snapshot.uap, heard);
        }
    }

    if (session->bredr_cb)
        session->bredr_cb(event, snapshot_ptr, session->bredr_user);
}

size_t session_get_bredr_devices(const session_t *session,
                                 bredr_device_snapshot_t *out, size_t max)
{
    if (!session) return 0u;
    return bredr_registry_get_devices(&session->bredr_registry, out, max);
}

size_t session_get_bredr_discovered(const session_t *session,
                                    bredr_discovered_snapshot_t *out, size_t max)
{
    if (!session) return 0u;
    return bredr_registry_get_discovered(&session->bredr_registry, out, max);
}

size_t session_get_bredr_connections(const session_t *session,
                                     bredr_connection_snapshot_t *out, size_t max)
{
    if (!session) return 0u;
    return bredr_registry_get_connections(&session->bredr_registry, out, max);
}

void session_bredr_hop_stats(const session_t *session, unsigned long *jobs,
                             double *ms)
{
    if (!session) return;
    if (session->torn_down)
    {
        if (jobs) *jobs = session->bredr_hop_jobs;
        if (ms) *ms = session->bredr_hop_ms;
        return;
    }
    bredr_registry_hop_stats(&session->bredr_registry, jobs, ms);
}

size_t session_get_ble_devices(const session_t *session,
                               ble_device_snapshot_t *out, size_t max)
{
    if (!session) return 0u;
    return ble_registry_get_devices(&session->ble_registry, out, max);
}

size_t session_get_ble_connections(const session_t *session,
                                   ble_connection_snapshot_t *out, size_t max)
{
    if (!session) return 0u;
    return ble_registry_get_connections(&session->ble_registry, out, max);
}

unsigned long session_dropped_blocks(const session_t *session)
{
    if (!session) return 0ul;
    /* After teardown the live counters have been reset to zero, so report the
     * snapshot taken just before reset (see session_destroy). */
    if (session->torn_down)
        return session->dropped_blocks_total;
    unsigned long total =
        sample_dispatcher_total_dropped(session->dispatcher);
    service_accumulate_total(session->chan_svc, &total);
    return total;
}

void session_ble_frame_counts(const session_t *session,
                              unsigned long *emitted,
                              unsigned long *confirmed)
{
    if (emitted) *emitted = session ? session->ble_frames_emitted : 0ul;
    if (confirmed) *confirmed = session ? session->ble_frames_confirmed : 0ul;
}

unsigned int session_ble_phys(const session_t *session)
{
    if (!session || !session->ble_enabled)
        return 0u;
    unsigned int phys = session->ble_phys;
    if (session->ble_channel_count > 0u && session->ble_channels &&
        !session->ble_channels[0].lane_2m.enabled)
        phys &= ~LE_PHY_MASK_2M;
    return phys;
}

void session_ble_discovery_stats(const session_t *session,
                                 ble_registry_stats_t *out)
{
    if (!out)
        return;
    if (!session)
    {
        memset(out, 0, sizeof(*out));
        return;
    }
    if (session->torn_down)
    {
        *out = session->ble_discovery_stats;
        return;
    }
    ble_registry_get_stats(&session->ble_registry, out);
}

unsigned long session_bredr_frame_count(const session_t *session)
{
    return session ? session->bredr_frames_emitted : 0ul;
}

void session_collector_dropped(const session_t *session,
                               unsigned long *ble,
                               unsigned long *bredr)
{
    if (!session)
    {
        if (ble)
            *ble = 0ul;
        if (bredr)
            *bredr = 0ul;
        return;
    }
    /* After teardown the queues are gone, so report the snapshot (same
     * pattern as the block-drop counters). */
    if (session->torn_down)
    {
        if (ble)
            *ble = session->ble_collector_dropped;
        if (bredr)
            *bredr = session->bredr_collector_dropped;
        return;
    }
    if (ble)
        *ble = collector_dropped(&session->ble_collector);
    if (bredr)
        *bredr = collector_dropped(&session->bredr_collector);
}

void session_dropped_blocks_breakdown(const session_t *session,
                                      session_drop_breakdown_t *out)
{
    if (!session || !out) return;
    /* After teardown the live counters have been reset to zero, so report the
     * snapshot taken just before reset (see session_destroy). */
    if (session->torn_down)
        *out = session->dropped_breakdown;
    else
    {
        memset(out, 0, sizeof(*out));
        dispatcher_accumulate(session->dispatcher,
                               &out->rf_pool_exhausted, &out->rf_consumer_full);
        service_accumulate_breakdown(session->chan_svc, out);
    }
}

int session_create_channels_for_test(session_t *session,
                                     size_t *ble_count,
                                     size_t *bredr_count)
{
    if (!session) return -1;
    if (session_create_channels(session) != 0)
        return -1;
    if (ble_count) *ble_count = session->ble_channel_count;
    if (bredr_count) *bredr_count = session->bredr_channel_count;
    return 0;
}
