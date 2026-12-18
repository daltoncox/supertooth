#include "radio_common.h"

#include "file.h"
#include "radio_backend.h"
#include "flag_util.h"

#include <pthread.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

/* Compiled-in backends by type; NULL for disabled types. */
static const radio_backend_ops_t *const radio_backends[RADIO_DEVICE_TYPE_COUNT] = {
#if HAVE_HACKRF
    [RADIO_DEVICE_HACKRF] = &hackrf_backend_ops,
#endif
    [RADIO_DEVICE_FILE] = &file_backend_ops,
#if HAVE_BLADERF
    [RADIO_DEVICE_BLADERF] = &bladerf_backend_ops,
#endif
#if HAVE_BIRRIASDR
    [RADIO_DEVICE_BIRRIA] = &birriasdr_backend_ops,
#endif
};

static const radio_backend_ops_t *radio_backend(radio_device_type_t type)
{
    return ((unsigned)type < RADIO_DEVICE_TYPE_COUNT) ? radio_backends[type] : NULL;
}

struct radio_device
{
    const radio_backend_ops_t *ops;
    void *impl;
};

/* Map a backend's native status to a RADIO_* code. */
static int radio_status(const radio_backend_ops_t *ops, int native)
{
    if (native == 0)
        return RADIO_SUCCESS;
    return native == ops->not_found ? RADIO_DEVICE_NOT_FOUND : RADIO_ERROR;
}

const char *radio_device_type_name(radio_device_type_t type)
{
    const radio_backend_ops_t *ops = radio_backend(type);
    return ops ? ops->name : NULL;
}

bool radio_device_type_is_live(radio_device_type_t type)
{
    const radio_backend_ops_t *ops = radio_backend(type);
    return ops && ops->live;
}

void radio_gain_default(radio_gain_spec_t *out)
{
    *out = (radio_gain_spec_t){
        .present = 0,
        .hackrf_lna = RADIO_HACKRF_LNA_DEFAULT,
        .hackrf_vga = RADIO_HACKRF_VGA_DEFAULT,
        .hackrf_amp = 0,
        .bladerf_gain_db = RADIO_BLADERF_GAIN_DEFAULT,
        .birria_lna = RADIO_BIRRIA_LNA_DEFAULT,
        .birria_lpf = RADIO_BIRRIA_LPF_DEFAULT,
        .birria_dig = RADIO_BIRRIA_DIG_DEFAULT,
    };
}

/* Strict integer parse: no trailing junk, no overflow. */
static int parse_int_strict(const char *s, long *out)
{
    char *end = NULL;
    long v;

    if (!s || !*s || !out)
        return -1;
    v = strtol(s, &end, 10);
    if (end == s || *end != '\0')
        return -1;
    *out = v;
    return 0;
}

int radio_parse_gain_spec(radio_device_type_t type, const char *str,
                          radio_gain_spec_t *out,
                          char *err, size_t err_len)
{
#define GAIN_FAIL(fmt, ...)                                             \
    do {                                                                \
        if (err && err_len > 0u)                                        \
            snprintf(err, err_len, fmt, ##__VA_ARGS__);                 \
        return -1;                                                      \
    } while (0)

    radio_gain_spec_t tmp;

    if (!str || !out)
        GAIN_FAIL("empty gain spec");
    radio_gain_default(&tmp);

    switch (type)
    {
    case RADIO_DEVICE_HACKRF:
    {
        /* "LNA,VGA[,AMP]": split on commas without mutating the input. */
        const char *c1 = strchr(str, ',');
        const char *c2 = c1 ? strchr(c1 + 1, ',') : NULL;
        char part[32];
        long lna = 0, vga = 0, amp = 0;
        size_t len;

        if (!c1)
            GAIN_FAIL("expected LNA,VGA[,AMP] (e.g. 24,18,0)");
        if (c2 && strchr(c2 + 1, ','))
            GAIN_FAIL("expected LNA,VGA[,AMP] (e.g. 24,18,0)");

        len = (size_t)(c1 - str);
        if (len == 0u || len >= sizeof(part))
            GAIN_FAIL("bad LNA value");
        memcpy(part, str, len);
        part[len] = '\0';
        if (parse_int_strict(part, &lna) != 0)
            GAIN_FAIL("bad LNA value '%s'", part);

        len = c2 ? (size_t)(c2 - (c1 + 1)) : strlen(c1 + 1);
        if (len == 0u || len >= sizeof(part))
            GAIN_FAIL("bad VGA value");
        memcpy(part, c1 + 1, len);
        part[len] = '\0';
        if (parse_int_strict(part, &vga) != 0)
            GAIN_FAIL("bad VGA value '%s'", part);

        if (c2)
        {
            if (parse_int_strict(c2 + 1, &amp) != 0)
                GAIN_FAIL("bad AMP value '%s'", c2 + 1);
        }

        if (lna < RADIO_HACKRF_LNA_MIN || lna > RADIO_HACKRF_LNA_MAX ||
            (lna % 8) != 0)
            GAIN_FAIL("LNA %ld invalid (use 0,8,16,24,32,40)", lna);
        if (vga < RADIO_HACKRF_VGA_MIN || vga > RADIO_HACKRF_VGA_MAX ||
            (vga % 2) != 0)
            GAIN_FAIL("VGA %ld invalid (use an even value 0-62)", vga);
        if (amp != 0 && amp != 1)
            GAIN_FAIL("AMP %ld out of range (0=off, 1=on)", amp);

        tmp.present = 1;
        tmp.hackrf_lna = (int)lna;
        tmp.hackrf_vga = (int)vga;
        tmp.hackrf_amp = (int)amp;
        *out = tmp;
        return 0;
    }
    case RADIO_DEVICE_BLADERF:
    {
        long g = 0;
        if (parse_int_strict(str, &g) != 0)
            GAIN_FAIL("expected GAIN_DB (e.g. 30)");
        if (g < RADIO_BLADERF_GAIN_MIN || g > RADIO_BLADERF_GAIN_MAX)
            GAIN_FAIL("gain %ld out of range (%d-%d dB)", g,
                      RADIO_BLADERF_GAIN_MIN, RADIO_BLADERF_GAIN_MAX);
        tmp.present = 1;
        tmp.bladerf_gain_db = (int)g;
        *out = tmp;
        return 0;
    }
    case RADIO_DEVICE_BIRRIA:
    {
        /* "LNA,LPF,DIG": exactly three strict integers. */
        long v[3] = {0, 0, 0};
        const char *p = str;
        static const char *const names[3] = {"LNA", "LPF", "DIG"};
        static const long lo[3] = {RADIO_BIRRIA_LNA_MIN, RADIO_BIRRIA_LPF_MIN,
                                   RADIO_BIRRIA_DIG_MIN};
        static const long hi[3] = {RADIO_BIRRIA_LNA_MAX, RADIO_BIRRIA_LPF_MAX,
                                   RADIO_BIRRIA_DIG_MAX};

        for (int i = 0; i < 3; i++)
        {
            const char *comma = strchr(p, ',');
            char part[32];
            size_t len = comma ? (size_t)(comma - p) : strlen(p);

            if ((i < 2 && !comma) || (i == 2 && comma))
                GAIN_FAIL("expected LNA,LPF,DIG (e.g. %d,%d,%d)",
                          RADIO_BIRRIA_LNA_DEFAULT, RADIO_BIRRIA_LPF_DEFAULT,
                          RADIO_BIRRIA_DIG_DEFAULT);
            if (len == 0u || len >= sizeof(part))
                GAIN_FAIL("bad %s value", names[i]);
            memcpy(part, p, len);
            part[len] = '\0';
            if (parse_int_strict(part, &v[i]) != 0)
                GAIN_FAIL("bad %s value '%s'", names[i], part);
            if (v[i] < lo[i] || v[i] > hi[i])
                GAIN_FAIL("%s %ld out of range (%ld-%ld)", names[i], v[i], lo[i], hi[i]);
            p = comma ? comma + 1 : p + len;
        }
        tmp.present = 1;
        tmp.birria_lna = (int)v[0];
        tmp.birria_lpf = (int)v[1];
        tmp.birria_dig = (int)v[2];
        *out = tmp;
        return 0;
    }
    case RADIO_DEVICE_FILE:
        /* Gains are meaningless for replay; accept anything, ignore it. */
        tmp.present = 1;
        *out = tmp;
        return 0;
    default:
        GAIN_FAIL("unknown device type");
    }
#undef GAIN_FAIL
}

void radio_print_gain_usage(void)
{
    fprintf(stderr, "  %-30s RX gain: hackrf LNA,VGA[,AMP] | bladerf GAIN_DB | birria LNA,LPF,DIG (default: unset = device default)\n",
            "-g, --gain SPEC");
}

void radio_print_gain_help(radio_device_type_t type)
{
    switch (type)
    {
    case RADIO_DEVICE_HACKRF:
        fprintf(stderr,
                "HackRF gain (-g LNA,VGA[,AMP]):\n"
                "  LNA  0,8,16,24,32,40 dB (default %d)\n"
                "  VGA  even 0-62 dB in 2 dB steps (default %d)\n"
                "  AMP  0=off (default), 1=on (+14 dB)\n"
                "  Examples: -g 24,18  -g 32,28,1\n",
                RADIO_HACKRF_LNA_DEFAULT,
                RADIO_HACKRF_VGA_DEFAULT);
        break;
    case RADIO_DEVICE_BLADERF:
        fprintf(stderr,
                "bladeRF gain (-g GAIN_DB):\n"
                "  Overall RX gain %d-%d dB, manual gain control (default %d)\n"
                "  Example: -g 30\n",
                RADIO_BLADERF_GAIN_MIN, RADIO_BLADERF_GAIN_MAX,
                RADIO_BLADERF_GAIN_DEFAULT);
        break;
    case RADIO_DEVICE_BIRRIA:
        fprintf(stderr,
                "BirriaSDR gain (-g LNA,LPF,DIG), raw codes, not dB:\n"
                "  LNA  %d-%d (default %d)\n"
                "  LPF  %d-%d filter-stage gain (default %d)\n"
                "  DIG  %d-%d digital gain (default %d)\n"
                "  Example: -g %d,%d,%d\n",
                RADIO_BIRRIA_LNA_MIN, RADIO_BIRRIA_LNA_MAX, RADIO_BIRRIA_LNA_DEFAULT,
                RADIO_BIRRIA_LPF_MIN, RADIO_BIRRIA_LPF_MAX, RADIO_BIRRIA_LPF_DEFAULT,
                RADIO_BIRRIA_DIG_MIN, RADIO_BIRRIA_DIG_MAX, RADIO_BIRRIA_DIG_DEFAULT,
                RADIO_BIRRIA_LNA_DEFAULT, RADIO_BIRRIA_LPF_DEFAULT, RADIO_BIRRIA_DIG_DEFAULT);
        break;
    case RADIO_DEVICE_FILE:
        fprintf(stderr,
                "File replay ignores -g (gains are meaningless for a capture).\n");
        break;
    default:
        fprintf(stderr, "Unknown device type for -g.\n");
        break;
    }
}

static pthread_mutex_t g_last_error_lock = PTHREAD_MUTEX_INITIALIZER;
static char g_last_error[256];

void radio_set_last_error(const char *fmt, ...)
{
    char msg[sizeof(g_last_error)];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(msg, sizeof(msg), fmt, ap);
    va_end(ap);
    fprintf(stderr, "%s\n", msg);
    pthread_mutex_lock(&g_last_error_lock);
    memcpy(g_last_error, msg, sizeof(g_last_error));
    pthread_mutex_unlock(&g_last_error_lock);
}

const char *radio_last_error(char *buf, size_t len)
{
    if (!buf || len == 0u)
        return "";
    pthread_mutex_lock(&g_last_error_lock);
    snprintf(buf, len, "%s", g_last_error);
    pthread_mutex_unlock(&g_last_error_lock);
    return buf;
}

int radio_open(radio_device_t **out_device,
               radio_device_type_t device_type,
               const char *device_id,
               sample_dispatcher_t *dispatcher,
               int debug_enabled)
{
    const radio_backend_ops_t *ops = radio_backend(device_type);

    if (!out_device || !dispatcher || !ops)
        return RADIO_ERROR;
    *out_device = NULL;
    pthread_mutex_lock(&g_last_error_lock);
    g_last_error[0] = '\0';
    pthread_mutex_unlock(&g_last_error_lock);

    radio_device_t *device = (radio_device_t *)calloc(1, sizeof(*device));
    if (!device)
        return RADIO_ERROR;
    device->ops = ops;

    /* For file replay the "device id" is the capture path. */
    int result = radio_status(ops, ops->open(&device->impl, device_id,
                                             dispatcher, debug_enabled));
    if (result != RADIO_SUCCESS)
    {
        free(device);
        return result;
    }
    *out_device = device;
    return RADIO_SUCCESS;
}

int radio_configure(radio_device_t *device, const radio_stream_config_t *config)
{
    if (!device)
        return RADIO_ERROR;
    return radio_status(device->ops, device->ops->configure(device->impl, config));
}

int radio_start_rx(radio_device_t *device)
{
    if (!device)
        return RADIO_ERROR;
    return radio_status(device->ops, device->ops->start_rx(device->impl));
}

int radio_stop_rx(radio_device_t *device)
{
    if (!device)
        return RADIO_ERROR;
    return radio_status(device->ops, device->ops->stop_rx(device->impl));
}

void radio_close(radio_device_t *device)
{
    if (!device)
        return;
    device->ops->close(device->impl);
    free(device);
}

bool radio_is_finished(radio_device_t *device)
{
    if (!device || !device->ops->is_finished)
        return false;
    return device->ops->is_finished(device->impl);
}

void radio_set_replay_mode(radio_device_t *device, int exhaustive)
{
    if (device && device->ops->set_replay_mode)
        device->ops->set_replay_mode(device->impl, exhaustive);
}

int radio_get_max_sample_rate_for_type(radio_device_type_t type,
                                       uint32_t *out_rate_hz)
{
    const radio_backend_ops_t *ops = radio_backend(type);
    if (!out_rate_hz || !ops)
        return RADIO_ERROR;
    *out_rate_hz = ops->max_rate_hz;
    return RADIO_SUCCESS;
}

bool radio_rate_supported(radio_device_type_t type, uint32_t rate_hz)
{
    const radio_backend_ops_t *ops = radio_backend(type);
    if (rate_hz == 0u)
        return false;
    if (!ops)
        return rate_hz <= RADIO_MAX_SAMPLE_RATE_HZ;
    if (rate_hz > ops->max_rate_hz)
        return false;
    return ops->rate_supported ? ops->rate_supported(rate_hz) : true;
}

uint64_t radio_get_gap_count(radio_device_t *device)
{
    if (!device || !device->ops->gap_count)
        return 0u;
    return device->ops->gap_count(device->impl);
}

int radio_list_devices(radio_device_type_t device_type,
                       char ***out_identifiers,
                       size_t *out_count)
{
    const radio_backend_ops_t *ops = radio_backend(device_type);
    if (!out_identifiers || !out_count || !ops)
        return RADIO_ERROR;

    *out_identifiers = NULL;
    *out_count = 0u;
    /* File captures are user paths, not enumerable hardware. */
    if (!ops->list_devices)
        return RADIO_SUCCESS;
    return radio_status(ops, ops->list_devices(out_identifiers, out_count));
}

int radio_push_live(sample_dispatcher_t *dispatcher, uint64_t *clock,
                    const void *src, unsigned int num_samples,
                    radio_convert_fn convert,
                    const _Atomic unsigned int *stop, int debug_enabled)
{
    for (unsigned int off = 0u; off < num_samples;)
    {
        unsigned int n = num_samples - off;
        if (n > SAMPLE_BLOCK_RADIO_CHUNK_SAMPLES)
            n = SAMPLE_BLOCK_RADIO_CHUNK_SAMPLES;
        if (flag_is_set(stop))
            return -1;

        sample_block_t *block = sample_dispatcher_acquire_block(dispatcher);
        if (!block)
        {
            sample_dispatcher_note_drop(dispatcher, debug_enabled);
            *clock += (uint64_t)(num_samples - off);
            return 0;
        }
        block->num_samples = n;
        block->block_base_sample = *clock;
        *clock += n;
        convert(block->samples, src, off, n);
        atomic_thread_fence(memory_order_release);
        sample_dispatcher_push_block(dispatcher, block);
        sample_block_release(block);
        off += n;
    }
    return 0;
}

int radio_id_list_push(radio_id_list_t *list, const char *id)
{
    if (list->count == list->cap)
    {
        size_t cap = list->cap ? list->cap * 2u : 4u;
        char **ids = (char **)realloc(list->ids, cap * sizeof(*ids));
        if (!ids)
            return -1;
        list->ids = ids;
        list->cap = cap;
    }
    char *copy = strdup(id);
    if (!copy)
        return -1;
    list->ids[list->count++] = copy;
    return 0;
}

void radio_id_list_take(radio_id_list_t *list, char ***out_ids, size_t *out_count)
{
    if (list->count == 0u)
    {
        radio_id_list_discard(list);
        *out_ids = NULL;
        *out_count = 0u;
        return;
    }
    *out_ids = list->ids;
    *out_count = list->count;
    *list = (radio_id_list_t){ 0 };
}

void radio_id_list_discard(radio_id_list_t *list)
{
    for (size_t i = 0u; i < list->count; i++)
        free(list->ids[i]);
    free(list->ids);
    *list = (radio_id_list_t){ 0 };
}

void radio_free_device_list(char ***identifiers, size_t count)
{
    if (!identifiers || !*identifiers)
        return;

    char **list = *identifiers;
    for (size_t i = 0u; i < count; i++)
        free(list[i]);
    free(list);
    *identifiers = NULL;
}

static int device_entry_cmp(const void *a, const void *b)
{
    const radio_device_entry_t *ea = (const radio_device_entry_t *)a;
    const radio_device_entry_t *eb = (const radio_device_entry_t *)b;
    /* A BirriaSDR dongle is the host's Wi-Fi/Bluetooth card until a session
     * takes it over: list it last so it is never picked by default while a
     * dedicated SDR is attached. */
    int ra = ea->type == RADIO_DEVICE_BIRRIA, rb = eb->type == RADIO_DEVICE_BIRRIA;
    if (ra != rb)
        return ra - rb;
    const char *na = radio_device_type_name(ea->type);
    const char *nb = radio_device_type_name(eb->type);
    int name_cmp = strcmp(na ? na : "", nb ? nb : "");
    if (name_cmp != 0)
        return name_cmp;
    return strcmp(ea->id ? ea->id : "", eb->id ? eb->id : "");
}

int radio_enumerate_devices(radio_device_entry_t **out_entries,
                            size_t *out_count)
{
    radio_device_entry_t *entries = NULL;
    size_t count = 0u;
    size_t capacity = 0u;

    if (!out_entries || !out_count)
        return -1;

    *out_entries = NULL;
    *out_count = 0u;

    for (int t = 0; t < (int)RADIO_DEVICE_TYPE_COUNT; t++)
    {
        radio_device_type_t type = (radio_device_type_t)t;
        char **identifiers = NULL;
        size_t n = 0u;

        if (!radio_device_type_is_live(type) || !radio_device_type_name(type))
            continue;
        if (radio_list_devices(type, &identifiers, &n) != RADIO_SUCCESS)
        {
            radio_free_device_list(&identifiers, n);
            continue;
        }

        for (size_t i = 0u; i < n; i++)
        {
            char *id;
            if (!identifiers[i] || identifiers[i][0] == '\0')
                continue;
            if (count == capacity)
            {
                size_t grown = capacity == 0u ? 8u : capacity * 2u;
                radio_device_entry_t *resized =
                    (radio_device_entry_t *)realloc(entries,
                                                    grown * sizeof(*resized));
                if (!resized)
                {
                    radio_free_device_list(&identifiers, n);
                    goto fail;
                }
                entries = resized;
                capacity = grown;
            }
            id = strdup(identifiers[i]);
            if (!id)
            {
                radio_free_device_list(&identifiers, n);
                goto fail;
            }
            entries[count].type = type;
            entries[count].id = id;
            count++;
        }
        radio_free_device_list(&identifiers, n);
    }

    if (count > 1u)
        qsort(entries, count, sizeof(*entries), device_entry_cmp);

    *out_entries = entries;
    *out_count = count;
    return RADIO_SUCCESS;

fail:
    for (size_t i = 0u; i < count; i++)
        free(entries[i].id);
    free(entries);
    return -1;
}

void radio_free_device_entries(radio_device_entry_t **entries, size_t count)
{
    radio_device_entry_t *list;

    if (!entries || !*entries)
        return;

    list = *entries;
    for (size_t i = 0u; i < count; i++)
        free(list[i].id);
    free(list);
    *entries = NULL;
}

int radio_device_exists(radio_device_type_t device_type, const char *device_id)
{
    /* For file replay "existence" is just path readability. */
    if (device_type == RADIO_DEVICE_FILE)
    {
        struct stat st;
        if (!device_id || device_id[0] == '\0')
            return RADIO_DEVICE_NOT_FOUND;
        if (stat(device_id, &st) == 0 && S_ISREG(st.st_mode) &&
            access(device_id, R_OK) == 0)
            return RADIO_SUCCESS;
        return RADIO_DEVICE_NOT_FOUND;
    }

    char **identifiers = NULL;
    size_t count = 0u;
    int result = radio_list_devices(device_type, &identifiers, &count);
    if (result != RADIO_SUCCESS)
        return result;

    result = RADIO_DEVICE_NOT_FOUND;
    for (size_t i = 0u; i < count; i++)
    {
        if (identifiers[i] && strcmp(identifiers[i], device_id) == 0)
        {
            result = RADIO_SUCCESS;
            break;
        }
    }

    radio_free_device_list(&identifiers, count);
    return result;
}
