#include "hackrf.h"
#include "radio_backend.h"

#include <stdatomic.h>
#include <libhackrf/hackrf.h>

#include <complex.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* The device id for a HackRF is the unique trailing portion of the LPC43xx
 * factory-programmed die ID (read_partid_serialno_t::serial_no[2..3]),
 * rendered as 16 lowercase hex chars. It is unique per chip and stable
 * across replugs. The leading words serial_no[0..1] read as zero on
 * every board we have seen, so they are not part of the id. */
static int hackrf_read_id(hackrf_device *device, char out[HACKRF_ID_LEN + 1u])
{
    read_partid_serialno_t info;
    int result = hackrf_board_partid_serialno_read(device, &info);
    if (result != HACKRF_SUCCESS)
        return result;
    snprintf(out, HACKRF_ID_LEN + 1u, "%08x%08x",
             info.serial_no[2], info.serial_no[3]);
    return HACKRF_SUCCESS;
}

typedef struct
{
    hackrf_device *device;
    sample_dispatcher_t *dispatcher;
    int debug_enabled;
    uint64_t samples_received;
    unsigned long debug_transfers; /* debug trace rate limiter */
} hackrf_radio_t;

static int hackrf_rx_cb(hackrf_transfer *transfer)
{
    hackrf_radio_t *radio = transfer ? (hackrf_radio_t *)transfer->rx_ctx : NULL;

    if (!radio || !radio->dispatcher || !transfer->buffer)
        return -1;

    /* USB transfers fan out in RF-chunk blocks: the file backend pushes
     * that same granularity, and larger holes swallow packet + ARQ retry
     * together. */
    radio_push_live(radio->dispatcher, &radio->samples_received,
                    transfer->buffer, (unsigned int)(transfer->valid_length / 2u),
                    radio_convert_iq8, NULL, radio->debug_enabled);

    if (radio->debug_enabled && (radio->debug_transfers++ % 500u) == 0u)
        fprintf(stderr, "[hackrf_rx_cb] transfers=%lu samples_received=%llu\n",
                radio->debug_transfers,
                (unsigned long long)radio->samples_received);

    return 0;
}

int hackrf_radio_open(void **out_device,
                      const char *device_id,
                      sample_dispatcher_t *dispatcher,
                      int debug_enabled)
{
    hackrf_radio_t *radio = NULL;
    hackrf_device_list_t *list = NULL;
    int result;

    if (!out_device || !dispatcher)
        return HACKRF_ERROR_INVALID_PARAM;

    *out_device = NULL;
    radio = (hackrf_radio_t *)calloc(1, sizeof(*radio));
    if (!radio)
        return -1;

    radio->dispatcher = dispatcher;
    radio->debug_enabled = debug_enabled;

    result = hackrf_init();
    if (result != HACKRF_SUCCESS)
        goto fail;

    if (device_id && device_id[0] != '\0')
    {
        /* Open a specific device by reading each connected HackRF's id and
         * keeping the first match. */
        list = hackrf_device_list();
        if (!list)
        {
            result = HACKRF_ERROR_NOT_FOUND;
            goto fail_with_exit;
        }

        result = HACKRF_ERROR_NOT_FOUND;
        for (int i = 0; i < list->devicecount; i++)
        {
            hackrf_device *dev = NULL;
            if (hackrf_device_list_open(list, i, &dev) != HACKRF_SUCCESS)
                continue;

            char id[HACKRF_ID_LEN + 1u] = {0};
            if (hackrf_read_id(dev, id) == HACKRF_SUCCESS &&
                strcmp(id, device_id) == 0)
            {
                radio->device = dev;
                result = HACKRF_SUCCESS;
                break;
            }

            hackrf_close(dev);
        }

        hackrf_device_list_free(list);
        list = NULL;
        if (result != HACKRF_SUCCESS)
            goto fail_with_exit;
    }
    else
    {
        result = hackrf_open(&radio->device);
        if (result != HACKRF_SUCCESS)
            goto fail_with_exit;
    }

    *out_device = radio;
    return HACKRF_SUCCESS;

fail_with_exit:
    hackrf_exit();
    if (list)
        hackrf_device_list_free(list);
fail:
    free(radio);
    return result;
}

int hackrf_radio_configure(void *device, const radio_stream_config_t *config)
{
    hackrf_radio_t *radio = (hackrf_radio_t *)device;
    int result;

    if (!radio || !radio->device || !config)
        return HACKRF_ERROR_INVALID_PARAM;

    result = hackrf_set_lna_gain(radio->device,
                                 (uint32_t)config->gain.hackrf_lna);
    if (result != HACKRF_SUCCESS)
        return result;

    result = hackrf_set_vga_gain(radio->device,
                                 (uint32_t)config->gain.hackrf_vga);
    if (result != HACKRF_SUCCESS)
        return result;

    result = hackrf_set_amp_enable(radio->device,
                                   (uint8_t)(config->gain.hackrf_amp ? 1 : 0));
    if (result != HACKRF_SUCCESS)
        return result;

    result = hackrf_set_freq(radio->device, config->lo_freq_hz);
    if (result != HACKRF_SUCCESS)
        return result;

    result = hackrf_set_sample_rate(radio->device, config->sample_rate);
    if (result != HACKRF_SUCCESS)
        return result;

    return HACKRF_SUCCESS;
}

int hackrf_radio_start_rx(void *device)
{
    hackrf_radio_t *radio = (hackrf_radio_t *)device;

    if (!radio || !radio->device || !radio->dispatcher)
        return HACKRF_ERROR_INVALID_PARAM;

    radio->samples_received = 0ULL;
    return hackrf_start_rx(radio->device, hackrf_rx_cb, radio);
}

int hackrf_radio_stop_rx(void *device)
{
    hackrf_radio_t *radio = (hackrf_radio_t *)device;
    if (!radio || !radio->device)
        return HACKRF_ERROR_INVALID_PARAM;

    return hackrf_stop_rx(radio->device);
}

void hackrf_radio_close(void *device)
{
    hackrf_radio_t *radio = (hackrf_radio_t *)device;
    if (!radio)
        return;

    if (radio->device)
        hackrf_close(radio->device);
    hackrf_exit();
    free(radio);
}

int hackrf_list_devices(char ***out_identifiers, size_t *out_count)
{
    *out_identifiers = NULL;
    *out_count = 0u;

    int result = hackrf_init();
    if (result != HACKRF_SUCCESS)
        return result;

    hackrf_device_list_t *list = hackrf_device_list();
    if (!list)
    {
        hackrf_exit();
        return HACKRF_ERROR_NOT_FOUND;
    }

    /* Boards that fail to open or report an id are skipped; if every one
     * fails, the last failure is returned. */
    radio_id_list_t ids = { 0 };
    for (int i = 0; i < list->devicecount; i++)
    {
        hackrf_device *dev = NULL;
        char id[HACKRF_ID_LEN + 1u] = {0};

        result = hackrf_device_list_open(list, i, &dev);
        if (result != HACKRF_SUCCESS)
            continue;
        result = hackrf_read_id(dev, id);
        hackrf_close(dev);
        if (result != HACKRF_SUCCESS)
            continue;
        if (radio_id_list_push(&ids, id) != 0)
        {
            result = HACKRF_ERROR_NO_MEM;
            break;
        }
    }
    hackrf_device_list_free(list);
    hackrf_exit();

    if (result != HACKRF_SUCCESS && (ids.count == 0u || result == HACKRF_ERROR_NO_MEM))
    {
        radio_id_list_discard(&ids);
        return result;
    }
    radio_id_list_take(&ids, out_identifiers, out_count);
    return HACKRF_SUCCESS;
}

const radio_backend_ops_t hackrf_backend_ops = {
    .name         = "hackrf",
    .live         = true,
    .max_rate_hz  = HACKRF_MAX_SAMPLE_RATE_HZ,
    .not_found    = HACKRF_ERROR_NOT_FOUND,
    .open         = hackrf_radio_open,
    .configure    = hackrf_radio_configure,
    .start_rx     = hackrf_radio_start_rx,
    .stop_rx      = hackrf_radio_stop_rx,
    .close        = hackrf_radio_close,
    .list_devices = hackrf_list_devices,
};
