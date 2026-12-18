/**
 * @file hci_inquiry.c
 * @brief BR/EDR Inquiry over a raw HCI socket (see hci_inquiry.h).
 */

#include "hci_inquiry.h"

#include <string.h>
#include <time.h>

#define POLL_SLICE_MS 100
/** Margin past the inquiry length before giving up on Inquiry Complete. */
#define COMPLETE_MARGIN_MS 5000
#define CMD_TIMEOUT_MS 2000

static uint16_t rd16(const uint8_t *p)
{
    return (uint16_t)(p[0] | (p[1] << 8));
}

static uint32_t rd24(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16);
}

void hci_eir_parse(const uint8_t *eir, size_t len, hci_inquiry_result_t *r)
{
    if (!eir || !r)
        return;
    size_t i = 0u;
    while (i < len)
    {
        const size_t flen = eir[i];
        if (flen == 0u || i + 1u + flen > len)
            break; /* end of significant part, or truncated */
        const uint8_t type = eir[i + 1u];
        const uint8_t *data = eir + i + 2u;
        const size_t dlen = flen - 1u;
        if (type == HCI_EIR_NAME_COMPLETE ||
            (type == HCI_EIR_NAME_SHORT && !r->name_complete))
        {
            size_t n = dlen < HCI_NAME_MAX ? dlen : HCI_NAME_MAX;
            memcpy(r->name, data, n);
            r->name[n] = '\0';
            r->name_valid = r->name[0] != '\0';
            r->name_complete = r->name_valid && type == HCI_EIR_NAME_COMPLETE;
        }
        else if (type == HCI_EIR_TX_POWER && dlen >= 1u)
        {
            r->tx_power = (int8_t)data[0];
            r->tx_power_valid = 1u;
        }
        i += 1u + flen;
    }
}

size_t hci_inquiry_parse(uint8_t code, const uint8_t *params, size_t len,
                         hci_inquiry_result_t *out, size_t max)
{
    if (!params || !out || len < 1u)
        return 0u;
    const size_t num = params[0];
    if (num == 0u)
        return 0u;
    const uint8_t *p = params + 1;
    const size_t body = len - 1u;
    size_t stride;
    switch (code)
    {
    case HCI_EV_INQUIRY_RESULT:
        stride = 14u; /* addr, rep mode, period mode, scan mode, CoD, clock offset */
        break;
    case HCI_EV_INQUIRY_RESULT_RSSI:
        /* Some controllers keep the obsolete scan-mode byte (15 bytes per
         * result, as the kernel also accepts). */
        stride = (body / num == 15u) ? 15u : 14u;
        break;
    case HCI_EV_EXT_INQUIRY_RESULT:
        stride = 15u; /* + 240 bytes of EIR; always one result */
        break;
    default:
        return 0u;
    }
    if (body < num * stride)
        return 0u;

    size_t n = 0u;
    for (size_t i = 0; i < num && n < max; i++)
    {
        const uint8_t *q = p + i * stride;
        hci_inquiry_result_t *r = &out[n++];
        memset(r, 0, sizeof(*r));
        memcpy(r->bdaddr.b, q, 6);
        r->pscan_rep_mode = q[6];
        switch (code)
        {
        case HCI_EV_INQUIRY_RESULT:
            r->cod = rd24(q + 9);
            r->clock_offset = rd16(q + 12) & 0x7FFFu;
            break;
        case HCI_EV_INQUIRY_RESULT_RSSI:
        {
            const size_t c = stride == 15u ? 9u : 8u; /* CoD offset */
            r->cod = rd24(q + c);
            r->clock_offset = rd16(q + c + 3u) & 0x7FFFu;
            r->rssi = (int8_t)q[c + 5u];
            r->rssi_valid = 1u;
            break;
        }
        case HCI_EV_EXT_INQUIRY_RESULT:
            r->cod = rd24(q + 8);
            r->clock_offset = rd16(q + 11) & 0x7FFFu;
            r->rssi = (int8_t)q[13];
            r->rssi_valid = 1u;
            hci_eir_parse(q + 14, body - 14u, r);
            break;
        }
        if (code == HCI_EV_EXT_INQUIRY_RESULT)
            break; /* the EIR fills the rest of the event */
    }
    return n;
}

/* ---- Running an inquiry ------------------------------------------------ */

typedef struct {
    hci_inquiry_result_fn cb;
    void *cb_user;
    int complete;
    uint8_t complete_status;
} inq_ctx_t;

/* Deliver results while the read buffer is live; match on Inquiry Complete. */
static int match_inquiry(const hci_event_t *ev, void *user)
{
    inq_ctx_t *c = (inq_ctx_t *)user;
    if (ev->code == HCI_EV_INQUIRY_COMPLETE)
    {
        c->complete = 1;
        c->complete_status = ev->status;
        return 1;
    }
    hci_inquiry_result_t res[HCI_INQUIRY_MAX_PER_EVENT];
    size_t n = hci_inquiry_parse(ev->code, ev->params, ev->params_len, res,
                                 HCI_INQUIRY_MAX_PER_EVENT);
    for (size_t i = 0; i < n; i++)
        if (c->cb)
            c->cb(c->cb_user, &res[i]);
    return 0;
}

static double mono_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec * 1e3 + (double)ts.tv_nsec / 1e6;
}

uint8_t hci_inquiry_run(int fd, uint8_t length, int (*cancelled)(void *user),
                        void *cancel_user, hci_inquiry_result_fn cb, void *cb_user,
                        int *was_cancelled)
{
    if (was_cancelled)
        *was_cancelled = 0;
    if (length == 0u)
        length = HCI_INQUIRY_DEFAULT_LENGTH;
    if (length > HCI_INQUIRY_MAX_LENGTH)
        length = HCI_INQUIRY_MAX_LENGTH;

    uint8_t cp[5];
    cp[0] = (uint8_t)(HCI_INQUIRY_GIAC & 0xFFu);
    cp[1] = (uint8_t)((HCI_INQUIRY_GIAC >> 8) & 0xFFu);
    cp[2] = (uint8_t)((HCI_INQUIRY_GIAC >> 16) & 0xFFu);
    cp[3] = length;
    cp[4] = 0u; /* unlimited responses */
    uint8_t st = hci_command_sync(fd, HCI_OP_INQUIRY, cp, sizeof(cp), CMD_TIMEOUT_MS, NULL);
    if (st != 0u)
        return st;

    inq_ctx_t ctx = {.cb = cb, .cb_user = cb_user};
    const double deadline = mono_ms() + (double)length * HCI_INQUIRY_UNIT_MS +
                            COMPLETE_MARGIN_MS;
    for (;;)
    {
        if (cancelled && cancelled(cancel_user))
        {
            /* No Inquiry Complete follows a cancel; its Command Complete
             * ends it. */
            hci_command_sync(fd, HCI_OP_INQUIRY_CANCEL, NULL, 0, CMD_TIMEOUT_MS, NULL);
            if (was_cancelled)
                *was_cancelled = 1;
            return 0u;
        }
        if (mono_ms() >= deadline)
        {
            hci_command_sync(fd, HCI_OP_INQUIRY_CANCEL, NULL, 0, CMD_TIMEOUT_MS, NULL);
            return HCI_STATUS_LOCAL_TIMEOUT;
        }
        hci_event_t ev;
        int r = hci_wait_event(fd, POLL_SLICE_MS, match_inquiry, &ctx, &ev);
        if (r < 0)
            return HCI_STATUS_LOCAL_IO;
        if (ctx.complete)
            return ctx.complete_status;
    }
}

/* Read Inquiry Mode's return parameters only live inside the wait: copy
 * them out in the match callback. */
typedef struct {
    int mode;
} inq_mode_ctx_t;

static int match_read_mode(const hci_event_t *ev, void *user)
{
    if (ev->code != HCI_EV_CMD_COMPLETE || ev->opcode != HCI_OP_READ_INQUIRY_MODE)
        return 0;
    inq_mode_ctx_t *c = (inq_mode_ctx_t *)user;
    c->mode = ev->ret_len >= 2u && ev->ret[0] == 0u ? ev->ret[1] : -1;
    return 1;
}

int hci_read_inquiry_mode(int fd)
{
    if (hci_send_command(fd, HCI_OP_READ_INQUIRY_MODE, NULL, 0) != 0)
        return -1;
    inq_mode_ctx_t c = {.mode = -1};
    hci_event_t ev;
    if (hci_wait_event(fd, CMD_TIMEOUT_MS, match_read_mode, &c, &ev) != 1)
        return -1;
    return c.mode;
}

uint8_t hci_write_inquiry_mode(int fd, uint8_t mode)
{
    return hci_command_sync(fd, HCI_OP_WRITE_INQUIRY_MODE, &mode, 1, CMD_TIMEOUT_MS, NULL);
}
