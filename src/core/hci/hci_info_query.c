/**
 * @file hci_info_query.c
 * @brief Remote identity query (see hci_info_query.h).
 */

#include "hci_info_query.h"

#include <string.h>
#include <time.h>

/* Page scan repetition mode R2 / no clock offset, as hcitool uses: the
 * target is in a connection, so its page scan interval is unknown. */
#define PSCAN_REP_MODE 0x02u
/* DM1 DH1 DM3 DH3 DM5 DH5 (EDR bits left as "may use"). */
#define ACL_PKT_TYPES 0xCC18u
#define DISCONNECT_REASON 0x13u /* remote user terminated connection */
#define WAIT_SLICE_MS 250

void hci_query_opts_default(hci_query_opts_t *o)
{
    if (!o)
        return;
    memset(o, 0, sizeof(*o));
    o->name_timeout_ms = 15000;
    o->conn_timeout_ms = 20000;
    o->cmd_timeout_ms = 10000;
    o->role_switch_cycles = 3;
    o->role_hold_ms = 200;
}

static int has_ext_pages(const hci_remote_info_t *info)
{
    return (info->pages_valid & 1u) &&
           (info->features[0][HCI_LMP_EXT_FEATURES_BYTE] & HCI_LMP_EXT_FEATURES_BIT);
}

/* Highest extended page this query reads. */
static unsigned int last_page(const hci_remote_info_t *info)
{
    unsigned int m = info->max_page;
    return m < HCI_INFO_MAX_PAGES - 1u ? m : HCI_INFO_MAX_PAGES - 1u;
}

uint32_t hci_info_apply_event(hci_remote_info_t *info, const hci_event_t *ev)
{
    if (!info || !ev || ev->status != 0u)
        return 0u;
    switch (ev->code)
    {
    case HCI_EV_REMOTE_NAME:
        memcpy(info->name, ev->name, sizeof(info->name));
        info->name[HCI_NAME_MAX] = '\0';
        info->done |= HCI_INFO_NAME;
        return HCI_INFO_NAME;
    case HCI_EV_REMOTE_FEATURES:
        memcpy(info->features[0], ev->features, 8);
        info->pages_valid |= 1u;
        info->done |= HCI_INFO_FEATURES;
        if (!has_ext_pages(info))
            info->done |= HCI_INFO_EXT_FEATURES; /* nothing more to read */
        return HCI_INFO_FEATURES;
    case HCI_EV_REMOTE_VERSION:
        info->lmp_version = ev->lmp_version;
        info->manufacturer = ev->manufacturer;
        info->lmp_subversion = ev->lmp_subversion;
        info->done |= HCI_INFO_VERSION;
        return HCI_INFO_VERSION;
    case HCI_EV_REMOTE_EXT_FEATURES:
        info->max_page = ev->max_page;
        if (ev->page < HCI_INFO_MAX_PAGES)
        {
            memcpy(info->features[ev->page], ev->features, 8);
            info->pages_valid |= (uint8_t)(1u << ev->page);
        }
        if (ev->page >= last_page(info))
        {
            info->done |= HCI_INFO_EXT_FEATURES;
            return HCI_INFO_EXT_FEATURES;
        }
        return 0u;
    default:
        return 0u;
    }
}

uint32_t hci_info_missing(const hci_remote_info_t *info)
{
    if (!info)
        return HCI_INFO_ALL;
    return HCI_INFO_ALL & ~info->done;
}

/* ---- Query ------------------------------------------------------------- */

typedef struct {
    uint8_t code;
    int by_addr;             /* match bdaddr (else handle) */
    hci_bdaddr_t addr;
    uint16_t handle;
    int page;                /* -1 = any */
} wait_spec_t;

static int match_spec(const hci_event_t *ev, void *user)
{
    const wait_spec_t *w = (const wait_spec_t *)user;
    if (ev->code != w->code)
        return 0;
    /* LAP+UAP only: a controller that learned the real NAP from the
     * remote's FHS may report the full address instead of the one paged. */
    if (w->by_addr)
        return memcmp(ev->bdaddr.b, w->addr.b, 4) == 0;
    if (ev->handle != w->handle)
        return 0;
    return w->page < 0 || ev->page == (uint8_t)w->page;
}

/* Wait in slices so a cancel request is noticed promptly. 1 = matched,
 * 0 = timeout, -1 = error or cancelled. */
static int wait_for(int fd, const hci_query_opts_t *o, int timeout_ms,
                    wait_spec_t *w, hci_event_t *ev)
{
    int left = timeout_ms;
    while (left > 0)
    {
        if (o->cancelled && o->cancelled(o->user))
            return -1;
        int slice = left < WAIT_SLICE_MS ? left : WAIT_SLICE_MS;
        int r = hci_wait_event(fd, slice, match_spec, w, ev);
        if (r != 0)
            return r;
        left -= slice;
    }
    return 0;
}

/* An event address for our target (same LAP+UAP) with a NAP: the driver
 * knows the full address. */
static void note_addr(hci_remote_info_t *info, const hci_bdaddr_t *paged,
                      const hci_event_t *ev)
{
    const uint8_t *b = ev->bdaddr.b;
    if (ev->status == 0u && memcmp(b, paged->b, 4) == 0 && (b[4] | b[5]) != 0u &&
        memcmp(b + 4, paged->b + 4, 2) != 0)
    {
        info->full_addr = ev->bdaddr;
        info->full_addr_valid = 1u;
    }
}

uint32_t hci_info_note_addr(hci_remote_info_t *info, const hci_bdaddr_t *paged,
                            const hci_event_t *ev)
{
    if (!info || !paged || !ev)
        return 0u;
    note_addr(info, paged, ev);
    return info->full_addr_valid;
}

static void note_failure(hci_remote_info_t *info, uint32_t step, uint8_t status)
{
    info->last_status = status;
    info->last_failed_step = step;
}

static int cancelled(const hci_query_opts_t *o)
{
    return o->cancelled && o->cancelled(o->user);
}

/* Issue a command that completes with an event, wait for that event and
 * merge it. Returns the controller/local status (0 = merged). */
static uint8_t run_step(int fd, const hci_query_opts_t *o, uint16_t opcode,
                        const uint8_t *params, uint8_t plen, int timeout_ms,
                        wait_spec_t *w, hci_remote_info_t *info,
                        hci_event_t *ev)
{
    uint8_t st = hci_command_sync(fd, opcode, params, plen, o->cmd_timeout_ms, ev);
    if (st != 0u)
        return st;
    int r = wait_for(fd, o, timeout_ms, w, ev);
    if (r < 0)
        return HCI_STATUS_LOCAL_IO;
    if (r == 0)
        return HCI_STATUS_LOCAL_TIMEOUT;
    if (ev->status != 0u)
        return ev->status;
    hci_info_apply_event(info, ev);
    return 0u;
}

static void put16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)(v >> 8);
}

static uint8_t do_name(int fd, const hci_bdaddr_t *addr, const hci_query_opts_t *o,
                       hci_remote_info_t *info, hci_event_t *ev)
{
    uint8_t p[10];
    memcpy(p, addr->b, 6);
    p[6] = PSCAN_REP_MODE;
    p[7] = 0u;
    put16(p + 8, 0u);
    wait_spec_t w = {.code = HCI_EV_REMOTE_NAME, .by_addr = 1, .addr = *addr, .page = -1};
    uint8_t st = run_step(fd, o, HCI_OP_REMOTE_NAME_REQ, p, sizeof(p),
                          o->name_timeout_ms, &w, info, ev);
    if (st == 0u)
        note_addr(info, addr, ev);
    if (st == HCI_STATUS_LOCAL_TIMEOUT || (st == HCI_STATUS_LOCAL_IO && cancelled(o)))
        hci_command_sync(fd, HCI_OP_REMOTE_NAME_CANCEL, addr->b, 6, 1000, NULL);
    return st;
}

/* Create an ACL link; returns the handle or -1 (status in *st). */
static int do_connect(int fd, const hci_bdaddr_t *addr, const hci_query_opts_t *o,
                      hci_event_t *ev, uint8_t *st)
{
    uint8_t p[13];
    memcpy(p, addr->b, 6);
    put16(p + 6, ACL_PKT_TYPES);
    p[8] = PSCAN_REP_MODE;
    p[9] = 0u;
    put16(p + 10, 0u);
    p[12] = 0x01u; /* allow role switch */
    *st = hci_command_sync(fd, HCI_OP_CREATE_CONN, p, sizeof(p), o->cmd_timeout_ms, ev);
    if (*st != 0u)
        return -1;
    wait_spec_t w = {.code = HCI_EV_CONN_COMPLETE, .by_addr = 1, .addr = *addr, .page = -1};
    int r = wait_for(fd, o, o->conn_timeout_ms, &w, ev);
    if (r <= 0)
    {
        *st = r == 0 ? HCI_STATUS_LOCAL_TIMEOUT : HCI_STATUS_LOCAL_IO;
        hci_command_sync(fd, HCI_OP_CREATE_CONN_CANCEL, addr->b, 6, 1000, NULL);
        /* The page ends with a Connection Complete either way; it may
         * still have succeeded (raced the cancel): then the link is ours
         * to use and to disconnect. */
        if (hci_wait_event(fd, 3000, match_spec, &w, ev) == 1 && ev->status == 0u)
        {
            *st = 0u;
            return (int)ev->handle;
        }
        return -1;
    }
    *st = ev->status;
    return ev->status == 0u ? (int)ev->handle : -1;
}

/* Free the kernel object our Create Connection left for @p addr, if any
 * (see hci_conn_is_leftover()): a Disconnect on its placeholder handle is
 * rejected by the controller, and the kernel's handler for that rejection
 * deletes the object it finds by that handle. No real link can match. */
static void release_leftover(int fd, const hci_bdaddr_t *addr, const hci_query_opts_t *o)
{
    hci_conn_entry_t c;
    if (hci_conn_lookup(fd, addr, &c) != 0 || !hci_conn_is_leftover(&c))
        return;
    uint8_t dp[3];
    put16(dp, c.handle);
    dp[2] = DISCONNECT_REASON;
    hci_event_t ev;
    hci_command_sync(fd, HCI_OP_DISCONNECT, dp, 3, o->cmd_timeout_ms, &ev);
}

static void sleep_ms(int ms)
{
    struct timespec ts = {ms / 1000, (long)(ms % 1000) * 1000000L};
    nanosleep(&ts, NULL);
}

/* Our current role on @p handle (HCI_ROLE_*), or -1. */
static int our_role(int fd, uint16_t handle, const hci_query_opts_t *o)
{
    uint8_t hp[2];
    put16(hp, handle);
    hci_event_t ev;
    if (hci_command_sync(fd, HCI_OP_ROLE_DISCOVERY, hp, 2, o->cmd_timeout_ms, &ev) != 0u ||
        ev.ret_len < 4u)
        return -1;
    return ev.ret[3];
}

/* Switch our role to @p role and wait for Role Change. 0 = switched. */
static uint8_t switch_role(int fd, const hci_bdaddr_t *addr, uint8_t role,
                           const hci_query_opts_t *o, hci_event_t *ev)
{
    uint8_t p[7];
    memcpy(p, addr->b, 6);
    p[6] = role;
    uint8_t st = hci_command_sync(fd, HCI_OP_SWITCH_ROLE, p, sizeof(p), o->cmd_timeout_ms, ev);
    if (st != 0u)
        return st;
    wait_spec_t w = {.code = HCI_EV_ROLE_CHANGE, .by_addr = 1, .addr = *addr, .page = -1};
    int r = wait_for(fd, o, o->cmd_timeout_ms, &w, ev);
    if (r < 0)
        return HCI_STATUS_LOCAL_IO;
    if (r == 0)
        return HCI_STATUS_LOCAL_TIMEOUT;
    if (ev->status != 0u)
        return ev->status;
    return ev->role == role ? 0u : HCI_STATUS_LOCAL_IO;
}

/* Role-switch cycles on @p handle: each switch that hands the remote the
 * master role makes it send an FHS. Returns the number of such switches
 * (a remote-initiated one found already in place counts once). */
static unsigned int provoke_fhs(int fd, const hci_bdaddr_t *addr, uint16_t handle,
                                const hci_query_opts_t *o, hci_remote_info_t *info)
{
    hci_event_t ev;
    unsigned int provoked = 0u;
    int role = our_role(fd, handle, o);
    if (role == HCI_ROLE_PERIPHERAL)
        provoked++; /* the remote already switched (and sent its FHS) */
    for (int cycle = 0; cycle < o->role_switch_cycles && !cancelled(o); cycle++)
    {
        if (role == HCI_ROLE_PERIPHERAL)
        {
            if (provoked >= (unsigned int)o->role_switch_cycles)
                break;
            /* Take the master role back so the next switch sends another. */
            sleep_ms(o->role_hold_ms);
            uint8_t st = switch_role(fd, addr, HCI_ROLE_CENTRAL, o, &ev);
            if (st != 0u)
            {
                /* Phones (e.g. iPhone) take the master role during setup
                 * and refuse to give it back (0x21): one FHS per
                 * connection, which we already got. Not a failure. */
                if (st != HCI_STATUS_ROLE_CHANGE_NOT_ALLOWED)
                    note_failure(info, HCI_INFO_ROLE_SWITCH, st);
                break;
            }
            role = HCI_ROLE_CENTRAL;
        }
        sleep_ms(o->role_hold_ms);
        uint8_t st = switch_role(fd, addr, HCI_ROLE_PERIPHERAL, o, &ev);
        if (st != 0u)
        {
            note_failure(info, HCI_INFO_ROLE_SWITCH, st);
            break;
        }
        /* The remote just sent us its FHS: if the controller reports the
         * address it learned there, that is the full one. */
        note_addr(info, addr, &ev);
        role = HCI_ROLE_PERIPHERAL;
        provoked++;
    }
    return provoked;
}

uint32_t hci_query_info(int fd, int dev_id, const hci_bdaddr_t *addr,
                        uint32_t want, int allow_acl,
                        const hci_query_opts_t *opts, hci_remote_info_t *info)
{
    if (fd < 0 || !addr || !info)
        return 0u;
    hci_query_opts_t defaults;
    if (!opts)
    {
        hci_query_opts_default(&defaults);
        opts = &defaults;
    }
    const uint32_t before = info->done;
    want &= ~info->done | HCI_INFO_ROLE_SWITCH;
    uint32_t extra = 0u;
    hci_event_t ev;
    uint8_t st;

    /* ACL first when needed: the name request then rides the existing link
     * (no second page). */
    int handle = -1, created = 0, paged = 0;
    if ((want & HCI_INFO_PRIVILEGED_STEPS) != 0u)
    {
        handle = hci_find_acl_handle(fd, dev_id, addr);
        if (handle < 0 && allow_acl && !cancelled(opts))
        {
            paged = 1;
            handle = do_connect(fd, addr, opts, &ev, &st);
            if (handle >= 0)
            {
                created = 1;
                note_addr(info, addr, &ev);
            }
            else
                note_failure(info, HCI_INFO_FEATURES, st);
        }
    }

    if ((want & HCI_INFO_NAME) && !cancelled(opts))
    {
        st = do_name(fd, addr, opts, info, &ev);
        if (st != 0u)
            note_failure(info, HCI_INFO_NAME, st);
    }

    if (handle >= 0)
    {
        uint8_t hp[3];
        put16(hp, (uint16_t)handle);
        wait_spec_t w = {.by_addr = 0, .handle = (uint16_t)handle, .page = -1};

        if ((want & HCI_INFO_VERSION) && !cancelled(opts))
        {
            w.code = HCI_EV_REMOTE_VERSION;
            st = run_step(fd, opts, HCI_OP_READ_REMOTE_VERSION, hp, 2,
                          opts->cmd_timeout_ms, &w, info, &ev);
            if (st != 0u)
                note_failure(info, HCI_INFO_VERSION, st);
        }
        if ((want & HCI_INFO_FEATURES) && !cancelled(opts))
        {
            w.code = HCI_EV_REMOTE_FEATURES;
            st = run_step(fd, opts, HCI_OP_READ_REMOTE_FEATURES, hp, 2,
                          opts->cmd_timeout_ms, &w, info, &ev);
            if (st != 0u)
                note_failure(info, HCI_INFO_FEATURES, st);
        }
        if ((want & HCI_INFO_EXT_FEATURES) && has_ext_pages(info))
        {
            /* Page 1 first; the reply tells us the remote's max page. */
            for (unsigned int page = 1u;
                 page < HCI_INFO_MAX_PAGES && !(info->done & HCI_INFO_EXT_FEATURES) &&
                 !cancelled(opts);
                 page++)
            {
                if ((info->pages_valid & (1u << page)) && page < last_page(info))
                    continue;
                hp[2] = (uint8_t)page;
                w.code = HCI_EV_REMOTE_EXT_FEATURES;
                w.page = (int)page;
                st = run_step(fd, opts, HCI_OP_READ_REMOTE_EXT_FEAT, hp, 3,
                              opts->cmd_timeout_ms, &w, info, &ev);
                if (st != 0u)
                {
                    note_failure(info, HCI_INFO_EXT_FEATURES, st);
                    break;
                }
                if (info->max_page < page + 1u)
                    info->done |= HCI_INFO_EXT_FEATURES;
            }
        }

        /* Only on a link this query owns: switching roles on someone
         * else's connection (e.g. a paired headset) could disturb it. */
        if ((want & HCI_INFO_ROLE_SWITCH) && created && !cancelled(opts))
        {
            unsigned int n = provoke_fhs(fd, addr, (uint16_t)handle, opts, info);
            info->role_switches += n;
            if (n > 0u)
                extra |= HCI_INFO_ROLE_SWITCH;
        }

        if (created)
        {
            uint8_t dp[3];
            put16(dp, (uint16_t)handle);
            dp[2] = DISCONNECT_REASON;
            if (hci_command_sync(fd, HCI_OP_DISCONNECT, dp, 3, opts->cmd_timeout_ms,
                                 &ev) == 0u)
            {
                wait_spec_t dw = {.code = HCI_EV_DISCONN_COMPLETE, .by_addr = 0,
                                  .handle = (uint16_t)handle, .page = -1};
                hci_wait_event(fd, 2000, match_spec, &dw, &ev);
            }
        }
    }
    else if ((want & HCI_INFO_PRIVILEGED_STEPS) != 0u && !allow_acl &&
             info->last_status == 0u)
    {
        note_failure(info, HCI_INFO_FEATURES, 0x0Cu); /* not permitted here */
    }

    /* Done with any link we paged for: leave no kernel object behind. */
    if (paged)
        release_leftover(fd, addr, opts);

    return (info->done & ~before) | extra;
}
