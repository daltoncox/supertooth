/**
 * @file hci_raw.c
 * @brief Raw HCI socket access (see hci_raw.h).
 */

#include "hci_raw.h"

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#ifdef __linux__
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

#define HCI_COMMAND_PKT 0x01u
#define HCI_EVENT_PKT   0x04u

static uint16_t rd16(const uint8_t *p)
{
    return (uint16_t)(p[0] | (p[1] << 8));
}

hci_bdaddr_t hci_bdaddr_make(uint32_t lap, uint8_t uap, uint16_t nap)
{
    hci_bdaddr_t a;
    a.b[0] = (uint8_t)(lap & 0xFFu);
    a.b[1] = (uint8_t)((lap >> 8) & 0xFFu);
    a.b[2] = (uint8_t)((lap >> 16) & 0xFFu);
    a.b[3] = uap;
    a.b[4] = (uint8_t)(nap & 0xFFu);
    a.b[5] = (uint8_t)(nap >> 8);
    return a;
}

void hci_bdaddr_format(const hci_bdaddr_t *a, char *buf, size_t len)
{
    if (!buf || len == 0u)
        return;
    if (!a)
    {
        buf[0] = '\0';
        return;
    }
    snprintf(buf, len, "%02X:%02X:%02X:%02X:%02X:%02X", a->b[5], a->b[4],
             a->b[3], a->b[2], a->b[1], a->b[0]);
}

/* ---- Packets ---------------------------------------------------------- */

size_t hci_build_command(uint16_t opcode, const void *params, uint8_t plen,
                         uint8_t *out, size_t out_len)
{
    size_t n = 4u + plen;
    if (!out || out_len < n || (plen && !params))
        return 0u;
    out[0] = HCI_COMMAND_PKT;
    out[1] = (uint8_t)(opcode & 0xFFu);
    out[2] = (uint8_t)(opcode >> 8);
    out[3] = plen;
    if (plen)
        memcpy(out + 4, params, plen);
    return n;
}

int hci_parse_event(const uint8_t *pkt, size_t len, hci_event_t *ev)
{
    if (!pkt || !ev || len < 3u || pkt[0] != HCI_EVENT_PKT)
        return -1;
    const uint8_t code = pkt[1];
    const size_t plen = pkt[2];
    if (len < 3u + plen)
        return -1;
    const uint8_t *p = pkt + 3;

    memset(ev, 0, sizeof(*ev));
    ev->code = code;
    switch (code)
    {
    case HCI_EV_CMD_STATUS:
        if (plen < 4u)
            return -1;
        ev->status = p[0];
        ev->opcode = rd16(p + 2);
        break;
    case HCI_EV_CMD_COMPLETE:
        if (plen < 3u)
            return -1;
        ev->opcode = rd16(p + 1);
        ev->ret = p + 3;
        ev->ret_len = plen - 3u;
        ev->status = ev->ret_len ? p[3] : 0u;
        break;
    case HCI_EV_CONN_COMPLETE:
        if (plen < 11u)
            return -1;
        ev->status = p[0];
        ev->handle = rd16(p + 1) & 0x0FFFu;
        memcpy(ev->bdaddr.b, p + 3, 6);
        ev->link_type = p[9];
        break;
    case HCI_EV_DISCONN_COMPLETE:
        if (plen < 4u)
            return -1;
        ev->status = p[0];
        ev->handle = rd16(p + 1) & 0x0FFFu;
        break;
    case HCI_EV_REMOTE_NAME:
    {
        if (plen < 7u)
            return -1;
        ev->status = p[0];
        memcpy(ev->bdaddr.b, p + 1, 6);
        size_t n = plen - 7u;
        if (n > HCI_NAME_MAX)
            n = HCI_NAME_MAX;
        memcpy(ev->name, p + 7, n);
        ev->name[n] = '\0'; /* the field is NUL-padded; strlen stops early */
        break;
    }
    case HCI_EV_REMOTE_FEATURES:
        if (plen < 11u)
            return -1;
        ev->status = p[0];
        ev->handle = rd16(p + 1) & 0x0FFFu;
        memcpy(ev->features, p + 3, 8);
        break;
    case HCI_EV_REMOTE_VERSION:
        if (plen < 8u)
            return -1;
        ev->status = p[0];
        ev->handle = rd16(p + 1) & 0x0FFFu;
        ev->lmp_version = p[3];
        ev->manufacturer = rd16(p + 4);
        ev->lmp_subversion = rd16(p + 6);
        break;
    case HCI_EV_REMOTE_EXT_FEATURES:
        if (plen < 13u)
            return -1;
        ev->status = p[0];
        ev->handle = rd16(p + 1) & 0x0FFFu;
        ev->page = p[3];
        ev->max_page = p[4];
        memcpy(ev->features, p + 5, 8);
        break;
    default:
        break; /* recognized as an event; no fields decoded */
    }
    return 0;
}

int hci_parse_dev(const char *arg)
{
    if (!arg)
        return -1;
    if (strncmp(arg, "hci", 3) == 0)
        arg += 3;
    if (*arg < '0' || *arg > '9')
        return -1;
    char *end = NULL;
    long v = strtol(arg, &end, 10);
    if (!end || *end != '\0' || v < 0 || v > 0xFFFF)
        return -1;
    return (int)v;
}

const char *hci_status_str(uint8_t status)
{
    switch (status)
    {
    case 0x00: return "Success";
    case 0x02: return "Unknown Connection Identifier";
    case 0x04: return "Page Timeout";
    case 0x05: return "Authentication Failure";
    case 0x07: return "Memory Capacity Exceeded";
    case 0x08: return "Connection Timeout";
    case 0x09: return "Connection Limit Exceeded";
    case 0x0B: return "Connection Already Exists";
    case 0x0C: return "Command Disallowed";
    case 0x0D: return "Rejected: Limited Resources";
    case 0x0E: return "Rejected: Security Reasons";
    case 0x0F: return "Rejected: Unacceptable BD_ADDR";
    case 0x10: return "Connection Accept Timeout";
    case 0x11: return "Unsupported Feature or Parameter";
    case 0x12: return "Invalid HCI Command Parameters";
    case 0x13: return "Remote User Terminated Connection";
    case 0x16: return "Connection Terminated by Local Host";
    case 0x1A: return "Unsupported Remote Feature";
    case 0x1F: return "Unspecified Error";
    case 0x22: return "LMP Response Timeout";
    case 0x28: return "Instant Passed";
    case 0x3E: return "Connection Failed to be Established";
    case HCI_STATUS_LOCAL_TIMEOUT: return "Timed out";
    case HCI_STATUS_LOCAL_IO: return "HCI socket error";
    default: return "HCI error";
    }
}

#ifdef __linux__

/* ---- Kernel ABI (include/net/bluetooth/hci_sock.h, hci.h) -------------- */

#define ST_AF_BLUETOOTH     31
#define ST_BTPROTO_HCI      1
#define ST_SOL_HCI          0
#define ST_HCI_FILTER       2
#define ST_HCI_CHANNEL_RAW  0
#define ST_HCI_UP_FLAG      (1u << 0)
#define ST_ACL_LINK         1u

#define ST_HCIGETDEVLIST  _IOR('H', 210, int)
#define ST_HCIGETDEVINFO  _IOR('H', 211, int)
#define ST_HCIGETCONNINFO _IOR('H', 213, int)

struct st_sockaddr_hci {
    sa_family_t hci_family;
    unsigned short hci_dev;
    unsigned short hci_channel;
};

struct st_hci_filter {
    uint32_t type_mask;
    uint32_t event_mask[2];
    uint16_t opcode;
};

struct st_hci_dev_req {
    uint16_t dev_id;
    uint32_t dev_opt;
};

struct st_hci_dev_list_req {
    uint16_t dev_num;
    struct st_hci_dev_req dev_req[HCI_MAX_ADAPTERS];
};

struct st_hci_dev_stats {
    uint32_t err_rx, err_tx, cmd_tx, evt_rx, acl_tx, acl_rx, sco_tx, sco_rx,
        byte_rx, byte_tx;
};

struct st_hci_dev_info {
    uint16_t dev_id;
    char name[8];
    hci_bdaddr_t bdaddr;
    uint32_t flags;
    uint8_t type;
    uint8_t features[8];
    uint32_t pkt_type;
    uint32_t link_policy;
    uint32_t link_mode;
    uint16_t acl_mtu;
    uint16_t acl_pkts;
    uint16_t sco_mtu;
    uint16_t sco_pkts;
    struct st_hci_dev_stats stat;
};

struct st_hci_conn_info {
    uint16_t handle;
    hci_bdaddr_t bdaddr;
    uint8_t type;
    uint8_t out;
    uint16_t state;
    uint32_t link_mode;
};

struct st_hci_conn_info_req {
    hci_bdaddr_t bdaddr;
    uint8_t type;
    struct st_hci_conn_info conn_info; /* kernel: flexible array, same offset */
};

static double mono_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec * 1e3 + (double)ts.tv_nsec / 1e6;
}

int hci_list_adapters(hci_adapter_t *out, size_t max)
{
    int s = socket(ST_AF_BLUETOOTH, SOCK_RAW | SOCK_CLOEXEC, ST_BTPROTO_HCI);
    if (s < 0)
        return -1;
    struct st_hci_dev_list_req dl;
    memset(&dl, 0, sizeof(dl));
    dl.dev_num = HCI_MAX_ADAPTERS;
    if (ioctl(s, ST_HCIGETDEVLIST, &dl) < 0)
    {
        close(s);
        return -1;
    }
    size_t n = 0u;
    for (unsigned int i = 0; i < dl.dev_num && i < HCI_MAX_ADAPTERS && n < max; i++)
    {
        struct st_hci_dev_info di;
        memset(&di, 0, sizeof(di));
        di.dev_id = dl.dev_req[i].dev_id;
        if (ioctl(s, ST_HCIGETDEVINFO, &di) < 0)
            continue;
        hci_adapter_t *a = &out[n++];
        memset(a, 0, sizeof(*a));
        a->dev_id = di.dev_id;
        memcpy(a->name, di.name, sizeof(a->name) - 1u);
        a->bdaddr = di.bdaddr;
        a->up = (di.flags & ST_HCI_UP_FLAG) != 0u;
    }
    close(s);
    return (int)n;
}

int hci_read_local_name(int dev_id, char *out, size_t len)
{
    if (!out || len == 0u)
        return -1;
    out[0] = '\0';
    int fd = hci_open_dev(dev_id);
    if (fd < 0)
        return -1;
    hci_event_t ev;
    uint8_t st = hci_command_sync(fd, HCI_OP_READ_LOCAL_NAME, NULL, 0, 1000, &ev);
    hci_close_dev(fd);
    if (st != 0u || ev.ret_len < 2u)
        return -1;
    size_t n = ev.ret_len - 1u; /* NUL-padded name after the status byte */
    if (n > HCI_NAME_MAX)
        n = HCI_NAME_MAX;
    size_t k = 0u;
    while (k < n && k + 1u < len && ev.ret[1u + k] != 0u)
    {
        out[k] = (char)ev.ret[1u + k];
        k++;
    }
    out[k] = '\0';
    return 0;
}

int hci_open_dev(int dev_id)
{
    if (dev_id < 0)
    {
        errno = ENODEV;
        return -1;
    }
    int fd = socket(ST_AF_BLUETOOTH, SOCK_RAW | SOCK_CLOEXEC, ST_BTPROTO_HCI);
    if (fd < 0)
        return -1;
    struct st_sockaddr_hci addr;
    memset(&addr, 0, sizeof(addr));
    addr.hci_family = ST_AF_BLUETOOTH;
    addr.hci_dev = (unsigned short)dev_id;
    addr.hci_channel = ST_HCI_CHANNEL_RAW;
    if (bind(fd, (struct sockaddr *)&addr, sizeof(addr)) < 0)
    {
        int e = errno;
        close(fd);
        errno = e;
        return -1;
    }
    struct st_hci_filter f;
    memset(&f, 0, sizeof(f));
    f.type_mask = 1u << HCI_EVENT_PKT;
    f.event_mask[0] = 0xFFFFFFFFu;
    f.event_mask[1] = 0xFFFFFFFFu;
    if (setsockopt(fd, ST_SOL_HCI, ST_HCI_FILTER, &f, sizeof(f)) < 0)
    {
        int e = errno;
        close(fd);
        errno = e;
        return -1;
    }
    return fd;
}

void hci_close_dev(int fd)
{
    if (fd >= 0)
        close(fd);
}

int hci_send_command(int fd, uint16_t opcode, const void *params, uint8_t plen)
{
    uint8_t pkt[4u + 255u];
    size_t n = hci_build_command(opcode, params, plen, pkt, sizeof(pkt));
    if (n == 0u)
    {
        errno = EINVAL;
        return -1;
    }
    for (;;)
    {
        ssize_t w = write(fd, pkt, n);
        if (w == (ssize_t)n)
            return 0;
        if (w < 0 && (errno == EINTR || errno == EAGAIN))
            continue;
        if (w >= 0)
            errno = EIO;
        return -1;
    }
}

int hci_wait_event(int fd, int timeout_ms, hci_event_match_fn match,
                   void *user, hci_event_t *ev)
{
    uint8_t buf[260];
    const double deadline = mono_ms() + timeout_ms;
    for (;;)
    {
        int left = (int)(deadline - mono_ms());
        if (left <= 0)
            return 0;
        struct pollfd p = {.fd = fd, .events = POLLIN};
        int r = poll(&p, 1, left);
        if (r < 0)
        {
            if (errno == EINTR)
                continue;
            return -1;
        }
        if (r == 0)
            return 0;
        if (p.revents & (POLLERR | POLLHUP | POLLNVAL))
            return -1;
        ssize_t n = read(fd, buf, sizeof(buf));
        if (n < 0)
        {
            if (errno == EINTR || errno == EAGAIN)
                continue;
            return -1;
        }
        if (hci_parse_event(buf, (size_t)n, ev) != 0)
            continue;
        if (!match || match(ev, user))
            return 1;
    }
}

static int match_cmd_reply(const hci_event_t *ev, void *user)
{
    uint16_t op = *(const uint16_t *)user;
    return (ev->code == HCI_EV_CMD_STATUS || ev->code == HCI_EV_CMD_COMPLETE) &&
           ev->opcode == op;
}

uint8_t hci_command_sync(int fd, uint16_t opcode, const void *params,
                         uint8_t plen, int timeout_ms, hci_event_t *ev)
{
    hci_event_t local;
    if (!ev)
        ev = &local;
    if (hci_send_command(fd, opcode, params, plen) != 0)
        return HCI_STATUS_LOCAL_IO;
    int r = hci_wait_event(fd, timeout_ms, match_cmd_reply, &opcode, ev);
    if (r < 0)
        return HCI_STATUS_LOCAL_IO;
    if (r == 0)
        return HCI_STATUS_LOCAL_TIMEOUT;
    return ev->status;
}

int hci_find_acl_handle(int fd, int dev_id, const hci_bdaddr_t *a)
{
    (void)dev_id;
    struct st_hci_conn_info_req req;
    memset(&req, 0, sizeof(req));
    req.bdaddr = *a;
    req.type = ST_ACL_LINK;
    if (ioctl(fd, ST_HCIGETCONNINFO, &req) < 0)
        return -1;
    return req.conn_info.handle;
}

int hci_probe_adapter(int fd)
{
    /* Read BD_ADDR is on the kernel's unprivileged whitelist, so a reply
     * only proves the adapter answers; CAP_NET_RAW itself is checked by the
     * caller (hci_backend.c). */
    hci_event_t ev;
    uint8_t st = hci_command_sync(fd, HCI_OP_READ_BD_ADDR, NULL, 0, 2000, &ev);
    if (st == HCI_STATUS_LOCAL_IO)
        return errno ? errno : EIO;
    if (st == HCI_STATUS_LOCAL_TIMEOUT)
        return ETIMEDOUT;
    return st == 0u ? 0 : EIO;
}

#else /* !__linux__ */

int hci_list_adapters(hci_adapter_t *out, size_t max)
{
    (void)out;
    (void)max;
    return 0;
}

int hci_open_dev(int dev_id)
{
    (void)dev_id;
    errno = ENOSYS;
    return -1;
}

int hci_read_local_name(int dev_id, char *out, size_t len)
{
    (void)dev_id;
    if (out && len)
        out[0] = '\0';
    return -1;
}

void hci_close_dev(int fd) { (void)fd; }

int hci_send_command(int fd, uint16_t opcode, const void *params, uint8_t plen)
{
    (void)fd; (void)opcode; (void)params; (void)plen;
    errno = ENOSYS;
    return -1;
}

int hci_wait_event(int fd, int timeout_ms, hci_event_match_fn match,
                   void *user, hci_event_t *ev)
{
    (void)fd; (void)timeout_ms; (void)match; (void)user; (void)ev;
    return -1;
}

uint8_t hci_command_sync(int fd, uint16_t opcode, const void *params,
                         uint8_t plen, int timeout_ms, hci_event_t *ev)
{
    (void)fd; (void)opcode; (void)params; (void)plen; (void)timeout_ms; (void)ev;
    return HCI_STATUS_LOCAL_IO;
}

int hci_find_acl_handle(int fd, int dev_id, const hci_bdaddr_t *a)
{
    (void)fd; (void)dev_id; (void)a;
    return -1;
}

int hci_probe_adapter(int fd)
{
    (void)fd;
    return ENOSYS;
}

#endif
