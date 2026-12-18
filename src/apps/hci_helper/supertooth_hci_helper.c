/**
 * @file supertooth_hci_helper.c
 * @brief Privileged helper for active BR/EDR info queries.
 *
 * Usage: supertooth-hci-helper hciN
 *
 * Spawned by the core (hci_backend.c) on a socketpair, either directly
 * (when installed with `setcap cap_net_raw+ep`) or via pkexec. It does one
 * thing: run hcitool-info-style queries (name, version, features) against
 * the BD_ADDRs it is sent, on the one adapter named on its command line.
 * Fixed-size binary messages (hci_backend.h); stdin EOF aborts the query in
 * flight and exits.
 */

#include <errno.h>
#include <poll.h>
#include <signal.h>
#include <stdio.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>

#include "hci_backend.h"
#include "hci_info_query.h"
#include "hci_inquiry.h"
#include "hci_raw.h"

static int write_full(const void *buf, size_t n)
{
    const unsigned char *p = (const unsigned char *)buf;
    while (n > 0u)
    {
        ssize_t w = write(1, p, n);
        if (w < 0)
        {
            if (errno == EINTR)
                continue;
            return -1;
        }
        p += w;
        n -= (size_t)w;
    }
    return 0;
}

/* 1 = request read, 0 = clean EOF, -1 = error. */
static int read_full(void *buf, size_t n)
{
    unsigned char *p = (unsigned char *)buf;
    size_t got_total = 0u;
    while (got_total < n)
    {
        ssize_t r = read(0, p + got_total, n - got_total);
        if (r == 0)
            return got_total == 0u ? 0 : -1;
        if (r < 0)
        {
            if (errno == EINTR)
                continue;
            return -1;
        }
        got_total += (size_t)r;
    }
    return 1;
}

/* The parent hung up (shutdown / exit): stop the query in flight. */
static int parent_gone(void *user)
{
    (void)user;
    struct pollfd p = {.fd = 0, .events = POLLIN};
    if (poll(&p, 1, 0) <= 0)
        return 0;
    if (p.revents & (POLLHUP | POLLERR | POLLNVAL))
        return 1;
    char c;
    ssize_t r = recv(0, &c, 1, MSG_PEEK | MSG_DONTWAIT);
    return r == 0;
}

static int say_hello(int32_t status, const char *msg)
{
    hci_helper_hello_t h;
    memset(&h, 0, sizeof(h));
    h.magic = HCI_HELPER_MAGIC;
    h.status = status;
    snprintf(h.msg, sizeof(h.msg), "%s", msg ? msg : "");
    return write_full(&h, sizeof(h));
}

int main(int argc, char **argv)
{
    signal(SIGPIPE, SIG_IGN);

    if (argc != 2 || hci_parse_dev(argv[1]) < 0)
    {
        fprintf(stderr, "usage: %s hciN\n", argc > 0 ? argv[0] : HCI_HELPER_NAME);
        say_hello(EINVAL, "bad arguments");
        return 2;
    }
    int dev = hci_parse_dev(argv[1]);

    if (!hci_have_net_raw())
    {
        say_hello(EPERM, "helper lacks CAP_NET_RAW");
        return 1;
    }
    int fd = hci_open_dev(dev);
    if (fd < 0)
    {
        char m[96];
        snprintf(m, sizeof(m), "cannot open hci%d: %s", dev, strerror(errno));
        say_hello(errno ? errno : EIO, m);
        return 1;
    }
    int e = hci_probe_adapter(fd);
    if (e != 0)
    {
        char m[96];
        snprintf(m, sizeof(m), "hci%d does not answer: %s", dev, strerror(e));
        say_hello(e, m);
        hci_close_dev(fd);
        return 1;
    }
    if (say_hello(0, "ready") != 0)
    {
        hci_close_dev(fd);
        return 1;
    }

    hci_query_opts_t opts;
    hci_query_opts_default(&opts);
    opts.cancelled = parent_gone;

    for (;;)
    {
        hci_helper_request_t req;
        int r = read_full(&req, sizeof(req));
        if (r <= 0)
            break;
        if (req.magic != HCI_HELPER_MAGIC)
            break;
        const int set_inquiry_mode = (req.want & HCI_HELPER_WANT_INQUIRY_MODE) != 0u;
        const uint8_t inquiry_mode = (uint8_t)(req.want & 0xFFu);
        req.want &= HCI_INFO_ALL | HCI_INFO_ROLE_SWITCH;
        req.info.name[HCI_NAME_MAX] = '\0';
        if (req.info.max_page >= 16u)
            req.info.max_page = 0u;

        /* The kernel reset the adapter under a new index: follow it. */
        if (req.dev_id >= 0 && req.dev_id != dev)
        {
            int nfd = hci_open_dev(req.dev_id);
            if (nfd >= 0)
            {
                hci_close_dev(fd);
                fd = nfd;
                dev = req.dev_id;
            }
        }

        hci_helper_response_t resp;
        memset(&resp, 0, sizeof(resp));
        resp.magic = HCI_HELPER_MAGIC;
        resp.info = req.info;
        if (set_inquiry_mode)
            resp.completed = inquiry_mode <= HCI_INQUIRY_MODE_EXTENDED
                                 ? hci_write_inquiry_mode(fd, inquiry_mode)
                                 : 0x12u; /* Invalid HCI Command Parameters */
        else
            resp.completed = hci_query_info(fd, dev, &req.addr, req.want, 1, &opts,
                                            &resp.info);
        if (write_full(&resp, sizeof(resp)) != 0)
            break;
    }
    hci_close_dev(fd);
    return 0;
}
