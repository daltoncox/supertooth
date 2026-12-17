/**
 * @file supertooth_radio_helper.c
 * @brief Privileged helper that lends a BirriaSDR dongle to a session.
 *
 * Usage:
 *   supertooth-radio-helper <port>             serve one session (stdin/stdout)
 *   supertooth-radio-helper --release <port>   rebind mt7921u + btusb by hand
 *
 * Spawned by the birria backend (src/core/radio/birriasdr.c), via pkexec
 * unless the session already runs as root. It only writes the kernel's
 * driver bind/unbind attributes for the one MT7921AU dongle named on its
 * command line (port path syntax + VID:PID checked); it never touches USB
 * data. TAKEOVER unbinds every driver on the dongle and records them;
 * RELEASE, stdin EOF (session ended, crashed or was killed) and SIGTERM bind
 * each again on the lowest interface it held. SIGINT and SIGHUP are ignored:
 * a terminal's Ctrl-C reaches this process too, and the session must close
 * the device before the drivers come back (its EOF follows). Protocol in
 * radio_helper_proto.h.
 *
 * SUPERTOOTH_SYSFS_ROOT points it at a fake sysfs tree, honoured only when
 * not running as root (tests).
 */

#include <errno.h>
#include <poll.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "birria_sysfs.h"
#include "radio_helper_proto.h"

#define TAKEOVER_WAIT_MS 15000
#define RELEASE_WAIT_MS 10000

static volatile sig_atomic_t g_term;

static void on_term(int sig)
{
    (void)sig;
    g_term = 1;
}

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

/* 1 = request read, 0 = EOF or SIGTERM, -1 = error. */
static int read_req(radio_helper_req_t *req)
{
    unsigned char *p = (unsigned char *)req;
    size_t got = 0u;
    while (got < sizeof(*req))
    {
        if (g_term)
            return 0;
        struct pollfd pfd = {.fd = 0, .events = POLLIN};
        int r = poll(&pfd, 1, 250);
        if (r < 0 && errno != EINTR)
            return -1;
        if (r <= 0)
            continue;
        ssize_t n = read(0, p + got, sizeof(*req) - got);
        if (n == 0)
            return 0;
        if (n < 0)
        {
            if (errno == EINTR || errno == EAGAIN)
                continue;
            return -1;
        }
        got += (size_t)n;
    }
    return 1;
}

static const char *sysfs_root(void)
{
    const char *env = getenv("SUPERTOOTH_SYSFS_ROOT");
    if (env && env[0] == '/' && getuid() != 0 && geteuid() != 0)
        return env;
    return NULL;
}

static void list_drivers(const birria_binding_t *rec, size_t n,
                         char *out, size_t len)
{
    size_t used = 0u;
    out[0] = '\0';
    for (size_t i = 0u; i < n; i++)
    {
        int dup = 0;
        for (size_t j = 0u; j < i; j++)
            dup |= strcmp(rec[i].driver, rec[j].driver) == 0;
        if (dup)
            continue;
        int w = snprintf(out + used, len - used, "%s%s", used ? " " : "",
                         rec[i].driver);
        if (w < 0 || (size_t)w >= len - used)
            break;
        used += (size_t)w;
    }
}

static int release_by_hand(const char *root, const char *port)
{
    birria_binding_t rec[BIRRIA_MAX_BINDINGS];
    char why[200];
    if (!birria_port_supported(root, port))
    {
        fprintf(stderr, "%s: %s is not a supported MT7921AU dongle\n",
                RADIO_HELPER_NAME, port);
        return 1;
    }
    size_t n = birria_default_bindings(root, port, rec, BIRRIA_MAX_BINDINGS);
    if (n == 0u)
    {
        fprintf(stderr, "%s: no Wi-Fi/Bluetooth interfaces found on %s\n",
                RADIO_HELPER_NAME, port);
        return 1;
    }
    if (birria_port_release(root, port, rec, n, RELEASE_WAIT_MS,
                            why, sizeof(why)) != 0)
    {
        fprintf(stderr, "%s: %s\n", RADIO_HELPER_NAME, why);
        return 1;
    }
    fprintf(stderr, "%s: %s is a Wi-Fi/Bluetooth card again\n",
            RADIO_HELPER_NAME, port);
    return 0;
}

int main(int argc, char **argv)
{
    const char *root = sysfs_root();

    if (argc == 3 && strcmp(argv[1], "--release") == 0)
        return release_by_hand(root, argv[2]);

    radio_helper_hello_t hello;
    memset(&hello, 0, sizeof(hello));
    hello.magic = RADIO_HELPER_MAGIC;
    if (argc != 2)
    {
        fprintf(stderr, "usage: %s <usb-port> | --release <usb-port>\n",
                RADIO_HELPER_NAME);
        hello.status = EINVAL;
        snprintf(hello.msg, sizeof(hello.msg), "bad helper arguments");
        write_full(&hello, sizeof(hello));
        return 2;
    }
    const char *port = argv[1];
    if (!birria_port_valid(port) || !birria_port_supported(root, port))
    {
        hello.status = ENODEV;
        snprintf(hello.msg, sizeof(hello.msg),
                 "USB port %.32s is not a supported MT7921AU dongle", port);
        write_full(&hello, sizeof(hello));
        return 1;
    }

    signal(SIGPIPE, SIG_IGN);
    signal(SIGINT, SIG_IGN);
    signal(SIGHUP, SIG_IGN);
    struct sigaction sa;
    memset(&sa, 0, sizeof(sa));
    sa.sa_handler = on_term;
    sigaction(SIGTERM, &sa, NULL);

    if (write_full(&hello, sizeof(hello)) != 0)
        return 1;

    birria_binding_t rec[BIRRIA_MAX_BINDINGS];
    size_t nrec = 0u;
    for (;;)
    {
        radio_helper_req_t req;
        int r = read_req(&req);
        if (r <= 0 || req.magic != RADIO_HELPER_MAGIC)
            break;

        radio_helper_resp_t resp;
        memset(&resp, 0, sizeof(resp));
        resp.magic = RADIO_HELPER_MAGIC;
        char why[200] = "";
        if (req.op == RADIO_HELPER_OP_TAKEOVER)
        {
            /* A second takeover keeps the first recording (idempotent). */
            birria_binding_t more[BIRRIA_MAX_BINDINGS];
            size_t nmore = 0u;
            int rc = birria_port_takeover(root, port, more, BIRRIA_MAX_BINDINGS,
                                          &nmore, TAKEOVER_WAIT_MS,
                                          why, sizeof(why));
            for (size_t i = 0u; i < nmore && nrec < BIRRIA_MAX_BINDINGS; i++)
                rec[nrec++] = more[i];
            resp.status = rc == 0 ? 0 : EBUSY;
            resp.count = (uint32_t)nrec;
            if (rc == 0)
                list_drivers(rec, nrec, resp.msg, sizeof(resp.msg));
            else
                snprintf(resp.msg, sizeof(resp.msg), "%s", why);
        }
        else if (req.op == RADIO_HELPER_OP_RELEASE)
        {
            int rc = birria_port_release(root, port, rec, nrec, RELEASE_WAIT_MS,
                                         why, sizeof(why));
            resp.status = rc == 0 ? 0 : EIO;
            resp.count = (uint32_t)nrec;
            if (rc == 0)
            {
                list_drivers(rec, nrec, resp.msg, sizeof(resp.msg));
                nrec = 0u;
            }
            else
                snprintf(resp.msg, sizeof(resp.msg), "%s", why);
        }
        else
        {
            resp.status = EINVAL;
            snprintf(resp.msg, sizeof(resp.msg), "unknown request");
        }
        if (write_full(&resp, sizeof(resp)) != 0)
            break;
    }

    /* EOF, SIGTERM or a broken channel: hand the card back. */
    if (nrec > 0u)
    {
        char why[200];
        if (birria_port_release(root, port, rec, nrec, RELEASE_WAIT_MS,
                                why, sizeof(why)) != 0)
        {
            fprintf(stderr, "%s: could not restore %s: %s (recover with: "
                    "sudo %s --release %s)\n", RADIO_HELPER_NAME, port, why,
                    RADIO_HELPER_NAME, port);
            return 1;
        }
    }
    return 0;
}
