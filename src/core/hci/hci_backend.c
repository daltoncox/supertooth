/**
 * @file hci_backend.c
 * @brief Privilege-aware HCI access (see hci_backend.h).
 */

#include "hci_backend.h"

#include <errno.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#ifdef __linux__
#include <limits.h>
#include <linux/capability.h>
#include <poll.h>
#include <signal.h>
#include <spawn.h>
#include <sys/socket.h>
#include <sys/syscall.h>
#include <sys/wait.h>
#include <unistd.h>

extern char **environ;
#endif

struct hci_backend {
    hci_backend_kind_t kind;
    int dev_id;
    hci_bdaddr_t adapter;   /* follows the adapter across index changes */
    int autosuspend;        /* USB autosuspend on: keep it awake */
    int ka_fd;              /* keepalive socket (unprivileged) */
    double last_activity_ms;
    int fd;           /* raw HCI socket (IN_PROCESS / NAME_ONLY) */
    int sock;         /* helper channel (HELPER) */
    int helper_dead;
    long pid;
    _Atomic int cancel;
    int inq_mode;           /* mode in effect at the last inquiry (-1 unknown) */
    int inq_mode_noted;     /* last value reported by take_inquiry_note */
    int inq_mode_restored;  /* this inquiry's mode was restored by us */
};

const char *hci_backend_kind_name(hci_backend_kind_t kind)
{
    switch (kind)
    {
    case HCI_BACKEND_IN_PROCESS: return "in-process";
    case HCI_BACKEND_HELPER: return "privileged helper";
    case HCI_BACKEND_NAME_ONLY: return "names only (unprivileged)";
    default: return "none";
    }
}

hci_backend_kind_t hci_backend_kind(const hci_backend_t *b)
{
    return b ? b->kind : HCI_BACKEND_NONE;
}

uint32_t hci_backend_allowed_steps(const hci_backend_t *b)
{
    if (!b)
        return 0u;
    return b->kind == HCI_BACKEND_NAME_ONLY ? HCI_INFO_NAME
                                            : HCI_INFO_ALL | HCI_INFO_ROLE_SWITCH;
}

#ifdef __linux__

int hci_have_net_raw(void)
{
    struct __user_cap_header_struct h;
    struct __user_cap_data_struct d[2];
    memset(&h, 0, sizeof(h));
    memset(d, 0, sizeof(d));
    h.version = _LINUX_CAPABILITY_VERSION_3;
    h.pid = 0;
    if (syscall(SYS_capget, &h, d) != 0)
        return geteuid() == 0;
    return (d[0].effective >> CAP_NET_RAW) & 1u;
}

static double mono_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec * 1e3 + (double)ts.tv_nsec / 1e6;
}

static int backend_cancelled(void *user)
{
    hci_backend_t *b = (hci_backend_t *)user;
    return atomic_load(&b->cancel);
}

/* Read exactly @p n bytes within @p timeout_ms (< 0 = no limit). Gives up
 * @p grace_ms after a cancel. 0 on success, -1 on EOF/error/timeout. */
static int read_full(hci_backend_t *b, int fd, void *buf, size_t n,
                     int timeout_ms, int grace_ms)
{
    uint8_t *p = (uint8_t *)buf;
    double start = mono_ms(), cancel_at = 0.0;
    while (n > 0u)
    {
        double now = mono_ms();
        if (timeout_ms >= 0 && now - start > timeout_ms)
            return -1;
        if (b && atomic_load(&b->cancel))
        {
            if (cancel_at == 0.0)
                cancel_at = now;
            else if (now - cancel_at > grace_ms)
                return -1;
        }
        struct pollfd pfd = {.fd = fd, .events = POLLIN};
        int r = poll(&pfd, 1, 200);
        if (r < 0 && errno != EINTR)
            return -1;
        if (r <= 0)
            continue;
        ssize_t got = read(fd, p, n);
        if (got == 0)
            return -1;
        if (got < 0)
        {
            if (errno == EINTR || errno == EAGAIN)
                continue;
            return -1;
        }
        p += got;
        n -= (size_t)got;
    }
    return 0;
}

static int send_full(int fd, const void *buf, size_t n)
{
    const uint8_t *p = (const uint8_t *)buf;
    while (n > 0u)
    {
        ssize_t w = send(fd, p, n, MSG_NOSIGNAL);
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

static int is_executable(const char *path)
{
    return path && access(path, X_OK) == 0;
}

/* Locate the helper: $SUPERTOOTH_HCI_HELPER, next to this executable, the
 * build tree, then libexec dirs. */
static int find_helper(char *out, size_t len)
{
    const char *env = getenv("SUPERTOOTH_HCI_HELPER");
    if (env && env[0] == '/' && is_executable(env))
    {
        snprintf(out, len, "%s", env);
        return 0;
    }
    char exe[PATH_MAX];
    ssize_t n = readlink("/proc/self/exe", exe, sizeof(exe) - 1u);
    if (n > 0)
    {
        exe[n] = '\0';
        char *slash = strrchr(exe, '/');
        if (slash)
        {
            *slash = '\0';
            static const char *const rel[] = {
                "/" HCI_HELPER_NAME,
                "/../hci_helper/" HCI_HELPER_NAME,     /* build tree */
                "/../libexec/" HCI_HELPER_NAME,        /* /opt/supertooth */
                "/../libexec/supertooth/" HCI_HELPER_NAME,
                "/../lib/supertooth/" HCI_HELPER_NAME,
            };
            for (size_t i = 0; i < sizeof(rel) / sizeof(rel[0]); i++)
            {
                char cand[PATH_MAX + 64];
                char real[PATH_MAX];
                snprintf(cand, sizeof(cand), "%s%s", exe, rel[i]);
                if (realpath(cand, real) && is_executable(real))
                {
                    snprintf(out, len, "%s", real);
                    return 0;
                }
            }
        }
    }
    static const char *const sys[] = {
        "/usr/libexec/supertooth/" HCI_HELPER_NAME,
        "/usr/lib/supertooth/" HCI_HELPER_NAME,
        "/usr/local/libexec/supertooth/" HCI_HELPER_NAME,
    };
    for (size_t i = 0; i < sizeof(sys) / sizeof(sys[0]); i++)
        if (is_executable(sys[i]))
        {
            snprintf(out, len, "%s", sys[i]);
            return 0;
        }
    return -1;
}

static int find_in_path(const char *name, char *out, size_t len)
{
    static const char *const dirs[] = {"/usr/bin", "/bin", "/usr/local/bin"};
    for (size_t i = 0; i < sizeof(dirs) / sizeof(dirs[0]); i++)
    {
        snprintf(out, len, "%s/%s", dirs[i], name);
        if (is_executable(out))
            return 0;
    }
    return -1;
}

static void reap(hci_backend_t *b, int wait_ms)
{
    if (b->pid <= 0)
        return;
    double until = mono_ms() + wait_ms;
    for (;;)
    {
        pid_t r = waitpid((pid_t)b->pid, NULL, WNOHANG);
        if (r == (pid_t)b->pid || (r < 0 && errno != EINTR))
            break;
        if (mono_ms() > until)
        {
            /* Only works when the helper runs as us (file caps). */
            kill((pid_t)b->pid, SIGTERM);
            waitpid((pid_t)b->pid, NULL, WNOHANG);
            break;
        }
        struct timespec ts = {0, 20 * 1000 * 1000};
        nanosleep(&ts, NULL);
    }
    b->pid = 0;
}

/* Spawn argv with a socketpair on stdin/stdout and wait for its hello.
 * 0 = ready; otherwise an errno-style reason (hello status, or EIO when
 * it died / was denied). */
static int spawn_helper(hci_backend_t *b, char *const argv[], int hello_timeout_ms,
                        char *why, size_t why_len)
{
    int sv[2];
    if (socketpair(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0, sv) != 0)
        return errno;
    posix_spawn_file_actions_t fa;
    posix_spawn_file_actions_init(&fa);
    posix_spawn_file_actions_adddup2(&fa, sv[1], 0);
    posix_spawn_file_actions_adddup2(&fa, sv[1], 1);
    pid_t pid;
    int rc = posix_spawn(&pid, argv[0], &fa, NULL, argv, environ);
    posix_spawn_file_actions_destroy(&fa);
    close(sv[1]);
    if (rc != 0)
    {
        close(sv[0]);
        return rc;
    }
    b->pid = pid;
    b->sock = sv[0];

    hci_helper_hello_t hello;
    memset(&hello, 0, sizeof(hello));
    if (read_full(NULL, b->sock, &hello, sizeof(hello), hello_timeout_ms, 0) != 0 ||
        hello.magic != HCI_HELPER_MAGIC)
    {
        if (why && why_len)
            snprintf(why, why_len, "helper did not start (denied or failed)");
        close(b->sock);
        b->sock = -1;
        reap(b, 2000);
        return EIO;
    }
    if (hello.status != 0)
    {
        hello.msg[sizeof(hello.msg) - 1u] = '\0';
        if (why && why_len)
            snprintf(why, why_len, "%s", hello.msg);
        close(b->sock);
        b->sock = -1;
        reap(b, 2000);
        return hello.status;
    }
    return 0;
}

/* The adapter's index changed (kernel reset): follow it. 1 if it moved. */
static int follow_adapter(hci_backend_t *b)
{
    int nd = hci_find_adapter(&b->adapter);
    if (nd < 0 || nd == b->dev_id)
        return 0;
    b->dev_id = nd;
    b->autosuspend = hci_adapter_autosuspend(nd, NULL, 0);
    hci_close_dev(b->ka_fd);
    b->ka_fd = -1;
    if (b->kind != HCI_BACKEND_HELPER && b->fd >= 0)
    {
        hci_close_dev(b->fd);
        b->fd = hci_open_dev(nd);
    }
    return 1;
}

int hci_backend_dev_id(const hci_backend_t *b)
{
    return b ? b->dev_id : -1;
}

void hci_backend_keepalive(hci_backend_t *b)
{
    if (!b || atomic_load(&b->cancel))
        return;
    follow_adapter(b);
    const double now = mono_ms();
    if (!b->autosuspend || now - b->last_activity_ms < 1000.0)
        return;
    b->last_activity_ms = now;
    if (b->ka_fd < 0)
        b->ka_fd = hci_open_dev(b->dev_id);
    if (b->ka_fd >= 0 && hci_probe_adapter(b->ka_fd) != 0)
    {
        hci_close_dev(b->ka_fd);
        b->ka_fd = -1;
    }
}

/* Success: append the reset note (if any) to the status message. */
static hci_backend_t *opened(hci_backend_t *b, char *msg, size_t msg_len,
                             const char *note)
{
    size_t n = strlen(msg);
    if (note[0] && n < msg_len)
        snprintf(msg + n, msg_len - n, "%s", note);
    return b;
}

/* Raw socket on the adapter, checked to answer. */
static int open_raw(hci_backend_t *b, char *why, size_t why_len)
{
    b->fd = hci_open_dev(b->dev_id);
    if (b->fd < 0)
    {
        snprintf(why, why_len, "cannot open hci%d: %s", b->dev_id, strerror(errno));
        return -1;
    }
    int e = hci_probe_adapter(b->fd);
    if (e != 0)
    {
        snprintf(why, why_len, "hci%d does not answer: %s", b->dev_id, strerror(e));
        hci_close_dev(b->fd);
        b->fd = -1;
        return -1;
    }
    return 0;
}

hci_backend_t *hci_backend_open(int dev_id, int allow_elevation, char *msg,
                                size_t msg_len)
{
    char scratch[256];
    if (!msg || msg_len == 0u)
    {
        msg = scratch;
        msg_len = sizeof(scratch);
    }
    msg[0] = '\0';

    hci_adapter_t ads[HCI_MAX_ADAPTERS];
    int na = hci_list_adapters(ads, HCI_MAX_ADAPTERS);
    const hci_adapter_t *ad = NULL;
    for (int i = 0; i < na; i++)
        if (ads[i].dev_id == dev_id)
            ad = &ads[i];
    if (!ad)
    {
        snprintf(msg, msg_len, "Bluetooth adapter hci%d not found", dev_id);
        return NULL;
    }
    if (!ad->up)
    {
        snprintf(msg, msg_len,
                 "hci%d is down (power it on, e.g. `bluetoothctl power on`)", dev_id);
        return NULL;
    }

    hci_backend_t *b = (hci_backend_t *)calloc(1, sizeof(*b));
    if (!b)
        return NULL;
    b->adapter = ad->bdaddr;
    b->fd = -1;
    b->ka_fd = -1;
    b->sock = -1;
    b->inq_mode = -1;
    b->inq_mode_noted = -1;
    atomic_init(&b->cancel, 0);
    char why[160] = "";

    /* Wake it first: a USB controller left in autosuspend may miss this
     * command and get reset by the kernel under a new index (followed). */
    char ctl[PATH_MAX];
    const int was_auto = hci_adapter_autosuspend(dev_id, ctl, sizeof(ctl));
    const int old_dev = dev_id;
    int was_reset = 0;
    int we = hci_wake_adapter(&dev_id, &b->adapter, &was_reset);
    if (we != 0)
    {
        snprintf(msg, msg_len, "hci%d does not answer: %s", old_dev, strerror(we));
        free(b);
        return NULL;
    }
    b->dev_id = dev_id;
    b->autosuspend = hci_adapter_autosuspend(dev_id, NULL, 0);
    b->last_activity_ms = mono_ms();
    char note[PATH_MAX + 200] = "";
    if (was_reset)
        snprintf(note, sizeof(note),
                 "; it missed a command after USB autosuspend and the kernel reset "
                 "it (hci%d -> hci%d). Supertooth keeps it awake from here; to stop "
                 "the reset at start: echo on | sudo tee %s",
                 old_dev, dev_id, was_auto ? ctl : "<usb device>/power/control");

    /* 1. Already privileged. */
    if (hci_have_net_raw())
    {
        if (open_raw(b, why, sizeof(why)) == 0)
        {
            b->kind = HCI_BACKEND_IN_PROCESS;
            snprintf(msg, msg_len, "hci%d: %s", dev_id,
                     hci_backend_kind_name(b->kind));
            return opened(b, msg, msg_len, note);
        }
        snprintf(msg, msg_len, "%s", why);
        free(b);
        return NULL;
    }

    /* 2. Helper: directly (file caps), then via pkexec. */
    char helper[PATH_MAX];
    char devarg[16];
    snprintf(devarg, sizeof(devarg), "hci%d", dev_id);
    if (allow_elevation && find_helper(helper, sizeof(helper)) == 0)
    {
        char *direct[] = {helper, devarg, NULL};
        if (spawn_helper(b, direct, 5000, why, sizeof(why)) == 0)
        {
            b->kind = HCI_BACKEND_HELPER;
            snprintf(msg, msg_len, "hci%d: %s (%s)", dev_id,
                     hci_backend_kind_name(b->kind), helper);
            return opened(b, msg, msg_len, note);
        }
        char pkexec[64];
        if (find_in_path("pkexec", pkexec, sizeof(pkexec)) == 0)
        {
            char *elevated[] = {pkexec, helper, devarg, NULL};
            /* polkit may wait for the user to type a password. */
            if (spawn_helper(b, elevated, 180000, why, sizeof(why)) == 0)
            {
                b->kind = HCI_BACKEND_HELPER;
                snprintf(msg, msg_len, "hci%d: %s via pkexec", dev_id,
                         hci_backend_kind_name(b->kind));
                return opened(b, msg, msg_len, note);
            }
        }
        else
            snprintf(why, sizeof(why), "pkexec (polkit) not installed");
    }
    else if (allow_elevation)
        snprintf(why, sizeof(why), HCI_HELPER_NAME " not found");

    /* 3. Unprivileged: names only. */
    char rawwhy[160];
    if (open_raw(b, rawwhy, sizeof(rawwhy)) == 0)
    {
        b->kind = HCI_BACKEND_NAME_ONLY;
        if (allow_elevation)
            snprintf(msg, msg_len,
                     "hci%d: no privileges for extended info (%s); run as root, or "
                     "`sudo setcap cap_net_raw+ep` supertooth or " HCI_HELPER_NAME,
                     dev_id, why);
        else
            snprintf(msg, msg_len, "hci%d: %s", dev_id,
                     hci_backend_kind_name(b->kind));
        return opened(b, msg, msg_len, note);
    }
    if (!allow_elevation)
        snprintf(why, sizeof(why), "unprivileged");
    snprintf(msg, msg_len, "%s (%s)", rawwhy, why);
    free(b);
    return NULL;
}

uint32_t hci_backend_query(hci_backend_t *b, const hci_bdaddr_t *addr,
                           uint32_t want, hci_remote_info_t *info)
{
    if (!b || !addr || !info || atomic_load(&b->cancel))
        return 0u;
    want &= hci_backend_allowed_steps(b);
    if (want == 0u)
        return 0u;
    follow_adapter(b);
    b->last_activity_ms = mono_ms();

    if (b->kind == HCI_BACKEND_HELPER)
    {
        if (b->helper_dead || b->sock < 0)
            return 0u;
        hci_helper_request_t req;
        memset(&req, 0, sizeof(req));
        req.magic = HCI_HELPER_MAGIC;
        req.addr = *addr;
        req.dev_id = b->dev_id;
        req.want = want;
        req.info = *info;
        hci_helper_response_t resp;
        if (send_full(b->sock, &req, sizeof(req)) != 0 ||
            read_full(b, b->sock, &resp, sizeof(resp), 300000, 3000) != 0 ||
            resp.magic != HCI_HELPER_MAGIC)
        {
            b->helper_dead = 1;
            return 0u;
        }
        resp.info.name[HCI_NAME_MAX] = '\0';
        *info = resp.info;
        return resp.completed;
    }

    hci_query_opts_t o;
    hci_query_opts_default(&o);
    o.cancelled = backend_cancelled;
    o.user = b;
    return hci_query_info(b->fd, b->dev_id, addr, want,
                          b->kind == HCI_BACKEND_IN_PROCESS, &o, info);
}

/* Write the inquiry mode on the privileged socket: here, or in the helper. */
static uint8_t write_inquiry_mode(hci_backend_t *b, uint8_t mode)
{
    if (b->kind == HCI_BACKEND_IN_PROCESS && b->fd >= 0)
        return hci_write_inquiry_mode(b->fd, mode);
    if (b->kind != HCI_BACKEND_HELPER || b->helper_dead || b->sock < 0)
        return HCI_STATUS_LOCAL_IO;
    hci_helper_request_t req;
    memset(&req, 0, sizeof(req));
    req.magic = HCI_HELPER_MAGIC;
    req.dev_id = b->dev_id;
    req.want = HCI_HELPER_WANT_INQUIRY_MODE | mode;
    hci_helper_response_t resp;
    if (send_full(b->sock, &req, sizeof(req)) != 0 ||
        read_full(b, b->sock, &resp, sizeof(resp), 10000, 3000) != 0 ||
        resp.magic != HCI_HELPER_MAGIC)
    {
        b->helper_dead = 1;
        return HCI_STATUS_LOCAL_IO;
    }
    /* An older helper treats it as an empty query: completed 0, mode unchanged
     * (the read-back below tells). */
    return (uint8_t)resp.completed;
}

/* Make inquiry responses carry EIR (names) when the adapter allows it. */
static void ensure_extended_inquiry(hci_backend_t *b, int fd)
{
    b->inq_mode_restored = 0;
    int mode = hci_read_inquiry_mode(fd);
    if (mode >= 0 && mode != HCI_INQUIRY_MODE_EXTENDED &&
        b->kind != HCI_BACKEND_NAME_ONLY &&
        write_inquiry_mode(b, HCI_INQUIRY_MODE_EXTENDED) == 0u)
    {
        int now = hci_read_inquiry_mode(fd);
        b->inq_mode_restored = now == HCI_INQUIRY_MODE_EXTENDED;
        mode = now;
    }
    b->inq_mode = mode;
}

int hci_backend_take_inquiry_note(hci_backend_t *b, char *buf, size_t len)
{
    if (!b || !buf || len == 0u)
        return 0;
    const int restored = b->inq_mode_restored;
    b->inq_mode_restored = 0;
    if (!restored && (b->inq_mode == b->inq_mode_noted || b->inq_mode < 0))
        return 0;
    /* Fine from the start: nothing to say. */
    const int quiet = !restored && b->inq_mode == HCI_INQUIRY_MODE_EXTENDED &&
                      b->inq_mode_noted < 0;
    b->inq_mode_noted = b->inq_mode;
    if (quiet)
        return 0;
    if (restored)
        snprintf(buf, len,
                 "hci%d had fallen back to standard inquiry mode (no names in "
                 "responses, likely a controller reset): restored extended mode",
                 b->dev_id);
    else if (b->inq_mode == HCI_INQUIRY_MODE_EXTENDED)
        snprintf(buf, len, "hci%d: extended inquiry mode (names from responses)",
                 b->dev_id);
    else
        snprintf(buf, len,
                 "hci%d is in %s inquiry mode: responses carry no names, so each "
                 "found device is paged for its name (the SDR then sees a piconet "
                 "on its LAP). Restoring it needs privileges (enable extended "
                 "info), or re-power the adapter: bluetoothctl power off; "
                 "bluetoothctl power on",
                 b->dev_id, b->inq_mode == HCI_INQUIRY_MODE_RSSI ? "RSSI" : "standard");
    return 1;
}

typedef struct {
    hci_backend_t *b;
    int (*cancelled)(void *user);
    void *user;
} inquiry_cancel_t;

static int inquiry_cancelled(void *user)
{
    inquiry_cancel_t *c = (inquiry_cancel_t *)user;
    return atomic_load(&c->b->cancel) || (c->cancelled && c->cancelled(c->user));
}

uint8_t hci_backend_inquiry(hci_backend_t *b, uint8_t length,
                            int (*cancelled)(void *user), void *cancel_user,
                            hci_inquiry_result_fn cb, void *cb_user, int *was_cancelled)
{
    if (was_cancelled)
        *was_cancelled = 0;
    if (!b || atomic_load(&b->cancel))
        return HCI_STATUS_LOCAL_IO;
    follow_adapter(b);
    b->last_activity_ms = mono_ms();
    /* Inquiry is on the unprivileged whitelist: the helper (which owns the
     * privileged socket) is not needed, the keepalive socket will do. */
    int fd = b->fd;
    if (b->kind == HCI_BACKEND_HELPER || fd < 0)
    {
        if (b->ka_fd < 0)
            b->ka_fd = hci_open_dev(b->dev_id);
        fd = b->ka_fd;
    }
    if (fd < 0)
        return HCI_STATUS_LOCAL_IO;
    ensure_extended_inquiry(b, fd);
    inquiry_cancel_t c = {.b = b, .cancelled = cancelled, .user = cancel_user};
    uint8_t st = hci_inquiry_run(fd, length, inquiry_cancelled, &c, cb, cb_user,
                                 was_cancelled);
    b->last_activity_ms = mono_ms();
    if (st == HCI_STATUS_LOCAL_IO && fd == b->ka_fd)
    {
        hci_close_dev(b->ka_fd);
        b->ka_fd = -1;
    }
    return st;
}

void hci_backend_cancel(hci_backend_t *b)
{
    if (!b)
        return;
    atomic_store(&b->cancel, 1);
    /* The helper watches its stdin: EOF aborts the query in flight. */
    if (b->sock >= 0)
        shutdown(b->sock, SHUT_WR);
}

void hci_backend_close(hci_backend_t *b)
{
    if (!b)
        return;
    hci_backend_cancel(b);
    if (b->sock >= 0)
    {
        reap(b, 3000);
        close(b->sock);
    }
    hci_close_dev(b->fd);
    hci_close_dev(b->ka_fd);
    free(b);
}

#else /* !__linux__ */

int hci_have_net_raw(void) { return 0; }

hci_backend_t *hci_backend_open(int dev_id, int allow_elevation, char *msg,
                                size_t msg_len)
{
    (void)dev_id;
    (void)allow_elevation;
    if (msg && msg_len)
        snprintf(msg, msg_len, "active Bluetooth queries need Linux (BlueZ HCI)");
    return NULL;
}

uint32_t hci_backend_query(hci_backend_t *b, const hci_bdaddr_t *addr,
                           uint32_t want, hci_remote_info_t *info)
{
    (void)b; (void)addr; (void)want; (void)info;
    return 0u;
}

uint8_t hci_backend_inquiry(hci_backend_t *b, uint8_t length,
                            int (*cancelled)(void *user), void *cancel_user,
                            hci_inquiry_result_fn cb, void *cb_user, int *was_cancelled)
{
    (void)b; (void)length; (void)cancelled; (void)cancel_user; (void)cb; (void)cb_user;
    if (was_cancelled)
        *was_cancelled = 0;
    return HCI_STATUS_LOCAL_IO;
}

void hci_backend_cancel(hci_backend_t *b) { (void)b; }
int hci_backend_take_inquiry_note(hci_backend_t *b, char *buf, size_t len)
{
    (void)b;
    (void)buf;
    (void)len;
    return 0;
}
void hci_backend_keepalive(hci_backend_t *b) { (void)b; }
int hci_backend_dev_id(const hci_backend_t *b) { (void)b; return -1; }
void hci_backend_close(hci_backend_t *b) { (void)b; }

#endif
