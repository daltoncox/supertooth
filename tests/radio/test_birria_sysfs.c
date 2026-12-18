/* BirriaSDR takeover/release against a fake sysfs tree (no root, no dongle).
 *
 * The tree mirrors an MT7921AU on port 8-1: btusb on :1.0-:1.2, mt7921u on
 * :1.3. Each driver's bind/unbind attribute is a FIFO served by a "kernel"
 * thread that rewrites the interfaces' driver links the way the real one
 * does: btusb's unbind releases all three of its interfaces (after a delay,
 * like its HCI timeouts), and btusb only binds on :1.0. Covers port syntax,
 * the VID:PID allow-list, bus/devnum lookup, owns_hci, takeover, release on
 * the lowest interface, idempotence, and (when the helper is built)
 * supertooth-radio-helper's protocol and its release on EOF.
 */
#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>

#include "birria_sysfs.h"
#include "priv_helper.h"
#include "radio_helper_proto.h"
#include "test_assert.h"

static char g_root[256];

/* ---- fake tree --------------------------------------------------------- */

static void mkpath(const char *rel)
{
    char p[512];
    snprintf(p, sizeof(p), "%s/%s", g_root, rel);
    for (char *s = p + strlen(g_root) + 1; *s; s++)
        if (*s == '/')
        {
            *s = '\0';
            mkdir(p, 0755);
            *s = '/';
        }
    mkdir(p, 0755);
}

static void put(const char *rel, const char *text)
{
    char p[512];
    snprintf(p, sizeof(p), "%s/%s", g_root, rel);
    FILE *f = fopen(p, "w");
    if (f)
    {
        fputs(text, f);
        fclose(f);
    }
}

static void link_driver(const char *iface, const char *drv)
{
    char p[512], t[128];
    snprintf(p, sizeof(p), "%s/bus/usb/devices/%s/driver", g_root, iface);
    snprintf(t, sizeof(t), "../../drivers/%s", drv);
    unlink(p);
    if (symlink(t, p) != 0)
        perror("symlink");
}

static void unlink_driver(const char *iface)
{
    char p[512];
    snprintf(p, sizeof(p), "%s/bus/usb/devices/%s/driver", g_root, iface);
    unlink(p);
}

static const char *driver_of(const char *iface, char *buf, size_t len)
{
    char p[512];
    snprintf(p, sizeof(p), "%s/bus/usb/devices/%s/driver", g_root, iface);
    ssize_t n = readlink(p, buf, len - 1u);
    if (n < 0)
        return "";
    buf[n] = '\0';
    char *b = strrchr(buf, '/');
    return b ? b + 1 : buf;
}

static void add_iface(const char *name, const char *cls, const char *num,
                      const char *drv)
{
    char rel[128];
    snprintf(rel, sizeof(rel), "bus/usb/devices/%s", name);
    mkpath(rel);
    snprintf(rel, sizeof(rel), "bus/usb/devices/%s/bInterfaceClass", name);
    put(rel, cls);
    snprintf(rel, sizeof(rel), "bus/usb/devices/%s/bInterfaceNumber", name);
    put(rel, num);
    if (drv)
        link_driver(name, drv);
}

static void build_tree(void)
{
    snprintf(g_root, sizeof(g_root), "/tmp/st_birria_sysfs_XXXXXX");
    if (!mkdtemp(g_root))
    {
        perror("mkdtemp");
        exit(1);
    }
    mkpath("bus/usb/devices/8-1");
    put("bus/usb/devices/8-1/idVendor", "0e8d\n");
    put("bus/usb/devices/8-1/idProduct", "7961\n");
    put("bus/usb/devices/8-1/busnum", "8\n");
    put("bus/usb/devices/8-1/devnum", "2\n");
    add_iface("8-1:1.0", "e0\n", "00\n", "btusb");
    add_iface("8-1:1.1", "e0\n", "01\n", "btusb");
    add_iface("8-1:1.2", "e0\n", "02\n", "btusb");
    add_iface("8-1:1.3", "ff\n", "03\n", "mt7921u");
    /* An unrelated adapter, for the allow-list and owns_hci. */
    mkpath("bus/usb/devices/1-5");
    put("bus/usb/devices/1-5/idVendor", "0bda\n");
    put("bus/usb/devices/1-5/idProduct", "8771\n");
    put("bus/usb/devices/1-5/busnum", "1\n");
    put("bus/usb/devices/1-5/devnum", "3\n");
    add_iface("1-5:1.0", "e0\n", "00\n", "btusb");
    mkpath("bus/usb/devices/usb8");   /* root hubs are not devices */
    put("bus/usb/devices/usb8/busnum", "8\n");
    put("bus/usb/devices/usb8/devnum", "2\n");

    mkpath("class/bluetooth/hci0");
    mkpath("class/bluetooth/hci1");
    char p[512];
    snprintf(p, sizeof(p), "%s/class/bluetooth/hci0/device", g_root);
    if (symlink("../../../bus/usb/devices/1-5:1.0", p) != 0)
        perror("symlink");
    snprintf(p, sizeof(p), "%s/class/bluetooth/hci1/device", g_root);
    if (symlink("../../../bus/usb/devices/8-1:1.0", p) != 0)
        perror("symlink");

    static const char *const drivers[] = {"btusb", "mt7921u"};
    for (int d = 0; d < 2; d++)
        for (int k = 0; k < 2; k++)
        {
            char rel[128];
            snprintf(rel, sizeof(rel), "bus/usb/drivers/%s", drivers[d]);
            mkpath(rel);
            snprintf(p, sizeof(p), "%s/bus/usb/drivers/%s/%s", g_root,
                     drivers[d], k ? "bind" : "unbind");
            mkfifo(p, 0600);
        }
}

/* ---- fake kernel ------------------------------------------------------- */

#define LOG_MAX 64
static char g_log[LOG_MAX][192];
static atomic_int g_nlog;
static atomic_int g_quit;

static void kernel_act(const char *drv, int bind, const char *iface)
{
    int i = atomic_fetch_add(&g_nlog, 1);
    if (i < LOG_MAX)
        snprintf(g_log[i], sizeof(g_log[i]), "%s %s %s", bind ? "bind" : "unbind",
                 drv, iface);
    char buf[128];
    if (!bind)
    {
        if (strcmp(drv, driver_of(iface, buf, sizeof(buf))) != 0)
            return;                          /* -ENODEV in the kernel */
        if (strcmp(drv, "btusb") == 0)
        {
            usleep(150 * 1000);              /* HCI timeouts */
            char base[128];
            snprintf(base, sizeof(base), "%.64s", iface);
            char *colon = strchr(base, ':');
            if (colon)
                *colon = '\0';
            for (int n = 0; n < 3; n++)
            {
                char x[160];
                snprintf(x, sizeof(x), "%s:1.%d", base, n);
                if (strcmp(driver_of(x, buf, sizeof(buf)), "btusb") == 0)
                    unlink_driver(x);
            }
        }
        else
            unlink_driver(iface);
        return;
    }
    if (driver_of(iface, buf, sizeof(buf))[0])
        return;                              /* -EBUSY */
    if (strcmp(drv, "btusb") == 0)
    {
        if (strstr(iface, ":1.0") == NULL)
            return;                          /* btusb probe fails off :1.0 */
        usleep(50 * 1000);
        char base[128];
        snprintf(base, sizeof(base), "%.64s", iface);
        if (!strchr(base, ':'))
            return;
        *strchr(base, ':') = '\0';
        for (int n = 0; n < 3; n++)
        {
            char x[160];
            snprintf(x, sizeof(x), "%s:1.%d", base, n);
            link_driver(x, "btusb");
        }
    }
    else
        link_driver(iface, drv);
}

static void *kernel_thread(void *arg)
{
    (void)arg;
    static const char *const drivers[] = {"btusb", "mt7921u"};
    struct pollfd fds[4];
    for (int d = 0; d < 2; d++)
        for (int k = 0; k < 2; k++)
        {
            char p[512];
            snprintf(p, sizeof(p), "%s/bus/usb/drivers/%s/%s", g_root,
                     drivers[d], k ? "bind" : "unbind");
            fds[d * 2 + k].fd = open(p, O_RDWR | O_NONBLOCK);
            fds[d * 2 + k].events = POLLIN;
        }
    while (!atomic_load(&g_quit))
    {
        if (poll(fds, 4, 50) <= 0)
            continue;
        for (int i = 0; i < 4; i++)
        {
            if (!(fds[i].revents & POLLIN))
                continue;
            /* Back-to-back writes can arrive in one read: one name per
             * line (sysfs, by contrast, sees each write on its own). */
            char buf[512];
            ssize_t n = read(fds[i].fd, buf, sizeof(buf) - 1u);
            if (n <= 0)
                continue;
            buf[n] = '\0';
            char *save = NULL;
            for (char *line = strtok_r(buf, "\n", &save); line;
                 line = strtok_r(NULL, "\n", &save))
                kernel_act(drivers[i / 2], i % 2, line);
        }
    }
    for (int i = 0; i < 4; i++)
        close(fds[i].fd);
    return NULL;
}

static int logged(const char *line)
{
    int n = atomic_load(&g_nlog);
    for (int i = 0; i < n && i < LOG_MAX; i++)
        if (strcmp(g_log[i], line) == 0)
            return 1;
    return 0;
}

static void reset_log(void)
{
    atomic_store(&g_nlog, 0);
}

static int all_bound(void)
{
    char b[128];
    return strcmp(driver_of("8-1:1.0", b, sizeof(b)), "btusb") == 0 &&
           strcmp(driver_of("8-1:1.1", b, sizeof(b)), "btusb") == 0 &&
           strcmp(driver_of("8-1:1.2", b, sizeof(b)), "btusb") == 0 &&
           strcmp(driver_of("8-1:1.3", b, sizeof(b)), "mt7921u") == 0;
}

/* ---- tests ------------------------------------------------------------- */

static void test_static(void)
{
    TEST_ASSERT(birria_port_valid("8-1"));
    TEST_ASSERT(birria_port_valid("3-2.4.1"));
    TEST_ASSERT(birria_port_valid("10-12"));
    static const char *const bad[] = {"", "8", "8-", "-1", "8-1.", "8-1:1.0",
                                      "usb8", "8-1/../x", "8-a", "8--1",
                                      "8-1 ", "8-1.2.", "123456789-123456789.123456789.123456789"};
    for (size_t i = 0u; i < sizeof(bad) / sizeof(bad[0]); i++)
        CHECK(!birria_port_valid(bad[i]), "port '%s' accepted", bad[i]);
    TEST_ASSERT(!birria_port_valid(NULL));

    TEST_ASSERT(birria_usb_id_supported(0x0e8d, 0x7961));
    TEST_ASSERT(birria_usb_id_supported(0x3574, 0x6211));
    TEST_ASSERT(birria_usb_id_supported(0x0846, 0x9060));   /* Netgear A8000 */
    TEST_ASSERT(!birria_usb_id_supported(0x0846, 0x9050));  /* A8500: MT7925 */
    TEST_ASSERT(!birria_usb_id_supported(0x0e8d, 0x7922));

    TEST_ASSERT(birria_port_supported(g_root, "8-1"));
    TEST_ASSERT(!birria_port_supported(g_root, "1-5"));
    TEST_ASSERT(!birria_port_supported(g_root, "9-9"));

    char port[BIRRIA_PORT_MAX];
    TEST_ASSERT(birria_port_for_busdev(g_root, 8u, 2u, port, sizeof(port)) == 0);
    TEST_ASSERT(strcmp(port, "8-1") == 0);
    TEST_ASSERT(birria_port_for_busdev(g_root, 8u, 9u, port, sizeof(port)) != 0);

    TEST_ASSERT(birria_port_owns_hci(g_root, "8-1", 1));
    TEST_ASSERT(!birria_port_owns_hci(g_root, "8-1", 0));
    TEST_ASSERT(!birria_port_owns_hci(g_root, "8-1", 7));
    TEST_ASSERT(!birria_port_owns_hci(g_root, "8-1", -1));

    birria_binding_t b[BIRRIA_MAX_BINDINGS];
    TEST_ASSERT(birria_port_bindings(g_root, "8-1", b, BIRRIA_MAX_BINDINGS) == 4);
    TEST_ASSERT(strcmp(b[0].interface, "8-1:1.0") == 0 &&
                strcmp(b[0].driver, "btusb") == 0);
    TEST_ASSERT(strcmp(b[3].interface, "8-1:1.3") == 0 &&
                strcmp(b[3].driver, "mt7921u") == 0);

    size_t n = birria_default_bindings(g_root, "8-1", b, BIRRIA_MAX_BINDINGS);
    TEST_ASSERT(n == 2u);
    TEST_ASSERT(strcmp(b[0].interface, "8-1:1.3") == 0 &&
                strcmp(b[0].driver, "mt7921u") == 0);
    TEST_ASSERT(strcmp(b[1].interface, "8-1:1.0") == 0 &&
                strcmp(b[1].driver, "btusb") == 0);
}

static void test_takeover_release(void)
{
    birria_binding_t rec[BIRRIA_MAX_BINDINGS];
    size_t n = 0u;
    char why[200];

    TEST_ASSERT(birria_port_takeover(g_root, "1-5", rec, BIRRIA_MAX_BINDINGS,
                                     &n, 1000, why, sizeof(why)) != 0);
    TEST_ASSERT(n == 0u);

    reset_log();
    int rc = birria_port_takeover(g_root, "8-1", rec, BIRRIA_MAX_BINDINGS, &n,
                                  3000, why, sizeof(why));
    CHECK(rc == 0, "takeover failed: %s", why);
    TEST_ASSERT(birria_port_bindings(g_root, "8-1", NULL, 0u) == 0);
    TEST_ASSERT(n == 4u);   /* all four recorded, though btusb went at once */
    TEST_ASSERT(logged("unbind btusb 8-1:1.0"));
    TEST_ASSERT(logged("unbind mt7921u 8-1:1.3"));
    char b[128];
    TEST_ASSERT(strcmp(driver_of("1-5:1.0", b, sizeof(b)), "btusb") == 0);

    reset_log();
    rc = birria_port_release(g_root, "8-1", rec, n, 3000, why, sizeof(why));
    CHECK(rc == 0, "release failed: %s", why);
    TEST_ASSERT(all_bound());
    TEST_ASSERT(logged("bind btusb 8-1:1.0"));
    TEST_ASSERT(logged("bind mt7921u 8-1:1.3"));
    TEST_ASSERT(!logged("bind btusb 8-1:1.1"));
    TEST_ASSERT(!logged("bind btusb 8-1:1.2"));

    /* Idempotent: everything is back, so nothing is written. */
    reset_log();
    rc = birria_port_release(g_root, "8-1", rec, n, 1000, why, sizeof(why));
    TEST_ASSERT(rc == 0);
    TEST_ASSERT(atomic_load(&g_nlog) == 0);

    /* Records for another port's interfaces are ignored. */
    birria_binding_t evil = {"1-5:1.0", "btusb"};
    reset_log();
    TEST_ASSERT(birria_port_release(g_root, "8-1", &evil, 1u, 200, why,
                                    sizeof(why)) == 0);
    TEST_ASSERT(atomic_load(&g_nlog) == 0);
}

#ifdef RADIO_HELPER_PATH
static void test_helper(void)
{
    setenv("SUPERTOOTH_SYSFS_ROOT", g_root, 1);
    char path[] = RADIO_HELPER_PATH;
    radio_helper_hello_t hello;
    pid_t pid = 0;
    int sock = -1;

    /* A non-dongle port is refused in the hello. */
    char bad_port[] = "1-5";
    char *argv_bad[] = {path, bad_port, NULL};
    TEST_ASSERT(priv_helper_spawn(argv_bad, &hello, sizeof(hello),
                                  RADIO_HELPER_MAGIC, 5000, &pid, &sock) == 0);
    TEST_ASSERT(hello.status != 0);
    close(sock);
    priv_helper_reap(&pid, 2000);

    char port[] = "8-1";
    char *argv[] = {path, port, NULL};
    TEST_ASSERT(priv_helper_spawn(argv, &hello, sizeof(hello),
                                  RADIO_HELPER_MAGIC, 5000, &pid, &sock) == 0);
    TEST_ASSERT(hello.status == 0);

    radio_helper_req_t req = {.magic = RADIO_HELPER_MAGIC,
                              .op = RADIO_HELPER_OP_TAKEOVER};
    radio_helper_resp_t resp;
    TEST_ASSERT(priv_helper_send_full(sock, &req, sizeof(req)) == 0);
    TEST_ASSERT(priv_helper_read_full(sock, &resp, sizeof(resp), 10000, NULL,
                                      NULL, 0) == 0);
    CHECK(resp.status == 0, "helper takeover: %s", resp.msg);
    TEST_ASSERT(resp.count == 4u);
    TEST_ASSERT(strstr(resp.msg, "btusb") && strstr(resp.msg, "mt7921u"));
    TEST_ASSERT(birria_port_bindings(g_root, "8-1", NULL, 0u) == 0);

    /* Explicit release, then a second takeover. */
    req.op = RADIO_HELPER_OP_RELEASE;
    TEST_ASSERT(priv_helper_send_full(sock, &req, sizeof(req)) == 0);
    TEST_ASSERT(priv_helper_read_full(sock, &resp, sizeof(resp), 10000, NULL,
                                      NULL, 0) == 0);
    CHECK(resp.status == 0, "helper release: %s", resp.msg);
    TEST_ASSERT(all_bound());
    req.op = RADIO_HELPER_OP_TAKEOVER;
    TEST_ASSERT(priv_helper_send_full(sock, &req, sizeof(req)) == 0);
    TEST_ASSERT(priv_helper_read_full(sock, &resp, sizeof(resp), 10000, NULL,
                                      NULL, 0) == 0);
    TEST_ASSERT(resp.status == 0);
    TEST_ASSERT(birria_port_bindings(g_root, "8-1", NULL, 0u) == 0);

    /* The session dies: EOF hands the card back. */
    close(sock);
    priv_helper_reap(&pid, 10000);
    TEST_ASSERT(all_bound());

    /* Hand recovery. */
    char *argv_rel[] = {path, (char *)"--release", port, NULL};
    birria_binding_t rec[BIRRIA_MAX_BINDINGS];
    size_t n = 0u;
    char why[200];
    TEST_ASSERT(birria_port_takeover(g_root, "8-1", rec, BIRRIA_MAX_BINDINGS,
                                     &n, 3000, why, sizeof(why)) == 0);
    pid_t rp = fork();
    if (rp == 0)
    {
        int devnull = open("/dev/null", O_WRONLY);
        dup2(devnull, 2);
        execv(path, argv_rel);
        _exit(127);
    }
    int st = 0;
    waitpid(rp, &st, 0);
    TEST_ASSERT(WIFEXITED(st) && WEXITSTATUS(st) == 0);
    TEST_ASSERT(all_bound());
    unsetenv("SUPERTOOTH_SYSFS_ROOT");
}
#endif

int main(void)
{
    if (getuid() == 0)
    {
        /* The helper ignores SUPERTOOTH_SYSFS_ROOT as root (by design). */
        printf("test_birria_sysfs: skipped (running as root)\n");
        return 0;
    }
    build_tree();
    pthread_t kt;
    pthread_create(&kt, NULL, kernel_thread, NULL);

    test_static();
    test_takeover_release();
#ifdef RADIO_HELPER_PATH
    test_helper();
#endif

    atomic_store(&g_quit, 1);
    pthread_join(kt, NULL);
    char cmd[300];
    snprintf(cmd, sizeof(cmd), "rm -rf '%s'", g_root);
    if (system(cmd) != 0)
        fprintf(stderr, "could not remove %s\n", g_root);
    return test_finish("test_birria_sysfs");
}
