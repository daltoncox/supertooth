#define _GNU_SOURCE
#include "birria_sysfs.h"

#include <ctype.h>
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#ifndef PATH_MAX
#define PATH_MAX 4096
#endif

static const char *sysroot(const char *root)
{
    return (root && root[0]) ? root : "/sys";
}

static void sleep_ms(int ms)
{
    struct timespec ts = {ms / 1000, (long)(ms % 1000) * 1000000L};
    nanosleep(&ts, NULL);
}

static double now_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec * 1e3 + (double)ts.tv_nsec / 1e6;
}

bool birria_port_valid(const char *port)
{
    /* ^[0-9]+-[0-9]+(\.[0-9]+)*$ */
    if (!port || strlen(port) >= BIRRIA_PORT_MAX)
        return false;
    const char *p = port;
    if (!isdigit((unsigned char)*p))
        return false;
    while (isdigit((unsigned char)*p))
        p++;
    if (*p++ != '-')
        return false;
    for (;;)
    {
        if (!isdigit((unsigned char)*p))
            return false;
        while (isdigit((unsigned char)*p))
            p++;
        if (*p == '\0')
            return true;
        if (*p++ != '.')
            return false;
    }
}

bool birria_usb_id_supported(unsigned vid, unsigned pid)
{
    return (vid == 0x0e8du && pid == 0x7961u) ||   /* generic MT7921AU */
           (vid == 0x3574u && pid == 0x6211u) ||   /* COMFAST CF-951AX */
           (vid == 0x0846u && pid == 0x9060u);     /* Netgear A8000 (Wi-Fi only) */
}

/* Read a small sysfs attribute, trailing newline stripped. 0 or -1. */
static int read_attr(const char *path, char *buf, size_t len)
{
    FILE *f = fopen(path, "r");
    if (!f)
        return -1;
    char *ok = fgets(buf, (int)len, f);
    fclose(f);
    if (!ok)
        return -1;
    buf[strcspn(buf, "\r\n")] = '\0';
    return 0;
}

static int read_uint_attr(const char *path, int base, unsigned *out)
{
    char buf[32];
    if (read_attr(path, buf, sizeof(buf)) != 0)
        return -1;
    char *end = NULL;
    errno = 0;
    unsigned long v = strtoul(buf, &end, base);
    if (errno || end == buf)
        return -1;
    *out = (unsigned)v;
    return 0;
}

/* "<dir>/<name>/<attr>"; -1 if it does not fit. */
static int fmt_path(char *out, size_t len, const char *dir, const char *name,
                    const char *attr)
{
    int w = snprintf(out, len, "%s/%s/%s", dir, name, attr);
    return (w < 0 || (size_t)w >= len) ? -1 : 0;
}

/* One write of "<value>\n" (like `echo value > attr`; the driver core's
 * bind/unbind name match ignores the newline). */
static int write_attr(const char *path, const char *value)
{
    char line[BIRRIA_PORT_MAX + 16u];
    int len = snprintf(line, sizeof(line), "%s\n", value);
    if (len < 0 || (size_t)len >= sizeof(line))
    {
        errno = ENAMETOOLONG;
        return -1;
    }
    int fd = open(path, O_WRONLY | O_CLOEXEC);
    if (fd < 0)
        return -1;
    size_t n = (size_t)len;
    ssize_t w = write(fd, line, n);
    int err = (w == (ssize_t)n) ? 0 : -1;
    int saved = errno;
    close(fd);
    errno = saved;
    return err;
}

int birria_port_for_busdev(const char *root, unsigned bus, unsigned devnum,
                           char *out, size_t len)
{
    char dir[PATH_MAX];
    snprintf(dir, sizeof(dir), "%s/bus/usb/devices", sysroot(root));
    DIR *d = opendir(dir);
    if (!d)
        return -1;
    int rc = -1;
    struct dirent *e;
    while ((e = readdir(d)) != NULL)
    {
        /* Devices only: "usbN" root hubs and "N-p:c.i" interfaces are not. */
        if (!birria_port_valid(e->d_name))
            continue;
        char path[PATH_MAX];
        unsigned b = 0u, n = 0u;
        if (fmt_path(path, sizeof(path), dir, e->d_name, "busnum") != 0 ||
            read_uint_attr(path, 10, &b) != 0 || b != bus)
            continue;
        if (fmt_path(path, sizeof(path), dir, e->d_name, "devnum") != 0 ||
            read_uint_attr(path, 10, &n) != 0 || n != devnum)
            continue;
        snprintf(out, len, "%s", e->d_name);
        rc = 0;
        break;
    }
    closedir(d);
    return rc;
}

bool birria_port_supported(const char *root, const char *port)
{
    if (!birria_port_valid(port))
        return false;
    char path[PATH_MAX];
    unsigned vid = 0u, pid = 0u;
    snprintf(path, sizeof(path), "%s/bus/usb/devices/%s/idVendor", sysroot(root), port);
    if (read_uint_attr(path, 16, &vid) != 0)
        return false;
    snprintf(path, sizeof(path), "%s/bus/usb/devices/%s/idProduct", sysroot(root), port);
    if (read_uint_attr(path, 16, &pid) != 0)
        return false;
    return birria_usb_id_supported(vid, pid);
}

/* Driver names come from the kernel, but they also become path components
 * of root-written files: accept only plain names. */
static bool driver_name_ok(const char *s)
{
    if (!s || !s[0] || strlen(s) >= BIRRIA_DRIVER_MAX)
        return false;
    for (; *s; s++)
        if (!isalnum((unsigned char)*s) && *s != '_' && *s != '-')
            return false;
    return true;
}

/* Is @p name one of @p port's interfaces ("<port>:<cfg>.<if>")? */
static bool is_port_interface(const char *port, const char *name)
{
    size_t pl = strlen(port);
    if (strncmp(name, port, pl) != 0 || name[pl] != ':')
        return false;
    const char *p = name + pl + 1;
    if (!isdigit((unsigned char)*p))
        return false;
    while (isdigit((unsigned char)*p))
        p++;
    if (*p++ != '.' || !isdigit((unsigned char)*p))
        return false;
    while (isdigit((unsigned char)*p))
        p++;
    return *p == '\0';
}

/* Driver bound to interface @p iface: 1 (name in @p drv), 0 none, -1 bad. */
static int interface_driver(const char *root, const char *iface,
                            char *drv, size_t len)
{
    char path[PATH_MAX], target[PATH_MAX];
    snprintf(path, sizeof(path), "%s/bus/usb/devices/%s/driver", sysroot(root), iface);
    ssize_t n = readlink(path, target, sizeof(target) - 1u);
    if (n < 0)
        return errno == ENOENT ? 0 : -1;
    target[n] = '\0';
    const char *base = strrchr(target, '/');
    base = base ? base + 1 : target;
    if (!driver_name_ok(base))
        return -1;
    snprintf(drv, len, "%s", base);
    return 1;
}

static int cmp_binding(const void *a, const void *b)
{
    /* Interfaces of one device differ only in "<cfg>.<if>": compare those
     * numerically so :1.10 sorts after :1.2. */
    const char *x = strrchr(((const birria_binding_t *)a)->interface, '.');
    const char *y = strrchr(((const birria_binding_t *)b)->interface, '.');
    long ix = x ? strtol(x + 1, NULL, 10) : 0;
    long iy = y ? strtol(y + 1, NULL, 10) : 0;
    if (ix != iy)
        return ix < iy ? -1 : 1;
    return strcmp(((const birria_binding_t *)a)->interface,
                  ((const birria_binding_t *)b)->interface);
}

int birria_port_bindings(const char *root, const char *port,
                         birria_binding_t *out, size_t max)
{
    if (!birria_port_valid(port))
        return -1;
    char dir[PATH_MAX];
    snprintf(dir, sizeof(dir), "%s/bus/usb/devices", sysroot(root));
    DIR *d = opendir(dir);
    if (!d)
        return -1;
    size_t n = 0u;
    struct dirent *e;
    while ((e = readdir(d)) != NULL)
    {
        if (!is_port_interface(port, e->d_name))
            continue;
        char drv[BIRRIA_DRIVER_MAX];
        int r = interface_driver(root, e->d_name, drv, sizeof(drv));
        if (r <= 0)
            continue;
        if (strlen(e->d_name) >= sizeof(out[0].interface))
            continue;   /* cannot be ours: is_port_interface bounds it */
        if (n < max && out)
        {
            memcpy(out[n].interface, e->d_name, strlen(e->d_name) + 1u);
            snprintf(out[n].driver, sizeof(out[n].driver), "%s", drv);
        }
        n++;
    }
    closedir(d);
    if (out)
        qsort(out, n < max ? n : max, sizeof(*out), cmp_binding);
    return (int)n;
}

int birria_port_takeover(const char *root, const char *port,
                         birria_binding_t *rec, size_t max, size_t *n,
                         int wait_ms, char *why, size_t why_len)
{
    *n = 0u;
    if (!birria_port_supported(root, port))
    {
        snprintf(why, why_len, "%s is not a supported MT7921AU dongle", port);
        return -1;
    }
    birria_binding_t now[BIRRIA_MAX_BINDINGS];
    int cnt = birria_port_bindings(root, port, now, BIRRIA_MAX_BINDINGS);
    if (cnt < 0 || (size_t)cnt > BIRRIA_MAX_BINDINGS)
    {
        snprintf(why, why_len, "cannot read %s's interfaces", port);
        return -1;
    }
    for (int i = 0; i < cnt; i++)
    {
        char path[PATH_MAX];
        snprintf(path, sizeof(path), "%s/bus/usb/drivers/%s/unbind",
                 sysroot(root), now[i].driver);
        if (write_attr(path, now[i].interface) != 0)
        {
            int err = errno;
            /* Already gone (raced with another unbind) is fine. */
            char drv[BIRRIA_DRIVER_MAX];
            if (interface_driver(root, now[i].interface, drv, sizeof(drv)) == 0)
                goto record;
            snprintf(why, why_len, "unbinding %s from %s: %s",
                     now[i].interface, now[i].driver, strerror(err));
            return -1;
        }
    record:
        if (*n < max)
            rec[(*n)++] = now[i];
    }
    double until = now_ms() + wait_ms;
    for (;;)
    {
        int left = birria_port_bindings(root, port, NULL, 0u);
        if (left == 0)
            return 0;
        if (now_ms() > until)
        {
            snprintf(why, why_len, "%s: %d interface(s) still bound after %d ms",
                     port, left, wait_ms);
            return -1;
        }
        sleep_ms(50);
    }
}

/* Is the recording for interface @p i the lowest one its driver held? */
static bool lowest_of_driver(const birria_binding_t *rec, size_t n, size_t i)
{
    birria_binding_t tmp[2];
    for (size_t j = 0u; j < n; j++)
    {
        if (j == i || strcmp(rec[j].driver, rec[i].driver) != 0)
            continue;
        tmp[0] = rec[j];
        tmp[1] = rec[i];
        if (cmp_binding(&tmp[0], &tmp[1]) < 0)
            return false;
    }
    return true;
}

int birria_port_release(const char *root, const char *port,
                        const birria_binding_t *rec, size_t n,
                        int wait_ms, char *why, size_t why_len)
{
    if (why_len)
        why[0] = '\0';
    if (!birria_port_valid(port))
    {
        snprintf(why, why_len, "bad port path");
        return -1;
    }
    int rc = 0;
    size_t want = 0u;
    const birria_binding_t *wanted[BIRRIA_MAX_BINDINGS];
    for (size_t i = 0u; i < n && want < BIRRIA_MAX_BINDINGS; i++)
    {
        if (!driver_name_ok(rec[i].driver) ||
            !is_port_interface(port, rec[i].interface) ||
            !lowest_of_driver(rec, n, i))
            continue;
        wanted[want++] = &rec[i];
        char drv[BIRRIA_DRIVER_MAX];
        if (interface_driver(root, rec[i].interface, drv, sizeof(drv)) == 1)
            continue;   /* already bound: idempotent */
        char path[PATH_MAX];
        snprintf(path, sizeof(path), "%s/bus/usb/drivers/%s/bind",
                 sysroot(root), rec[i].driver);
        if (write_attr(path, rec[i].interface) != 0)
        {
            /* Binding can race the driver's own probe: re-checked below. */
            if (rc == 0)
                snprintf(why, why_len, "binding %s to %s: %s",
                         rec[i].interface, rec[i].driver, strerror(errno));
            rc = -1;
        }
    }
    double until = now_ms() + wait_ms;
    for (;;)
    {
        size_t back = 0u;
        const birria_binding_t *missing = NULL;
        for (size_t i = 0u; i < want; i++)
        {
            char drv[BIRRIA_DRIVER_MAX];
            if (interface_driver(root, wanted[i]->interface, drv, sizeof(drv)) == 1 &&
                strcmp(drv, wanted[i]->driver) == 0)
                back++;
            else if (!missing)
                missing = wanted[i];
        }
        if (back == want)
        {
            if (why_len)
                why[0] = '\0';
            return 0;
        }
        if (now_ms() > until)
        {
            if (rc == 0 && missing)
                snprintf(why, why_len, "%s did not come back on %s within %d ms",
                         missing->driver, missing->interface, wait_ms);
            return -1;
        }
        sleep_ms(50);
    }
}

size_t birria_default_bindings(const char *root, const char *port,
                               birria_binding_t *out, size_t max)
{
    if (!birria_port_valid(port) || max < 2u)
        return 0u;
    char dir[PATH_MAX];
    snprintf(dir, sizeof(dir), "%s/bus/usb/devices", sysroot(root));
    DIR *d = opendir(dir);
    if (!d)
        return 0u;
    size_t n = 0u;
    char wifi[BIRRIA_PORT_MAX + 8u] = "", bt[BIRRIA_PORT_MAX + 8u] = "";
    struct dirent *e;
    while ((e = readdir(d)) != NULL)
    {
        if (!is_port_interface(port, e->d_name))
            continue;
        char path[PATH_MAX];
        unsigned cls = 0u, num = 0u;
        if (strlen(e->d_name) >= sizeof(wifi) ||
            fmt_path(path, sizeof(path), dir, e->d_name, "bInterfaceClass") != 0 ||
            read_uint_attr(path, 16, &cls) != 0 ||
            fmt_path(path, sizeof(path), dir, e->d_name, "bInterfaceNumber") != 0 ||
            read_uint_attr(path, 16, &num) != 0)
            continue;
        if (cls == 0xffu && !wifi[0])
            memcpy(wifi, e->d_name, strlen(e->d_name) + 1u);
        else if (cls == 0xe0u && num == 0u)
            memcpy(bt, e->d_name, strlen(e->d_name) + 1u);
    }
    closedir(d);
    if (wifi[0])
    {
        snprintf(out[n].interface, sizeof(out[n].interface), "%s", wifi);
        snprintf(out[n].driver, sizeof(out[n].driver), "mt7921u");
        n++;
    }
    if (bt[0])
    {
        snprintf(out[n].interface, sizeof(out[n].interface), "%s", bt);
        snprintf(out[n].driver, sizeof(out[n].driver), "btusb");
        n++;
    }
    return n;
}

bool birria_port_owns_hci(const char *root, const char *port, int hci_dev)
{
    if (!birria_port_valid(port) || hci_dev < 0)
        return false;
    char path[PATH_MAX], real[PATH_MAX];
    snprintf(path, sizeof(path), "%s/class/bluetooth/hci%d/device", sysroot(root), hci_dev);
    if (!realpath(path, real))
        return false;
    const char *base = strrchr(real, '/');
    base = base ? base + 1 : real;
    return is_port_interface(port, base);
}
