/**
 * @file birria_sysfs.h
 * @brief Linux sysfs plumbing for taking a BirriaSDR dongle from its kernel
 *        drivers and handing it back.
 *
 * A BirriaSDR receiver is an MT7921AU USB Wi-Fi/Bluetooth card. While it is
 * a normal card, mt7921u owns its Wi-Fi interface (class ff/ff/ff) and btusb
 * its Bluetooth interfaces. A session unbinds them (takeover) and binds them
 * again afterwards (release). Notes from the hardware:
 *  - Unbinding is enough: no power cycle. Never use the hub port's `disable`
 *    attribute: the dongle then falls back to the USB 2 peer port until it is
 *    replugged.
 *  - btusb only binds on the first Bluetooth interface (:1.0), not on the
 *    :1.1/:1.2 it also claims, so release binds each driver on the lowest
 *    interface it held.
 *
 * Devices are named by USB port path ("8-1", "3-2.4"): the MT7921AU's serial
 * number is a constant. Every function takes @p root, the sysfs mount point
 * (NULL = "/sys"), so tests run against a fake tree. Used by both
 * supertooth-radio-helper (root) and the birria backend (unprivileged reads).
 * No libusb or libbirriasdr dependency.
 */
#ifndef BIRRIA_SYSFS_H
#define BIRRIA_SYSFS_H

#include <stdbool.h>
#include <stddef.h>

#define BIRRIA_PORT_MAX 32u      /* "<bus>-<p>.<p>..." incl. NUL */
#define BIRRIA_DRIVER_MAX 32u
#define BIRRIA_MAX_BINDINGS 8u

/** One interface a driver was bound to before takeover. */
typedef struct
{
    char interface[BIRRIA_PORT_MAX + 8u];   /* e.g. "8-1:1.3" */
    char driver[BIRRIA_DRIVER_MAX];         /* e.g. "mt7921u" */
} birria_binding_t;

/** Syntactic check: "<bus>-<port>[.<port>...]" with decimal numbers. */
bool birria_port_valid(const char *port);

/** USB VID:PID of a BirriaSDR-capable MT7921AU (0e8d:7961, 3574:6211, 0846:9060). */
bool birria_usb_id_supported(unsigned vid, unsigned pid);

/** Port path of the USB device at @p bus / @p devnum. 0 or -1. */
int birria_port_for_busdev(const char *root, unsigned bus, unsigned devnum,
                           char *out, size_t len);

/** Whether @p port exists and is a supported dongle (reads idVendor/idProduct). */
bool birria_port_supported(const char *root, const char *port);

/**
 * The (interface, driver) pairs currently bound on @p port's interfaces,
 * sorted by interface name. Returns the count (0 = free), or -1.
 */
int birria_port_bindings(const char *root, const char *port,
                         birria_binding_t *out, size_t max);

/**
 * Unbind every driver on @p port, recording what was bound in @p rec
 * (*n entries). Waits up to @p wait_ms for all interfaces to be free (the
 * first btusb unbind can take ~9 s of HCI timeouts).
 * 0 = free; -1 = still bound or I/O error (message in @p why); what was
 * unbound is in @p rec either way, so the caller can release it.
 */
int birria_port_takeover(const char *root, const char *port,
                         birria_binding_t *rec, size_t max, size_t *n,
                         int wait_ms, char *why, size_t why_len);

/**
 * Bind each recorded driver again on the lowest interface it held, then wait
 * up to @p wait_ms for each to come back. Interfaces already bound to it are
 * left alone (idempotent). 0 = all back; -1 = message in @p why.
 */
int birria_port_release(const char *root, const char *port,
                        const birria_binding_t *rec, size_t n,
                        int wait_ms, char *why, size_t why_len);

/**
 * The standard recordings for a hand recovery (`--release <port>`): mt7921u
 * on the vendor-class (ff) interface, btusb on interface 0. Returns the count.
 */
size_t birria_default_bindings(const char *root, const char *port,
                               birria_binding_t *out, size_t max);

/** Whether hci@p hci_dev is @p port's own Bluetooth controller. */
bool birria_port_owns_hci(const char *root, const char *port, int hci_dev);

#endif /* BIRRIA_SYSFS_H */
