/**
 * @file priv_helper.h
 * @brief Locate, spawn and talk to supertooth's small privileged helpers.
 *
 * supertooth-hci-helper (Active Info Collection) and supertooth-radio-helper
 * (BirriaSDR dongle takeover) both run as a child on a socketpair wired to
 * their stdin/stdout, either directly (file capabilities) or through pkexec,
 * and greet the parent with a fixed-size hello whose first word is a magic.
 * Linux only; elsewhere every call fails cleanly.
 */
#ifndef PRIV_HELPER_H
#define PRIV_HELPER_H

#include <stddef.h>
#include <stdint.h>
#include <sys/types.h>

/** Monotonic milliseconds. */
double priv_helper_mono_ms(void);

/**
 * Find helper executable @p name: $@p env_var (absolute path), then next to
 * this executable, the build tree (`../<build_subdir>/<name>`), the install
 * layouts (`../libexec[/supertooth]`, `../lib/supertooth`) and the system
 * libexec directories. 0 and the path in @p out, or -1.
 */
int priv_helper_find(const char *name, const char *env_var,
                     const char *build_subdir, char *out, size_t len);

/** Find @p name (e.g. "pkexec") in the trusted system bin dirs. 0 or -1. */
int priv_helper_find_in_path(const char *name, char *out, size_t len);

/** Return nonzero to abandon a read (checked about every 200 ms). */
typedef int (*priv_helper_cancel_fn)(void *user);

/**
 * Read exactly @p n bytes within @p timeout_ms (< 0 = no limit). When
 * @p cancel reports nonzero, give up @p grace_ms later. 0 on success, -1 on
 * EOF, error, timeout or cancel.
 */
int priv_helper_read_full(int fd, void *buf, size_t n, int timeout_ms,
                          priv_helper_cancel_fn cancel, void *user,
                          int grace_ms);

/** Send all @p n bytes (no SIGPIPE). 0 or -1. */
int priv_helper_send_full(int fd, const void *buf, size_t n);

/**
 * Spawn @p argv with a socketpair on its stdin/stdout and read its
 * @p hello_len-byte hello into @p hello within @p timeout_ms (pkexec may wait
 * for a password). The hello must start with the 32-bit @p magic.
 *
 * @return 0: running, *out_pid / *out_sock set, the caller owns them.
 *         > 0: posix_spawn/socketpair errno, nothing started.
 *         -1: it started but sent no valid hello (denied, failed, wrong
 *             binary); it has been reaped and its socket closed.
 */
int priv_helper_spawn(char *const argv[], void *hello, size_t hello_len,
                      uint32_t magic, int timeout_ms,
                      pid_t *out_pid, int *out_sock);

/**
 * Wait up to @p wait_ms for @p *pid to exit, then SIGTERM it (only effective
 * when it runs as us). Sets *pid to 0. No-op for *pid <= 0.
 */
void priv_helper_reap(pid_t *pid, int wait_ms);

#endif /* PRIV_HELPER_H */
