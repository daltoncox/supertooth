#define _GNU_SOURCE
#include "priv_helper.h"

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

double priv_helper_mono_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec * 1e3 + (double)ts.tv_nsec / 1e6;
}

#if defined(__linux__)

#include <limits.h>
#include <poll.h>
#include <signal.h>
#include <spawn.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>

extern char **environ;

static int is_executable(const char *path)
{
    return path && access(path, X_OK) == 0;
}

int priv_helper_find(const char *name, const char *env_var,
                     const char *build_subdir, char *out, size_t len)
{
    if (!name || !out || len == 0u)
        return -1;
    const char *env = env_var ? getenv(env_var) : NULL;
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
            char build_rel[96];
            snprintf(build_rel, sizeof(build_rel), "/../%s/",
                     build_subdir ? build_subdir : name);
            const char *const rel[] = {
                "/",
                build_rel,                  /* build tree */
                "/../libexec/",             /* /opt/supertooth */
                "/../libexec/supertooth/",
                "/../lib/supertooth/",
            };
            for (size_t i = 0; i < sizeof(rel) / sizeof(rel[0]); i++)
            {
                char cand[PATH_MAX + 192];
                char real[PATH_MAX];
                snprintf(cand, sizeof(cand), "%s%s%s", exe, rel[i], name);
                if (realpath(cand, real) && is_executable(real))
                {
                    snprintf(out, len, "%s", real);
                    return 0;
                }
            }
        }
    }
    static const char *const sys[] = {
        "/usr/libexec/supertooth/",
        "/usr/lib/supertooth/",
        "/usr/local/libexec/supertooth/",
    };
    for (size_t i = 0; i < sizeof(sys) / sizeof(sys[0]); i++)
    {
        char cand[PATH_MAX];
        snprintf(cand, sizeof(cand), "%s%s", sys[i], name);
        if (is_executable(cand))
        {
            snprintf(out, len, "%s", cand);
            return 0;
        }
    }
    return -1;
}

int priv_helper_find_in_path(const char *name, char *out, size_t len)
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

int priv_helper_read_full(int fd, void *buf, size_t n, int timeout_ms,
                          priv_helper_cancel_fn cancel, void *user,
                          int grace_ms)
{
    uint8_t *p = (uint8_t *)buf;
    double start = priv_helper_mono_ms(), cancel_at = 0.0;
    while (n > 0u)
    {
        double now = priv_helper_mono_ms();
        if (timeout_ms >= 0 && now - start > timeout_ms)
            return -1;
        if (cancel && cancel(user))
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

int priv_helper_send_full(int fd, const void *buf, size_t n)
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

void priv_helper_reap(pid_t *pid, int wait_ms)
{
    if (!pid || *pid <= 0)
        return;
    double until = priv_helper_mono_ms() + wait_ms;
    for (;;)
    {
        pid_t r = waitpid(*pid, NULL, WNOHANG);
        if (r == *pid || (r < 0 && errno != EINTR))
            break;
        if (priv_helper_mono_ms() > until)
        {
            /* Only works when the helper runs as us (file caps). */
            kill(*pid, SIGTERM);
            waitpid(*pid, NULL, WNOHANG);
            break;
        }
        struct timespec ts = {0, 20 * 1000 * 1000};
        nanosleep(&ts, NULL);
    }
    *pid = 0;
}

int priv_helper_spawn(char *const argv[], void *hello, size_t hello_len,
                      uint32_t magic, int timeout_ms,
                      pid_t *out_pid, int *out_sock)
{
    int sv[2];
    if (!argv || !argv[0] || !hello || hello_len < sizeof(uint32_t) ||
        !out_pid || !out_sock)
        return EINVAL;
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
    uint32_t got_magic = 0u;
    memset(hello, 0, hello_len);
    if (priv_helper_read_full(sv[0], hello, hello_len, timeout_ms,
                              NULL, NULL, 0) != 0 ||
        (memcpy(&got_magic, hello, sizeof(got_magic)), got_magic != magic))
    {
        close(sv[0]);
        priv_helper_reap(&pid, 2000);
        return -1;
    }
    *out_pid = pid;
    *out_sock = sv[0];
    return 0;
}

#else /* !__linux__ */

int priv_helper_find(const char *name, const char *env_var,
                     const char *build_subdir, char *out, size_t len)
{
    (void)name; (void)env_var; (void)build_subdir; (void)out; (void)len;
    return -1;
}
int priv_helper_find_in_path(const char *name, char *out, size_t len)
{
    (void)name; (void)out; (void)len;
    return -1;
}
int priv_helper_read_full(int fd, void *buf, size_t n, int timeout_ms,
                          priv_helper_cancel_fn cancel, void *user,
                          int grace_ms)
{
    (void)fd; (void)buf; (void)n; (void)timeout_ms; (void)cancel; (void)user;
    (void)grace_ms;
    return -1;
}
int priv_helper_send_full(int fd, const void *buf, size_t n)
{
    (void)fd; (void)buf; (void)n;
    return -1;
}
int priv_helper_spawn(char *const argv[], void *hello, size_t hello_len,
                      uint32_t magic, int timeout_ms,
                      pid_t *out_pid, int *out_sock)
{
    (void)argv; (void)hello; (void)hello_len; (void)magic; (void)timeout_ms;
    (void)out_pid; (void)out_sock;
    return ENOSYS;
}
void priv_helper_reap(pid_t *pid, int wait_ms)
{
    (void)wait_ms;
    if (pid)
        *pid = 0;
}

#endif
