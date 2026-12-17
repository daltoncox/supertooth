/**
 * @file radio_helper_proto.h
 * @brief Wire protocol between the birria backend and supertooth-radio-helper.
 *
 * The helper is spawned per session as `supertooth-radio-helper <port>` (via
 * pkexec unless we are root) on a socketpair wired to its stdin/stdout. It
 * validates the port and greets with a hello, then serves fixed-size
 * requests. It hands the dongle back (RELEASE) on request, on EOF (the
 * session ended or was killed), and on SIGTERM. It ignores SIGINT/SIGHUP:
 * a terminal Ctrl-C reaches it too, and it must not rebind the drivers
 * while the session still holds the device; the session's EOF follows.
 * Same machine, same build: native endianness.
 */
#ifndef RADIO_HELPER_PROTO_H
#define RADIO_HELPER_PROTO_H

#include <stdint.h>

#define RADIO_HELPER_NAME "supertooth-radio-helper"
#define RADIO_HELPER_MAGIC 0x53545248u   /* "STRH" */

enum
{
    RADIO_HELPER_OP_TAKEOVER = 1,   /* unbind the dongle's drivers */
    RADIO_HELPER_OP_RELEASE = 2,    /* bind them again */
};

typedef struct
{
    uint32_t magic;
    int32_t status;     /* 0 ready, else errno-style */
    char msg[160];
} radio_helper_hello_t;

typedef struct
{
    uint32_t magic;
    uint32_t op;
} radio_helper_req_t;

typedef struct
{
    uint32_t magic;
    int32_t status;     /* 0 done, else errno-style */
    uint32_t count;     /* TAKEOVER: interfaces that were bound */
    char msg[200];      /* drivers taken ("mt7921u btusb") or the error */
} radio_helper_resp_t;

#endif /* RADIO_HELPER_PROTO_H */
