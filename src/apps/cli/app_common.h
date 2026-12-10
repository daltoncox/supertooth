#ifndef APP_COMMON_H
#define APP_COMMON_H

#include <stddef.h>

#include "radio_common.h"
#include "session.h"

typedef enum
{
    APP_OUTPUT_MODE_FULL = 0,
    APP_OUTPUT_MODE_SUMMARY = 1,
    APP_OUTPUT_MODE_DEVICES = 2
} app_output_mode_t;

/* Parsed "<type>:<id>" device spec, e.g. "hackrf:b25062dc22113a0b".
 * @p id points into argv, so it remains valid for the program's lifetime. */
typedef struct
{
    radio_device_type_t type;
    const char *id;
} app_device_spec_t;

void app_output_lock(void);
void app_output_unlock(void);
/** Route SIGINT/SIGTERM to session_request_stop(@p session); NULL restores
 *  the default handlers (call before destroying the session). */
void app_install_sigint_handler(session_t *session);

/**
 * Print the numbered device list (see radio_enumerate_devices()) for the
 * bare `-d` / `--device` form, then return. Numbers are the `-d <n>`
 * selection indices.
 * @return EXIT_SUCCESS on completion, EXIT_FAILURE on enumeration error.
 */
int app_print_available_devices(const char *argv0);

/**
 * Resolve a `-d` argument to a live device. Accepted forms:
 *   <n>          1-based index into the numbered `-d` listing,
 *   <type>       first device of that type (e.g. "hackrf"),
 *   <type>:<id> explicit device (e.g. "hackrf:b25062dc22113a0b").
 * Every form is re-validated against current hardware, so a device that
 * vanished since the listing still fails cleanly. On success @p out is
 * populated with a process-lifetime id and 0 is returned. On failure a
 * diagnostic (referencing @p argv0) is printed and non-zero returned.
 */
int app_resolve_device_arg(const char *argv0, const char *arg,
                           app_device_spec_t *out);

/**
 * Pick the default live device (runs without an explicit `-d`): entry #1
 * of the sorted inventory. On success @p out is populated with a
 * process-lifetime id and 0 is returned. On no-device the friendly "No
 * devices found" message (referencing @p argv0) is printed and non-zero
 * returned.
 */
int app_pick_default_device(const char *argv0, app_device_spec_t *out);

/**
 * Default live device type when the user passes no `-d` flag: HackRF when
 * compiled in, otherwise bladeRF, otherwise file (validation-only).
 */
radio_device_type_t app_default_device_type(void);

/**
 * Print the resolved gain selection as a banner line ("Gain : ..."),
 * formatted per device type (raw -g value when explicit, device default
 * otherwise). FILE prints "(n/a - replay)".
 */
void app_print_gain_summary(radio_device_type_t type,
                            const radio_gain_spec_t *spec);

/**
 * Resolve the raw `-g/--gain` argument (NULL = flag omitted → device
 * defaults) into @p out for @p type. On malformed/out-of-range input
 * prints "Invalid --gain ...", the device-specific help, and returns
 * non-zero. @p argv0 is used only for diagnostics.
 */
int app_resolve_gain_spec(const char *argv0, radio_device_type_t type,
                          const char *raw, radio_gain_spec_t *out);

/**
 * Print a per-stage breakdown of dropped blocks from a session summary
 * (see session_dropped_blocks_breakdown). Each stage (rf / work / out)
 * reports producer-side (pool exhausted) vs consumer-side (reader queue
 * full) drops, plus dropped slices at the PFB work queue, so the user can
 * see WHERE in the pipeline blocks were lost.
 */
void app_print_drop_breakdown(const session_drop_breakdown_t *b);

#endif
