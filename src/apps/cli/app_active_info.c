/**
 * @file app_active_info.c
 * @brief CLI output for Active Info Collection (see app_active_info.h).
 */

#include "app_active_info.h"

#include <inttypes.h>
#include <stdlib.h>
#include <string.h>

#include "bt_assigned_numbers.h"
#include "bt_lmp.h"
#include "hci_raw.h"

#define TRACKED_MAX 256u
#define WRAP_COL 72u

int app_print_hci_adapters(void)
{
    hci_adapter_t ads[HCI_MAX_ADAPTERS];
    int n = hci_list_adapters(ads, HCI_MAX_ADAPTERS);
    if (n < 0)
    {
        fprintf(stderr, "Bluetooth sockets are unavailable on this system.\n");
        return EXIT_FAILURE;
    }
    if (n == 0)
    {
        printf("No Bluetooth adapters found.\n");
        return EXIT_SUCCESS;
    }
    printf("Bluetooth adapters (for --hci):\n");
    for (int i = 0; i < n; i++)
    {
        char addr[18];
        hci_bdaddr_format(&ads[i].bdaddr, addr, sizeof(addr));
        printf("  hci%-3d %s  %s\n", ads[i].dev_id, addr,
               ads[i].up ? "up" : "down");
    }
    return EXIT_SUCCESS;
}

/* "<a> <b> ..." wrapped onto continuation lines indented by @p indent. */
static void print_wrapped(FILE *out, const char *text, unsigned int indent)
{
    unsigned int col = indent;
    const char *p = text;
    while (*p)
    {
        const char *sp = strchr(p, ' ');
        size_t len = sp ? (size_t)(sp - p) : strlen(p);
        if (col > indent && col + 1u + len > WRAP_COL)
        {
            fprintf(out, "\n%*s", (int)indent, "");
            col = indent;
        }
        else if (col > indent)
        {
            fputc(' ', out);
            col++;
        }
        fwrite(p, 1, len, out);
        col += (unsigned int)len;
        p += len;
        while (*p == ' ')
            p++;
    }
    fputc('\n', out);
}

static const char *state_text(const bredr_remote_info_t *ri)
{
    switch (ri->state)
    {
    case BREDR_REMOTE_INFO_PENDING: return "retrying";
    case BREDR_REMOTE_INFO_QUERYING: return "querying";
    case BREDR_REMOTE_INFO_COMPLETE: return "complete";
    case BREDR_REMOTE_INFO_GAVE_UP: return "gave up";
    default: return "--";
    }
}

void app_active_info_print(FILE *out, uint32_t lap, uint8_t uap,
                           const bredr_remote_info_t *ri)
{
    char features[1024];

    /* Paging needs only LAP+UAP; the NAP is 00:00 unless the driver
     * reported the full address. */
    const unsigned int nap = ri->nap_valid ? ri->nap : 0u;
    fprintf(out, "[Active Info] Central %02X:%02X:%02X:%02X:%02X:%02X (LAP %06" PRIX32 "%s)\n",
            nap >> 8, nap & 0xFFu, uap, (unsigned)((lap >> 16) & 0xFFu),
            (unsigned)((lap >> 8) & 0xFFu), (unsigned)(lap & 0xFFu), lap,
            ri->nap_valid ? ", full address from HCI" : ", NAP unknown");
    if (ri->have & BREDR_REMOTE_HAVE_NAME)
        fprintf(out, "  Device Name  : %s\n", ri->name);
    if (ri->have & BREDR_REMOTE_HAVE_VERSION)
    {
        fprintf(out, "  LMP Version  : %s (0x%x) LMP Subversion: 0x%x\n",
                bt_lmp_version_name(ri->lmp_version), ri->lmp_version,
                ri->lmp_subversion);
        fprintf(out, "  Manufacturer : %s (%u)\n",
                bt_assigned_company_name(ri->manufacturer), ri->manufacturer);
    }
    for (unsigned int page = 0; page < BREDR_REMOTE_FEATURE_PAGES; page++)
    {
        if (!(ri->pages_valid & (1u << page)))
            continue;
        const uint8_t *f = ri->features[page];
        fprintf(out, "  Features p%u  : 0x%02x 0x%02x 0x%02x 0x%02x 0x%02x 0x%02x 0x%02x 0x%02x\n",
                page, f[0], f[1], f[2], f[3], f[4], f[5], f[6], f[7]);
        if (bt_lmp_features_format(page, f, features, sizeof(features)) > 0u)
        {
            fprintf(out, "%*s", 17, "");
            print_wrapped(out, features, 17u);
        }
    }
    fprintf(out, "  Status       : %s", state_text(ri));
    if (ri->state != BREDR_REMOTE_INFO_COMPLETE && ri->last_error[0])
        fprintf(out, " (%s)", ri->last_error);
    fprintf(out, ", %u attempt%s\n", ri->attempts, ri->attempts == 1u ? "" : "s");
}

typedef struct {
    uint32_t lap;
    uint8_t uap;
    unsigned int have;
    int finished;
} tracked_t;

static tracked_t s_tracked[TRACKED_MAX];
static size_t s_tracked_count;

bool app_active_info_report(FILE *out, uint32_t lap, uint8_t uap,
                            const bredr_remote_info_t *ri)
{
    if (!ri || ri->state == BREDR_REMOTE_INFO_NONE)
        return false;
    const int finished = ri->state == BREDR_REMOTE_INFO_COMPLETE ||
                         ri->state == BREDR_REMOTE_INFO_GAVE_UP;

    tracked_t *t = NULL;
    for (size_t i = 0; i < s_tracked_count; i++)
        if (s_tracked[i].lap == lap)
            t = &s_tracked[i];
    if (!t)
    {
        if (s_tracked_count >= TRACKED_MAX)
            return false;
        t = &s_tracked[s_tracked_count++];
        memset(t, 0, sizeof(*t));
        t->lap = lap;
        t->uap = uap;
    }
    if (t->uap != uap)
    {
        t->uap = uap;
        t->have = 0u;
        t->finished = 0;
    }
    /* New fields, or the end of collection (once). Silent while pending
     * with nothing new, so retries don't spam the packet list. */
    const bool grew = (ri->have & ~t->have) != 0u;
    const bool ended = finished && !t->finished;
    if (!grew && !ended)
        return false;
    t->have |= ri->have;
    t->finished = finished;
    app_active_info_print(out, lap, uap, ri);
    return true;
}
