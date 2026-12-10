/**
 * @file bt_oui.c
 * @brief IEEE OUI lookup from the system registry (see bt_oui.h).
 */

#include "bt_oui.h"

#include <ctype.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef struct {
    uint64_t prefix;   /* left-aligned in 48 bits */
    uint8_t  bits;     /* 24 (MA-L), 28 (MA-M), 36 (MA-S) */
    uint32_t name;     /* offset into names */
} oui_entry_t;

static pthread_mutex_t g_lock = PTHREAD_MUTEX_INITIALIZER;
static int g_tried;
static oui_entry_t *g_entries;
static size_t g_count, g_cap;
static char *g_names;
static size_t g_names_len, g_names_cap;

static const char *const k_paths[] = {
    "/usr/lib/udev/hwdb.d/20-OUI.hwdb",
    "/lib/udev/hwdb.d/20-OUI.hwdb",
    "/etc/udev/hwdb.d/20-OUI.hwdb",
    "/usr/share/hwdata/oui.txt",
    "/usr/share/ieee-data/oui.txt",
    "/usr/share/misc/oui.txt",
};

static void clear_locked(void)
{
    free(g_entries);
    free(g_names);
    g_entries = NULL;
    g_names = NULL;
    g_count = g_cap = g_names_len = g_names_cap = 0u;
}

static int add_entry(uint64_t prefix, unsigned int bits, const char *name)
{
    size_t n = strlen(name);
    while (n && isspace((unsigned char)name[n - 1]))
        n--;
    if (n == 0u)
        return 0;
    if (g_count == g_cap)
    {
        size_t cap = g_cap ? g_cap * 2u : 4096u;
        oui_entry_t *e = realloc(g_entries, cap * sizeof(*e));
        if (!e)
            return -1;
        g_entries = e;
        g_cap = cap;
    }
    if (g_names_len + n + 1u > g_names_cap)
    {
        size_t cap = g_names_cap ? g_names_cap * 2u : 256u * 1024u;
        while (cap < g_names_len + n + 1u)
            cap *= 2u;
        char *p = realloc(g_names, cap);
        if (!p)
            return -1;
        g_names = p;
        g_names_cap = cap;
    }
    memcpy(g_names + g_names_len, name, n);
    g_names[g_names_len + n] = '\0';
    g_entries[g_count].prefix = prefix << (48u - bits);
    g_entries[g_count].bits = (uint8_t)bits;
    g_entries[g_count].name = (uint32_t)g_names_len;
    g_count++;
    g_names_len += n + 1u;
    return 0;
}

/* Hex digits at @p s up to a non-hex char; returns the digit count. */
static unsigned int parse_hex(const char *s, uint64_t *v)
{
    unsigned int n = 0u;
    *v = 0u;
    while (n < 12u && isxdigit((unsigned char)s[n]))
    {
        char c = s[n];
        unsigned int d = (unsigned int)(c <= '9' ? c - '0' : (c | 0x20) - 'a' + 10);
        *v = (*v << 4) | d;
        n++;
    }
    return n;
}

static int cmp_entry(const void *a, const void *b)
{
    const oui_entry_t *x = a, *y = b;
    if (x->prefix != y->prefix)
        return x->prefix < y->prefix ? -1 : 1;
    return (int)x->bits - (int)y->bits;
}

static int load_file_locked(const char *path)
{
    FILE *f = fopen(path, "r");
    if (!f)
        return -1;
    clear_locked();
    char line[512];
    uint64_t pending = 0u;
    unsigned int pending_bits = 0u;
    while (fgets(line, sizeof(line), f))
    {
        uint64_t v;
        unsigned int nd;
        if (strncmp(line, "OUI:", 4) == 0)
        {
            /* hwdb: "OUI:A4C138*" then " ID_OUI_FROM_DATABASE=Name" */
            nd = parse_hex(line + 4, &v);
            pending_bits = (nd >= 6u && line[4 + nd] == '*') ? nd * 4u : 0u;
            pending = v;
        }
        else if (pending_bits && strncmp(line, " ID_OUI_FROM_DATABASE=", 22) == 0)
        {
            add_entry(pending, pending_bits, line + 22);
            pending_bits = 0u;
        }
        else if (strlen(line) > 18u && isxdigit((unsigned char)line[0]) && line[2] == '-' &&
                 line[5] == '-' && strstr(line, "(hex)"))
        {
            /* IEEE oui.txt: "00-00-15   (hex)\t\tDATAPOINT CORPORATION" */
            char hex[7] = {line[0], line[1], line[3], line[4], line[6], line[7], 0};
            if (parse_hex(hex, &v) == 6u)
            {
                const char *name = strstr(line, "(hex)") + 5;
                while (*name == ' ' || *name == '\t')
                    name++;
                add_entry(v, 24u, name);
            }
        }
    }
    fclose(f);
    if (g_count)
        qsort(g_entries, g_count, sizeof(*g_entries), cmp_entry);
    return (int)g_count;
}

static int load_locked(const char *path)
{
    g_tried = 1;
    if (path)
    {
        if (load_file_locked(path) > 0)
            return (int)g_count;
        clear_locked();
        return -1;
    }
    const char *env = getenv("SUPERTOOTH_OUI_DB");
    if (env && *env && load_file_locked(env) > 0)
        return (int)g_count;
    for (size_t i = 0; i < sizeof(k_paths) / sizeof(k_paths[0]); i++)
        if (load_file_locked(k_paths[i]) > 0)
            return (int)g_count;
    clear_locked();
    return -1;
}

int bt_oui_load(const char *path)
{
    pthread_mutex_lock(&g_lock);
    int n = load_locked(path);
    pthread_mutex_unlock(&g_lock);
    return n;
}

int bt_oui_available(void)
{
    pthread_mutex_lock(&g_lock);
    if (!g_tried)
        load_locked(NULL);
    int ok = g_count > 0u;
    pthread_mutex_unlock(&g_lock);
    return ok;
}

/* Last entry with prefix <= key, by binary search. */
static size_t upper_bound(uint64_t key)
{
    size_t lo = 0u, hi = g_count;
    while (lo < hi)
    {
        size_t mid = lo + (hi - lo) / 2u;
        if (g_entries[mid].prefix <= key)
            lo = mid + 1u;
        else
            hi = mid;
    }
    return lo;
}

const char *bt_oui_lookup(uint64_t addr)
{
    const char *found = NULL;
    addr &= 0xFFFFFFFFFFFFull;
    pthread_mutex_lock(&g_lock);
    if (!g_tried)
        load_locked(NULL);
    /* Longest match: try each block size, most specific first. */
    static const uint8_t sizes[] = {36u, 28u, 24u};
    for (size_t s = 0; s < 3u && !found; s++)
    {
        uint64_t key = addr & ~((1ull << (48u - sizes[s])) - 1u);
        for (size_t i = upper_bound(key); i-- > 0u;)
        {
            if (g_entries[i].prefix != key)
                break;
            if (g_entries[i].bits == sizes[s])
            {
                found = g_names + g_entries[i].name;
                break;
            }
        }
    }
    pthread_mutex_unlock(&g_lock);
    return found;
}
