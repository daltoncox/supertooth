/* Device-list export (models/device_export.c) and record ordering
 * (service/device_records.c): CSV columns and quoting, the formula guard,
 * JSON typing / escaping / nested data, the one-field TXT lists, and the
 * tmp + rename file path. */
#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

#include "device_export.h"
#include "device_records.h"
#include "test_assert.h"

static device_record_t base(entity_kind_t kind, uint64_t id, const char *proto)
{
    device_record_t r;
    memset(&r, 0, sizeof(r));
    r.kind = kind;
    r.id = id;
    r.lt_slot = DEVICE_RECORD_LT_NONE;
    snprintf(r.proto, sizeof(r.proto), "%s", proto);
    r.first_seen_ms = 1765980000123ull; /* 2025-12-17T14:00:00.123Z */
    r.last_seen_ms = 1765980060000ull;
    r.total_packets = 42u;
    return r;
}

/* Fixture: one row of each kind, with awkward strings. */
static size_t make_records(device_record_t *r)
{
    size_t n = 0u;

    /* LE advertiser: formula-looking name, a list, a valid RSSI. */
    r[n] = base(ENTITY_BLE_DEVICE, ((uint64_t)DEVICE_RECORD_NS_LE << 32) | 1u, "LE");
    snprintf(r[n].type, sizeof(r[n].type), "PUBLIC");
    snprintf(r[n].addr, sizeof(r[n].addr), "AA:BB:CC:DD:EE:01");
    snprintf(r[n].name, sizeof(r[n].name), "=SUM(A1)");
    snprintf(r[n].identifier, sizeof(r[n].identifier), "=SUM(A1)");
    snprintf(r[n].services, sizeof(r[n].services),
             "Heart Rate (0x180D), Battery (0x180F, v2)");
    r[n].rssi_valid = true;
    r[n].rssi_db = -61.54f;
    r[n].tx_power_valid = true;
    r[n].tx_power = -4;
    n++;

    /* LE advertiser: comma, quote, newline, control char, bad UTF-8, no RSSI. */
    r[n] = base(ENTITY_BLE_DEVICE, ((uint64_t)DEVICE_RECORD_NS_LE << 32) | 2u, "LE");
    snprintf(r[n].addr, sizeof(r[n].addr), "AA:BB:CC:DD:EE:02");
    snprintf(r[n].name, sizeof(r[n].name), "a,\"b\"\nc\x01 \xff caf\xc3\xa9");
    n++;

    /* BR/EDR piconet. */
    uint64_t pic = ((uint64_t)DEVICE_RECORD_NS_BREDR << 32) | 7u;
    r[n] = base(ENTITY_BREDR_CONNECTION, pic, "BR/EDR");
    r[n].group_id = pic;
    snprintf(r[n].addr, sizeof(r[n].addr), "0x5A123456");
    r[n].has_lap = true;
    r[n].lap = 0x123456u;
    r[n].uap = 0x5Au;
    r[n].uap_valid = true;
    r[n].clock_locked = true;
    snprintf(r[n].bredr_clock, sizeof(r[n].bredr_clock), "0x1234560");
    memset(r[n].afh_map, '?', 79);
    r[n].afh_map[0] = '#';
    r[n].afh_map[1] = '#';
    r[n].afh_map[78] = '.';
    r[n].afh_used = 2;
    r[n].afh_unused = 1;
    r[n].phy_count = 5u;
    r[n].phy_packets[0] = 12u;
    r[n].phy_packets[2] = 840u;
    snprintf(r[n].phy_mix, sizeof(r[n].phy_mix), "BR 12, EDR 3M 840");
    r[n].pkt_type_count = 2u;
    snprintf(r[n].pkt_types[0].name, sizeof(r[n].pkt_types[0].name), "DM1");
    r[n].pkt_types[0].from_central = 3u;
    r[n].pkt_types[0].to_central = 4u;
    snprintf(r[n].pkt_types[1].name, sizeof(r[n].pkt_types[1].name), "Unidentified");
    r[n].pkt_types[1].undirected = 9u;
    n++;

    /* Its Central, with active info and LMP page 0. */
    r[n] = base(ENTITY_BREDR_DEVICE, ((uint64_t)DEVICE_RECORD_NS_BREDR << 32) | 8u, "BR/EDR");
    r[n].group_id = pic;
    r[n].lt_slot = DEVICE_RECORD_LT_CENTRAL;
    snprintf(r[n].addr, sizeof(r[n].addr), "0x5A123456");
    snprintf(r[n].label, sizeof(r[n].label), "Central");
    snprintf(r[n].bdaddr, sizeof(r[n].bdaddr), "00:00:5A:12:34:56");
    r[n].nap_known = false;
    r[n].active_state = BREDR_REMOTE_INFO_COMPLETE;
    snprintf(r[n].active_status, sizeof(r[n].active_status), "complete, 1 attempt");
    r[n].lmp_pages_valid = 1u;
    r[n].lmp_features[0][0] = 0x01u; /* 3-slot packets */
    n++;

    /* An eSCO LT_ADDR. */
    r[n] = base(ENTITY_BREDR_DEVICE, ((uint64_t)DEVICE_RECORD_NS_BREDR << 32) | 9u, "BR/EDR");
    r[n].group_id = pic;
    r[n].lt_slot = 2;
    r[n].esco_state = BREDR_ESCO_YES;
    r[n].esco_interval_slots = 12u;
    n++;

    /* LE connection. */
    r[n] = base(ENTITY_BLE_CONNECTION, ((uint64_t)DEVICE_RECORD_NS_LE << 32) | 3u, "LE");
    r[n].access_address = 0x8E89BED6u;
    r[n].crc_init = 0x123456u;
    r[n].crc_init_confirmed = true;
    r[n].phy_count = 4u;
    r[n].phy_packets[1] = 5u;
    n++;
    return n;
}

/* ---- Minimal RFC 4180 reader for the checks ---------------------------- */

typedef struct
{
    char *cells[128];
    size_t count;
} csv_row_t;

/* Parse one record from *p (advancing it); cells are malloc'd. */
static int csv_next(const char **p, csv_row_t *row)
{
    row->count = 0u;
    if (!**p)
        return 0;
    for (;;)
    {
        char buf[1024];
        size_t len = 0u;
        if (**p == '"')
        {
            (*p)++;
            for (;;)
            {
                if (**p == '"' && (*p)[1] == '"') { buf[len++] = '"'; *p += 2; }
                else if (**p == '"') { (*p)++; break; }
                else if (!**p) break;
                else buf[len++] = *(*p)++;
            }
        }
        else
            while (**p && **p != ',' && **p != '\n')
                buf[len++] = *(*p)++;
        buf[len] = '\0';
        if (row->count < 128u)
            row->cells[row->count++] = strdup(buf);
        if (**p == ',') { (*p)++; continue; }
        if (**p == '\n') (*p)++;
        return 1;
    }
}

static void csv_free(csv_row_t *row)
{
    for (size_t i = 0; i < row->count; i++)
        free(row->cells[i]);
    row->count = 0u;
}

static int col_index(const char *name)
{
    for (size_t i = 0; i < device_export_csv_column_count(); i++)
        if (strcmp(device_export_csv_column_name(i), name) == 0)
            return (int)i;
    return -1;
}

static char *render(int json, const device_record_t *r, size_t n)
{
    char *buf = NULL;
    size_t len = 0u;
    FILE *f = open_memstream(&buf, &len);
    int rc = json ? device_export_json(f, r, n, "v9.9.9", 1765980000000ull)
                  : device_export_csv(f, r, n);
    CHECK(rc == 0, "%s writer failed", json ? "json" : "csv");
    fclose(f);
    return buf;
}

static void test_csv(void)
{
    device_record_t r[8];
    size_t n = make_records(r);
    char *out = render(0, r, n);
    const size_t ncol = device_export_csv_column_count();

    const char *p = out;
    csv_row_t row;
    CHECK(csv_next(&p, &row) == 1, "no header");
    CHECK(row.count == ncol, "header has %zu cells, want %zu", row.count, ncol);
    CHECK(row.count && strcmp(row.cells[0], "id") == 0, "first column is not id");
    csv_free(&row);

    const int c_name = col_index("name"), c_rssi = col_index("rssi_dbm");
    const int c_services = col_index("services"), c_first = col_index("first_seen");
    const int c_lt = col_index("lt_addr"), c_role = col_index("role");
    const int c_transport = col_index("transport"), c_crc = col_index("crc_init");
    const int c_lmp0 = col_index("lmp_features_p0"), c_aa = col_index("access_address");
    const int c_tx = col_index("tx_power_dbm"), c_clock = col_index("bredr_clock");
    CHECK(c_name >= 0 && c_rssi >= 0 && c_services >= 0 && c_first >= 0 && c_lt >= 0 &&
              c_role >= 0 && c_transport >= 0 && c_crc >= 0 && c_lmp0 >= 0 &&
              c_aa >= 0 && c_tx >= 0 && c_clock >= 0,
          "missing a column");

    size_t rows = 0u;
    while (csv_next(&p, &row))
    {
        CHECK(row.count == ncol, "row %zu has %zu cells, want %zu", rows, row.count, ncol);
        if (row.count == ncol)
        {
            switch (rows)
            {
            case 0:
                CHECK(strcmp(row.cells[c_name], "'=SUM(A1)") == 0,
                      "formula not guarded: '%s'", row.cells[c_name]);
                CHECK(strcmp(row.cells[c_rssi], "-61.5") == 0,
                      "rssi '%s' (numbers are never guarded)", row.cells[c_rssi]);
                CHECK(strcmp(row.cells[c_tx], "-4") == 0, "tx '%s'", row.cells[c_tx]);
                CHECK(strcmp(row.cells[c_services],
                             "Heart Rate (0x180D), Battery (0x180F, v2)") == 0,
                      "services '%s'", row.cells[c_services]);
                CHECK(strcmp(row.cells[c_first], "2025-12-17T14:00:00.123Z") == 0,
                      "first_seen '%s'", row.cells[c_first]);
                break;
            case 1:
                CHECK(strcmp(row.cells[c_name],
                             "a,\"b\"\nc\x01 \xef\xbf\xbd caf\xc3\xa9") == 0,
                      "quoted name did not round-trip: '%s'", row.cells[c_name]);
                CHECK(row.cells[c_rssi][0] == '\0', "invalid rssi not empty");
                break;
            case 2:
                CHECK(strcmp(row.cells[c_clock], "0x1234560") == 0, "clock '%s'",
                      row.cells[c_clock]);
                CHECK(row.cells[c_role][0] == '\0', "piconet has a role");
                break;
            case 3:
                CHECK(strcmp(row.cells[c_role], "central") == 0, "role '%s'",
                      row.cells[c_role]);
                CHECK(row.cells[c_lt][0] == '\0', "central has an lt_addr");
                CHECK(strcmp(row.cells[c_lmp0], "01 00 00 00 00 00 00 00") == 0,
                      "lmp p0 '%s'", row.cells[c_lmp0]);
                break;
            case 4:
                CHECK(strcmp(row.cells[c_lt], "2") == 0, "lt_addr '%s'", row.cells[c_lt]);
                CHECK(strcmp(row.cells[c_transport], "eSCO") == 0, "transport '%s'",
                      row.cells[c_transport]);
                break;
            case 5:
                CHECK(strcmp(row.cells[c_aa], "0x8E89BED6") == 0, "aa '%s'",
                      row.cells[c_aa]);
                CHECK(strcmp(row.cells[c_crc], "0x123456") == 0, "crc '%s'",
                      row.cells[c_crc]);
                break;
            }
        }
        csv_free(&row);
        rows++;
    }
    CHECK(rows == n, "%zu data rows, want %zu", rows, n);
    free(out);
}

/* Braces/brackets balance outside strings and every string is closed. */
static int json_balanced(const char *s)
{
    int depth = 0;
    int in_str = 0;
    for (; *s; s++)
    {
        if (in_str)
        {
            if (*s == '\\') { s++; continue; }
            if (*s == '"') in_str = 0;
            else if ((unsigned char)*s < 0x20u) return 0; /* raw control char */
            continue;
        }
        if (*s == '"') in_str = 1;
        else if (*s == '{' || *s == '[') depth++;
        else if (*s == '}' || *s == ']') { if (--depth < 0) return 0; }
    }
    return depth == 0 && !in_str;
}

static void expect_in(const char *json, const char *needle)
{
    CHECK(strstr(json, needle) != NULL, "JSON lacks: %s", needle);
}

static void test_json(void)
{
    device_record_t r[8];
    size_t n = make_records(r);
    char *out = render(1, r, n);

    CHECK(json_balanced(out), "JSON is not balanced");
    expect_in(out, "\"format\": \"supertooth-devices\"");
    expect_in(out, "\"supertooth_version\": \"v9.9.9\"");
    expect_in(out, "\"exported_at\": \"2025-12-17T14:00:00.000Z\"");
    expect_in(out, "\"device_count\": 6");
    expect_in(out, "\"services\": [\"Heart Rate (0x180D)\", \"Battery (0x180F, v2)\"]");
    expect_in(out, "\"name\": \"=SUM(A1)\""); /* no CSV guard in JSON */
    expect_in(out, "\"rssi_dbm\": -61.5");
    expect_in(out, "\"rssi_dbm\": null");
    expect_in(out, "\"name\": \"a,\\\"b\\\"\\nc\\u0001 \xef\xbf\xbd caf\xc3\xa9\"");
    expect_in(out, "\"packet_types\": [{\"name\": \"DM1\", \"from_central\": 3, "
                   "\"to_central\": 4, \"undirected\": 0}, {\"name\": \"Unidentified\"");
    expect_in(out, "\"afh_channels\": {\"used\": [0, 1], \"unused\": [78]}");
    expect_in(out, "\"phy_packets\": {\"br\": 12, \"edr_2m\": 0, \"edr_3m\": 840");
    expect_in(out, "\"phy_packets\": {\"le_1m\": 0, \"le_2m\": 5");
    expect_in(out, "\"lmp_features\": [{\"page\": 0, \"hex\": \"01 00 00 00 00 00 00 00\", "
                   "\"names\": [");
    expect_in(out, "\"nap_known\": false");
    expect_in(out, "\"crc_init_confirmed\": true");
    expect_in(out, "\"esco_interval_slots\": 12");
    CHECK(strstr(out, "lmp_features_p0") == NULL, "CSV-only column in JSON");

    /* Empty export is still a valid document. */
    char *empty = render(1, NULL, 0u);
    CHECK(json_balanced(empty), "empty JSON is not balanced");
    expect_in(empty, "\"devices\": []");
    free(empty);
    free(out);
}

static void test_files(void)
{
    device_record_t r[8];
    size_t n = make_records(r);
    char path[512], tmp[540], err[256];
    const char *dir = getenv("TMPDIR");
    snprintf(path, sizeof(path), "%s/test_device_export_%d.json",
             dir && dir[0] ? dir : "/tmp", (int)getpid());
    snprintf(tmp, sizeof(tmp), "%s.tmp", path);

    CHECK(device_export_format_for_path(path) == DEVICE_EXPORT_JSON, "json by extension");
    CHECK(device_export_format_for_path("/x/DEVICES.JSON") == DEVICE_EXPORT_JSON,
          "json extension is case-insensitive");
    CHECK(device_export_format_for_path("/x/devices.csv") == DEVICE_EXPORT_CSV, "csv");
    CHECK(device_export_format_for_path("/x/devices") == DEVICE_EXPORT_CSV, "default csv");

    int rc = device_export_to_path(path, DEVICE_EXPORT_JSON, r, n, "v1", err, sizeof(err));
    CHECK(rc == 0, "export failed: %s", err);
    struct stat st;
    CHECK(stat(path, &st) == 0 && st.st_size > 0, "export file missing");
    CHECK(stat(tmp, &st) != 0, "temporary file left behind");
    unlink(path);

    rc = device_export_to_path("/nonexistent-dir-xyz/devices.csv", DEVICE_EXPORT_CSV, r,
                               n, NULL, err, sizeof(err));
    CHECK(rc != 0 && err[0], "missing directory not reported");
    rc = device_export_to_path("", DEVICE_EXPORT_CSV, r, n, NULL, err, sizeof(err));
    CHECK(rc != 0, "empty path accepted");
}

/* Display order: protocol, each piconet contiguous (connection, Central,
 * LT_ADDR n) ordered by LAP, then type and identifier. */
static void test_sort(void)
{
    device_record_t r[7];
    memset(r, 0, sizeof(r));
    uint64_t pa = 10u, pb = 20u;
    /* Piconet B (LAP 000001) members and connection, shuffled. */
    r[0] = base(ENTITY_BREDR_DEVICE, 21u, "BR/EDR");
    r[0].group_id = pb; r[0].lt_slot = 1;
    snprintf(r[0].addr, sizeof(r[0].addr), "0x5A000001");
    r[1] = base(ENTITY_BREDR_CONNECTION, pb, "BR/EDR");
    r[1].group_id = pb;
    snprintf(r[1].addr, sizeof(r[1].addr), "0x??000001");
    r[2] = base(ENTITY_BREDR_DEVICE, 22u, "BR/EDR");
    r[2].group_id = pb; r[2].lt_slot = DEVICE_RECORD_LT_CENTRAL;
    snprintf(r[2].addr, sizeof(r[2].addr), "0x5A000001");
    /* Piconet A (LAP 000009): only a connection. */
    r[3] = base(ENTITY_BREDR_CONNECTION, pa, "BR/EDR");
    r[3].group_id = pa;
    snprintf(r[3].addr, sizeof(r[3].addr), "0x11000009");
    /* LE rows sort after BR/EDR by protocol, then type. */
    r[4] = base(ENTITY_BLE_DEVICE, 30u, "LE");
    snprintf(r[4].type, sizeof(r[4].type), "PUBLIC");
    r[5] = base(ENTITY_BLE_CONNECTION, 31u, "LE");
    snprintf(r[5].type, sizeof(r[5].type), "CONN");
    /* A discoverable BR/EDR device sorts after every piconet. */
    r[6] = base(ENTITY_BREDR_DISCOVERED, 40u, "BR/EDR");
    snprintf(r[6].type, sizeof(r[6].type), "DISCOVERABLE");

    device_records_sort(r, 7u);
    const uint64_t want[7] = {pb, 22u, 21u, pa, 40u, 31u, 30u};
    for (size_t i = 0; i < 7u; i++)
        CHECK(r[i].id == want[i], "position %zu: id %llu, want %llu", i,
              (unsigned long long)r[i].id, (unsigned long long)want[i]);
}

static char *render_txt(device_export_format_t fmt, const device_record_t *r, size_t n)
{
    char *buf = NULL;
    size_t len = 0u;
    FILE *f = open_memstream(&buf, &len);
    CHECK(device_export_txt(f, r, n, fmt) == 0, "txt writer %d failed", (int)fmt);
    fclose(f);
    return buf;
}

static void expect_txt(device_export_format_t fmt, const device_record_t *r, size_t n,
                       const char *want)
{
    char *got = render_txt(fmt, r, n);
    CHECK(got && strcmp(got, want) == 0, "txt %d:\n--- got\n%s--- want\n%s", (int)fmt,
          got ? got : "(null)", want);
    free(got);
}

/* One value per line, unique, in list order; BD_ADDRs per known LAP+UAP
 * with the NAP from whichever row of that piconet knows it, else 00:00. */
static void test_txt(void)
{
    device_record_t r[32];
    size_t n = make_records(r);
    snprintf(r[2].identifier, sizeof(r[2].identifier), "0x5A123456");
    snprintf(r[3].identifier, sizeof(r[3].identifier), "Central");
    snprintf(r[4].identifier, sizeof(r[4].identifier), "LT_ADDR 2");
    snprintf(r[5].identifier, sizeof(r[5].identifier), "0x8E89BED6");

    /* Piconet whose NAP is known on its Central only. */
    uint64_t pic2 = ((uint64_t)DEVICE_RECORD_NS_BREDR << 32) | 20u;
    r[n] = base(ENTITY_BREDR_CONNECTION, pic2, "BR/EDR");
    r[n].group_id = pic2;
    r[n].has_lap = true;
    r[n].lap = 0xDCB71Fu;
    r[n].uap = 0xF8u;
    r[n].uap_valid = true;
    snprintf(r[n].identifier, sizeof(r[n].identifier), "0xF8DCB71F");
    n++;
    r[n] = base(ENTITY_BREDR_DEVICE, ((uint64_t)DEVICE_RECORD_NS_BREDR << 32) | 21u, "BR/EDR");
    r[n].group_id = pic2;
    r[n].lt_slot = DEVICE_RECORD_LT_CENTRAL;
    r[n].has_lap = true;
    r[n].lap = 0xDCB71Fu;
    r[n].uap = 0xF8u;
    r[n].uap_valid = true;
    r[n].nap = 0x0452u;
    r[n].nap_known = true;
    snprintf(r[n].identifier, sizeof(r[n].identifier), "Bose QC");
    n++;
    /* Piconet with no UAP yet: a LAP, but no BD_ADDR. */
    r[n] = base(ENTITY_BREDR_CONNECTION, ((uint64_t)DEVICE_RECORD_NS_BREDR << 32) | 30u, "BR/EDR");
    r[n].has_lap = true;
    r[n].lap = 0x00ABCDu;
    snprintf(r[n].identifier, sizeof(r[n].identifier), "0x??00ABCD");
    n++;
    /* GIAC inquiry traffic: not a device. */
    r[n] = base(ENTITY_BREDR_CONNECTION, ((uint64_t)DEVICE_RECORD_NS_BREDR << 32) | 31u, "BR/EDR");
    r[n].has_lap = true;
    r[n].lap = 0x9E8B33u;
    r[n].inquiry = true;
    snprintf(r[n].identifier, sizeof(r[n].identifier), "0x009E8B33");
    n++;
    /* Discovered by inquiry: full address. */
    r[n] = base(ENTITY_BREDR_DISCOVERED, ((uint64_t)DEVICE_RECORD_NS_BREDR << 32) | 32u, "BR/EDR");
    r[n].has_lap = true;
    r[n].lap = 0x445566u;
    r[n].uap = 0x33u;
    r[n].uap_valid = true;
    r[n].nap = 0x1122u;
    r[n].nap_known = true;
    snprintf(r[n].identifier, sizeof(r[n].identifier), "Speaker");
    n++;
    /* The same advertiser address twice (e.g. two subtypes). */
    r[n] = base(ENTITY_BLE_DEVICE, ((uint64_t)DEVICE_RECORD_NS_LE << 32) | 40u, "LE");
    snprintf(r[n].addr, sizeof(r[n].addr), "AA:BB:CC:DD:EE:01");
    snprintf(r[n].identifier, sizeof(r[n].identifier), "=SUM(A1)");
    n++;

    expect_txt(DEVICE_EXPORT_TXT_IDENTIFIER, r, n,
               "=SUM(A1)\n0x5A123456\n0x8E89BED6\n0xF8DCB71F\n0x??00ABCD\nSpeaker\n");
    expect_txt(DEVICE_EXPORT_TXT_BDADDR, r, n,
               "00:00:5A:12:34:56\n04:52:F8:DC:B7:1F\n11:22:33:44:55:66\n");
    expect_txt(DEVICE_EXPORT_TXT_LAP, r, n,
               "12:34:56\nDC:B7:1F\n00:AB:CD\n44:55:66\n");
    expect_txt(DEVICE_EXPORT_TXT_ADVA, r, n,
               "AA:BB:CC:DD:EE:01\nAA:BB:CC:DD:EE:02\n");

    /* Empty list: empty file. */
    expect_txt(DEVICE_EXPORT_TXT_LAP, r, 0u, "");
    /* CSV / JSON are not TXT lists. */
    FILE *f = fopen("/dev/null", "w");
    CHECK(device_export_txt(f, r, n, DEVICE_EXPORT_CSV) == -1, "csv accepted as txt");
    fclose(f);
}

int main(void)
{
    test_txt();
    test_csv();
    test_json();
    test_files();
    test_sort();
    return test_finish("test_device_export");
}
