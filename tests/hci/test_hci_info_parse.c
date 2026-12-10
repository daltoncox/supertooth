/* HCI event parsing and remote-info merging (hci_raw.c, hci_info_query.c)
 * on canned event bytes: no adapter needed. */
#include <stdio.h>
#include <string.h>

#include "hci_info_query.h"
#include "hci_raw.h"
#include "test_assert.h"

static int parse(const unsigned char *pkt, size_t len, hci_event_t *ev)
{
    return hci_parse_event(pkt, len, ev);
}

static void test_bdaddr(void)
{
    hci_bdaddr_t a = hci_bdaddr_make(0x1FC475u, 0x15u, 0x0000u);
    const unsigned char wire[6] = {0x75, 0xC4, 0x1F, 0x15, 0x00, 0x00};
    CHECK_TRUE("bdaddr wire order", memcmp(a.b, wire, 6) == 0);
    char s[18];
    hci_bdaddr_format(&a, s, sizeof(s));
    CHECK(strcmp(s, "00:00:15:1F:C4:75") == 0, "format %s", s);

    CHECK_TRUE("parse hci0", hci_parse_dev("hci0") == 0);
    CHECK_TRUE("parse 3", hci_parse_dev("3") == 3);
    CHECK_TRUE("parse hci12", hci_parse_dev("hci12") == 12);
    CHECK_TRUE("reject hci", hci_parse_dev("hci") < 0);
    CHECK_TRUE("reject -1", hci_parse_dev("-1") < 0);
    CHECK_TRUE("reject hci0x", hci_parse_dev("hci0x") < 0);
    CHECK_TRUE("reject NULL", hci_parse_dev(NULL) < 0);
}

static void test_build_command(void)
{
    unsigned char out[16];
    const unsigned char h[2] = {0x0B, 0x00};
    size_t n = hci_build_command(HCI_OP_READ_REMOTE_VERSION, h, 2, out, sizeof(out));
    const unsigned char want[] = {0x01, 0x1D, 0x04, 0x02, 0x0B, 0x00};
    CHECK_TRUE("command bytes", n == sizeof(want) && memcmp(out, want, n) == 0);
    CHECK_TRUE("command too big", hci_build_command(0x0405, h, 2, out, 4) == 0u);
}

static void test_command_events(void)
{
    hci_event_t ev;
    const unsigned char st[] = {0x04, 0x0F, 0x04, 0x00, 0x01, 0x19, 0x04};
    CHECK_TRUE("cmd status parses", parse(st, sizeof(st), &ev) == 0);
    CHECK_TRUE("cmd status fields", ev.code == HCI_EV_CMD_STATUS && ev.status == 0 &&
                                        ev.opcode == HCI_OP_REMOTE_NAME_REQ);

    const unsigned char cc[] = {0x04, 0x0E, 0x0A, 0x01, 0x09, 0x10, 0x00,
                                0xC4, 0xE9, 0xAC, 0xA9, 0x82, 0x4C};
    CHECK_TRUE("cmd complete parses", parse(cc, sizeof(cc), &ev) == 0);
    CHECK_TRUE("cmd complete fields", ev.code == HCI_EV_CMD_COMPLETE &&
                                          ev.opcode == HCI_OP_READ_BD_ADDR &&
                                          ev.status == 0 && ev.ret_len == 7u);

    const unsigned char conn[] = {0x04, 0x03, 0x0B, 0x00, 0x0B, 0x00,
                                  0x75, 0xC4, 0x1F, 0x15, 0x00, 0x00, 0x01, 0x00};
    CHECK_TRUE("conn complete parses", parse(conn, sizeof(conn), &ev) == 0);
    hci_bdaddr_t a = hci_bdaddr_make(0x1FC475u, 0x15u, 0u);
    CHECK_TRUE("conn complete fields", ev.code == HCI_EV_CONN_COMPLETE &&
                                           ev.handle == 0x000B && ev.link_type == 1 &&
                                           memcmp(ev.bdaddr.b, a.b, 6) == 0);

    /* Malformed input. */
    CHECK_TRUE("not an event", parse(cc + 1, sizeof(cc) - 1, &ev) != 0);
    CHECK_TRUE("truncated body", parse(conn, sizeof(conn) - 3, &ev) != 0);
    const unsigned char short_st[] = {0x04, 0x0F, 0x02, 0x00, 0x01};
    CHECK_TRUE("short cmd status", parse(short_st, sizeof(short_st), &ev) != 0);
    CHECK_TRUE("too short", parse(cc, 2, &ev) != 0);
}

static void test_info_merge(void)
{
    hci_remote_info_t info;
    memset(&info, 0, sizeof(info));
    hci_event_t ev;
    CHECK_TRUE("nothing done", hci_info_missing(&info) == HCI_INFO_ALL);

    /* Remote name: 248-byte NUL-padded field. */
    unsigned char name[3 + 255];
    memset(name, 0, sizeof(name));
    name[0] = 0x04; name[1] = HCI_EV_REMOTE_NAME; name[2] = 255;
    const char *phone = "Dalton\xE2\x80\x99s iPhone 14";
    memcpy(name + 3 + 7, phone, strlen(phone));
    CHECK_TRUE("name parses", parse(name, sizeof(name), &ev) == 0);
    CHECK_TRUE("name step", hci_info_apply_event(&info, &ev) == HCI_INFO_NAME);
    CHECK(strcmp(info.name, phone) == 0, "name '%s'", info.name);

    /* A failed version read changes nothing. */
    const unsigned char ver_fail[] = {0x04, 0x0C, 0x08, 0x22, 0x0B, 0x00, 0, 0, 0, 0, 0};
    CHECK_TRUE("failed version parses", parse(ver_fail, sizeof(ver_fail), &ev) == 0);
    CHECK_TRUE("failed version ignored", hci_info_apply_event(&info, &ev) == 0u &&
                                             !(info.done & HCI_INFO_VERSION));

    const unsigned char ver[] = {0x04, 0x0C, 0x08, 0x00, 0x0B, 0x00,
                                 0x0C, 0x0F, 0x00, 0x83, 0x02};
    CHECK_TRUE("version parses", parse(ver, sizeof(ver), &ev) == 0);
    CHECK_TRUE("version step", hci_info_apply_event(&info, &ev) == HCI_INFO_VERSION);
    CHECK_TRUE("version fields", info.lmp_version == 0x0C && info.manufacturer == 15u &&
                                     info.lmp_subversion == 0x283u);

    /* Page 0 with the extended-features bit: pages 1..2 still missing. */
    const unsigned char feat[] = {0x04, 0x0B, 0x0B, 0x00, 0x0B, 0x00,
                                  0xbf, 0xfe, 0xcf, 0xfe, 0xdb, 0xff, 0x7b, 0x87};
    CHECK_TRUE("features parse", parse(feat, sizeof(feat), &ev) == 0);
    CHECK_TRUE("features step", hci_info_apply_event(&info, &ev) == HCI_INFO_FEATURES);
    CHECK_TRUE("ext pages missing", hci_info_missing(&info) == HCI_INFO_EXT_FEATURES);

    const unsigned char ext1[] = {0x04, 0x23, 0x0D, 0x00, 0x0B, 0x00, 0x01, 0x02,
                                  0x0f, 0, 0, 0, 0, 0, 0, 0};
    CHECK_TRUE("ext 1 parses", parse(ext1, sizeof(ext1), &ev) == 0);
    CHECK_TRUE("ext 1 not final", hci_info_apply_event(&info, &ev) == 0u &&
                                      hci_info_missing(&info) == HCI_INFO_EXT_FEATURES);
    const unsigned char ext2[] = {0x04, 0x23, 0x0D, 0x00, 0x0B, 0x00, 0x02, 0x02,
                                  0x7f, 0x0f, 0, 0, 0, 0, 0, 0};
    CHECK_TRUE("ext 2 parses", parse(ext2, sizeof(ext2), &ev) == 0);
    CHECK_TRUE("ext 2 final", hci_info_apply_event(&info, &ev) == HCI_INFO_EXT_FEATURES);
    CHECK_TRUE("complete", hci_info_missing(&info) == 0u);
    CHECK_TRUE("pages", info.pages_valid == 0x7u && info.max_page == 2u &&
                            info.features[1][0] == 0x0f && info.features[2][1] == 0x0f);

    /* No extended-features bit: page 0 alone completes the feature steps. */
    hci_remote_info_t plain;
    memset(&plain, 0, sizeof(plain));
    unsigned char feat_plain[sizeof(feat)];
    memcpy(feat_plain, feat, sizeof(feat));
    feat_plain[sizeof(feat) - 1] = 0x07;
    parse(feat_plain, sizeof(feat_plain), &ev);
    hci_info_apply_event(&plain, &ev);
    CHECK_TRUE("no ext pages needed",
               (hci_info_missing(&plain) & (HCI_INFO_FEATURES | HCI_INFO_EXT_FEATURES)) == 0u);
}

static void test_role_change(void)
{
    /* Role Change: status 0, bdaddr 75:C4:1F:15:00:00 (LSB first), role 1. */
    const unsigned char ok[] = {0x04, 0x12, 0x08, 0x00, 0x75, 0xC4, 0x1F, 0x15,
                                0x00, 0x00, 0x01};
    hci_event_t ev;
    TEST_ASSERT(parse(ok, sizeof(ok), &ev) == 0);
    CHECK_TRUE("role change fields", ev.code == HCI_EV_ROLE_CHANGE && ev.status == 0u &&
                                         ev.bdaddr.b[0] == 0x75 && ev.bdaddr.b[3] == 0x15 &&
                                         ev.role == HCI_ROLE_PERIPHERAL);
    const unsigned char refused[] = {0x04, 0x12, 0x08, 0x21, 0x75, 0xC4, 0x1F, 0x15,
                                     0x00, 0x00, 0x00};
    TEST_ASSERT(parse(refused, sizeof(refused), &ev) == 0);
    CHECK_TRUE("role change refused", ev.status == 0x21u && ev.role == HCI_ROLE_CENTRAL);
    const unsigned char shortev[] = {0x04, 0x12, 0x07, 0x00, 0x75, 0xC4, 0x1F, 0x15,
                                     0x00, 0x00};
    CHECK_TRUE("short role change rejected", parse(shortev, sizeof(shortev), &ev) != 0);
}

static void test_full_addr(void)
{
    hci_bdaddr_t paged = hci_bdaddr_make(0x1FC475u, 0x15u, 0u);
    hci_remote_info_t info;
    memset(&info, 0, sizeof(info));
    hci_event_t ev;
    memset(&ev, 0, sizeof(ev));
    ev.bdaddr = paged; /* the usual: the controller echoes what we paged */
    CHECK_TRUE("echo is not a full address", !hci_info_note_addr(&info, &paged, &ev));
    ev.bdaddr = hci_bdaddr_make(0x1FC475u, 0x47u, 0x8C85u);
    CHECK_TRUE("other UAP ignored", !hci_info_note_addr(&info, &paged, &ev));
    ev.bdaddr = hci_bdaddr_make(0x1FC475u, 0x15u, 0x8C85u);
    ev.status = 0x04u;
    CHECK_TRUE("failed event ignored", !hci_info_note_addr(&info, &paged, &ev));
    ev.status = 0u;
    CHECK_TRUE("full address taken", hci_info_note_addr(&info, &paged, &ev) &&
                                         info.full_addr.b[5] == 0x8C &&
                                         info.full_addr.b[4] == 0x85);
}

/* Only objects a raw Create Connection leaked qualify for cleanup: never a
 * real link (handle <= 0x0EFF) or a kernel-initiated pending connect. */
static void test_leftover_rule(void)
{
    hci_conn_entry_t c = {.handle = 0x0F08u, .state = 2u, .out = 1u};
    CHECK_TRUE("raw leftover", hci_conn_is_leftover(&c));
    c.handle = 0x0002u;
    CHECK_TRUE("real link kept", !hci_conn_is_leftover(&c));
    c.handle = 0x0F08u;
    c.state = 5u; /* BT_CONNECT: the kernel's own pending connect */
    CHECK_TRUE("kernel pending connect kept", !hci_conn_is_leftover(&c));
    c.state = 1u; /* BT_CONNECTED */
    CHECK_TRUE("connected kept", !hci_conn_is_leftover(&c));
    c.state = 2u;
    c.out = 0u;
    CHECK_TRUE("incoming kept", !hci_conn_is_leftover(&c));
    CHECK_TRUE("NULL", !hci_conn_is_leftover(NULL));
}

int main(void)
{
    test_role_change();
    test_full_addr();
    test_leftover_rule();
    test_bdaddr();
    test_build_command();
    test_command_events();
    test_info_merge();
    return test_finish("test_hci_info_parse");
}
