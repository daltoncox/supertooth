/* Shared device-list presentation rules (models/device_list.c): type and
 * identifier labels, piconet membership and the ├─/└─ tree flags. */
#include <string.h>

#include "device_list.h"
#include "test_assert.h"

static device_list_node_t node(entity_kind_t kind, uint64_t id,
                               uint64_t group, int lt_slot)
{
    device_list_node_t n;
    memset(&n, 0, sizeof(n));
    n.kind = kind;
    n.id = id;
    n.group_id = group;
    n.lt_slot = lt_slot;
    return n;
}

static void check_label(const char *name, const char *got, const char *want)
{
    CHECK(strcmp(got, want) == 0, "%s: got '%s' want '%s'", name, got, want);
}

static void test_type_labels(void)
{
    device_list_node_t conn = node(ENTITY_BREDR_CONNECTION, 1, 1, DEVICE_LIST_LT_NONE);
    device_list_node_t inq = conn;
    inq.inquiry = true;
    device_list_node_t mem = node(ENTITY_BREDR_DEVICE, 5, 1, 1);
    device_list_node_t adv = node(ENTITY_BLE_DEVICE, 7, 0, DEVICE_LIST_LT_NONE);
    device_list_node_t lec = node(ENTITY_BLE_CONNECTION, 8, 0, DEVICE_LIST_LT_NONE);
    device_list_node_t disc = node(ENTITY_BREDR_DISCOVERED, 9, 0, DEVICE_LIST_LT_NONE);

    check_label("discoverable", device_list_type_label(&disc, NULL), "DISCOVERABLE");
    CHECK_TRUE("discoverable not in a piconet", !device_list_is_piconet_member(&disc) &&
                                                    !device_list_is_piconet_connection(&disc));
    char buf[64];
    device_list_identifier(&disc, "AA:BB:CC:DD:EE:FF", "Discoverable", "Speaker", buf,
                           sizeof(buf));
    check_label("discoverable by name", buf, "Speaker");
    device_list_identifier(&disc, "AA:BB:CC:DD:EE:FF", "Discoverable", "", buf, sizeof(buf));
    check_label("discoverable by address", buf, "AA:BB:CC:DD:EE:FF");

    check_label("bredr conn", device_list_type_label(&conn, NULL), "CONN");
    check_label("inquiry", device_list_type_label(&inq, NULL), "INQUIRY");
    check_label("member", device_list_type_label(&mem, NULL), "LT_ADDR");
    device_list_node_t esco = mem;
    esco.esco = true;
    check_label("esco member", device_list_type_label(&esco, NULL), "eSCO");
    CHECK_TRUE("esco is a member", device_list_is_piconet_member(&esco));
    check_label("le adv subtype", device_list_type_label(&adv, "PUBLIC"), "PUBLIC");
    check_label("le adv unknown", device_list_type_label(&adv, ""), "ADV_ADDR");
    check_label("le conn", device_list_type_label(&lec, "PUBLIC"), "CONN");

    CHECK_TRUE("conn is piconet head", device_list_is_piconet_connection(&conn));
    CHECK_TRUE("inquiry not piconet", !device_list_is_piconet_connection(&inq));
    CHECK_TRUE("member", device_list_is_piconet_member(&mem));
    CHECK_TRUE("le not member", !device_list_is_piconet_member(&adv));
}

static void test_tree(void)
{
    /* Two piconets in display order, then an LE row. */
    device_list_node_t rows[] = {
        node(ENTITY_BREDR_CONNECTION, 10, 10, DEVICE_LIST_LT_NONE),
        node(ENTITY_BREDR_DEVICE, 1, 10, DEVICE_LIST_LT_CENTRAL),
        node(ENTITY_BREDR_DEVICE, 2, 10, 1),
        node(ENTITY_BREDR_CONNECTION, 20, 20, DEVICE_LIST_LT_NONE),
        node(ENTITY_BLE_DEVICE, 3, 0, DEVICE_LIST_LT_NONE),
    };
    const size_t n = sizeof(rows) / sizeof(rows[0]);
    device_list_node_t *ptrs[sizeof(rows) / sizeof(rows[0])];
    for (size_t i = 0; i < n; i++)
        ptrs[i] = &rows[i];
    device_list_assign_tree_flags(ptrs, n);

    CHECK_TRUE("conn with members has children", rows[0].has_children);
    CHECK_TRUE("central not last", !rows[1].is_last_child);
    CHECK_TRUE("lt_addr 1 last", rows[2].is_last_child);
    CHECK_TRUE("empty conn no children", !rows[3].has_children);
    CHECK_TRUE("le untouched", !rows[4].is_last_child && !rows[4].has_children);

    CHECK_U64("rank conn", device_list_tree_rank(&rows[0]), 0);
    CHECK_U64("rank central", device_list_tree_rank(&rows[1]), 1);
    CHECK_U64("rank lt_addr", device_list_tree_rank(&rows[2]), 2);

    char buf[64];
    device_list_identifier(&rows[0], "0x151FC475", "connection", NULL, buf, sizeof(buf));
    check_label("conn identifier", buf, "0x151FC475");
    device_list_identifier(&rows[1], "0x151FC475", "Central", NULL, buf, sizeof(buf));
    check_label("central identifier", buf, "├─ Central");
    device_list_identifier(&rows[1], "0x151FC475", "Central", "Dalton's iPhone", buf,
                           sizeof(buf));
    check_label("named central identifier", buf, "├─ Dalton's iPhone");
    device_list_identifier(&rows[2], "0x151FC475", "LT_ADDR 1", NULL, buf, sizeof(buf));
    check_label("last member identifier", buf, "└─ LT_ADDR 1");
    device_list_identifier(&rows[4], "AA:BB:CC:DD:EE:FF", "Advertiser", "Watch", buf, sizeof(buf));
    check_label("le name", buf, "Watch");
    device_list_identifier(&rows[4], "AA:BB:CC:DD:EE:FF", "Advertiser", "", buf, sizeof(buf));
    check_label("le addr fallback", buf, "AA:BB:CC:DD:EE:FF");
    device_list_identifier(&rows[4], "", "Advertiser", "", buf, sizeof(buf));
    check_label("le unknown", buf, "Unknown");
    device_list_node_t lec = node(ENTITY_BLE_CONNECTION, 8, 0, DEVICE_LIST_LT_NONE);
    device_list_identifier(&lec, "", "connection", NULL, buf, sizeof(buf));
    check_label("le conn fallback", buf, "Connection");

    /* A member whose connection row is missing still groups by group_id. */
    device_list_node_t orphans[] = {
        node(ENTITY_BREDR_DEVICE, 4, 30, DEVICE_LIST_LT_CENTRAL),
        node(ENTITY_BREDR_DEVICE, 5, 30, 2),
    };
    device_list_node_t *op[] = {&orphans[0], &orphans[1]};
    device_list_assign_tree_flags(op, 2);
    CHECK_TRUE("orphan tails", !orphans[0].is_last_child && orphans[1].is_last_child);
}

int main(void)
{
    test_type_labels();
    test_tree();
    return test_finish("test_device_list");
}
