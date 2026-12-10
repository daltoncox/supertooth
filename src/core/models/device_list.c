/**
 * @file models/device_list.c
 * @brief See device_list.h.
 */
#include "device_list.h"

#include <stdio.h>

bool device_list_is_piconet_connection(const device_list_node_t *n)
{
    return n->kind == ENTITY_BREDR_CONNECTION && !n->inquiry;
}

bool device_list_is_piconet_member(const device_list_node_t *n)
{
    return n->kind == ENTITY_BREDR_DEVICE && n->group_id != 0u &&
           n->lt_slot >= 0;
}

int device_list_tree_rank(const device_list_node_t *n)
{
    if (device_list_is_piconet_connection(n))
        return 0;
    if (n->lt_slot == DEVICE_LIST_LT_CENTRAL)
        return 1;
    return 2;
}

void device_list_assign_tree_flags(device_list_node_t *const *rows, size_t n)
{
    for (size_t i = 0u; i < n; i++)
    {
        rows[i]->is_last_child = false;
        rows[i]->has_children = false;
    }
    for (size_t i = 0u; i < n; i++)
    {
        if (!device_list_is_piconet_member(rows[i]))
            continue;
        bool last = true;
        for (size_t j = i + 1u; j < n && last; j++)
            if (device_list_is_piconet_member(rows[j]) &&
                rows[j]->group_id == rows[i]->group_id)
                last = false;
        rows[i]->is_last_child = last;
    }
    /* Members whose connection row hasn't been polled yet still group (by
     * group_id) and get ├─/└─ among themselves. */
    for (size_t i = 0u; i < n; i++)
    {
        if (!device_list_is_piconet_connection(rows[i]))
            continue;
        for (size_t j = 0u; j < n; j++)
        {
            if (device_list_is_piconet_member(rows[j]) &&
                (rows[j]->group_id == rows[i]->group_id ||
                 rows[j]->group_id == rows[i]->id))
            {
                rows[i]->has_children = true;
                break;
            }
        }
    }
}

const char *device_list_type_label(const device_list_node_t *n,
                                   const char *addr_type)
{
    switch (n->kind)
    {
    case ENTITY_BLE_CONNECTION:
        return "CONN";
    case ENTITY_BLE_DEVICE:
        return (addr_type && addr_type[0]) ? addr_type : "ADV_ADDR";
    case ENTITY_BREDR_CONNECTION:
        return n->inquiry ? "INQUIRY" : "CONN";
    case ENTITY_BREDR_DEVICE:
        return "LT_ADDR";
    }
    return "--";
}

void device_list_identifier(const device_list_node_t *n, const char *addr,
                            const char *label, const char *name,
                            char *out, size_t cap)
{
    const bool has_addr = addr && addr[0];

    switch (n->kind)
    {
    case ENTITY_BREDR_DEVICE:
        if (device_list_is_piconet_member(n))
        {
            /* A central named by active info collection shows its name. */
            if (name && name[0])
                snprintf(out, cap, "%s%s (%s)", n->is_last_child ? "└─ " : "├─ ",
                         label ? label : "", name);
            else
                snprintf(out, cap, "%s%s", n->is_last_child ? "└─ " : "├─ ",
                         label ? label : "");
            return;
        }
        break;
    case ENTITY_BLE_CONNECTION:
        snprintf(out, cap, "%s", has_addr ? addr : "Connection");
        return;
    case ENTITY_BLE_DEVICE:
        if (name && name[0])
        {
            snprintf(out, cap, "%s", name);
            return;
        }
        snprintf(out, cap, "%s", has_addr ? addr : "Unknown");
        return;
    case ENTITY_BREDR_CONNECTION:
        break;
    }
    snprintf(out, cap, "%s", has_addr ? addr : "");
}
