/**
 * @file models/device_list.h
 * @brief Presentation rules for the device/connection list shared by the
 *        CLI device table and the GUI device model: type and identifier
 *        labels, and the BR/EDR piconet tree (a connection row with its
 *        Central / LT_ADDR member rows rendered beneath it).
 *
 * Callers keep their own row type and hand these functions a
 * device_list_node_t carrying just the fields the rules depend on.
 */
#ifndef DEVICE_LIST_H
#define DEVICE_LIST_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "device_models.h"

#ifdef __cplusplus
extern "C" {
#endif

/** lt_slot of a piconet's Central row (BR/EDR members otherwise carry
 *  LT_ADDR 0..7). */
#define DEVICE_LIST_LT_CENTRAL ((int)BREDR_DEVICE_LT_CENTRAL)

/** lt_slot of rows outside any piconet. */
#define DEVICE_LIST_LT_NONE (-1)

typedef struct
{
    entity_kind_t kind;
    uint64_t id;
    /** BR/EDR piconet linkage: members carry their connection's id, the
     *  connection its own id; 0 for LE rows. */
    uint64_t group_id;
    /** BR/EDR member: LT_ADDR 0..7 or DEVICE_LIST_LT_CENTRAL; otherwise
     *  DEVICE_LIST_LT_NONE. */
    int lt_slot;
    bool inquiry;        /**< BR/EDR connection row for GIAC/LIAC traffic */
    bool esco;           /**< BR/EDR LT_ADDR row carrying eSCO */
    /* Outputs of device_list_assign_tree_flags(). */
    bool is_last_child;  /**< last member of its piconet (└─, not ├─) */
    bool has_children;   /**< connection with member rows beneath it */
} device_list_node_t;

/** BR/EDR connection row that heads a piconet (not inquiry traffic). */
bool device_list_is_piconet_connection(const device_list_node_t *n);

/** BR/EDR member row (Central or LT_ADDR) of a piconet. */
bool device_list_is_piconet_member(const device_list_node_t *n);

/** Order inside a piconet: connection (0), Central (1), LT_ADDR rows (2). */
int device_list_tree_rank(const device_list_node_t *n);

/** Set is_last_child / has_children for @p n rows given in display order
 *  (@p rows[i] point at the callers' nodes). */
void device_list_assign_tree_flags(device_list_node_t *const *rows, size_t n);

/** Type column: CONN, INQUIRY, LT_ADDR (eSCO for an eSCO LT_ADDR), DISCOVERABLE (a BR/EDR device found
 *  by HCI inquiry, in no piconet), or for LE advertisers the address
 *  subtype @p addr_type (ADV_ADDR when unknown). */
const char *device_list_type_label(const device_list_node_t *n,
                                   const char *addr_type);

/**
 * Identifier column: piconet members render as tree children
 * ("├─ Central", "└─ LT_ADDR 1"; @p label is the registry label, replaced by
 * @p name when a member has one: a probed central or a local adapter), BR/EDR
 * connections as their address, LE advertisers and discoverable BR/EDR
 * devices by @p name, falling back to the address. Needs the tree flags assigned first.
 */
void device_list_identifier(const device_list_node_t *n, const char *addr,
                            const char *label, const char *name,
                            char *out, size_t cap);

#ifdef __cplusplus
}
#endif

#endif /* DEVICE_LIST_H */
