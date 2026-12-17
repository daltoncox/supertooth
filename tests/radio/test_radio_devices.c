/**
 * @file test_radio_devices.c
 * @brief Device listing (radio_list_devices) and enumeration
 *        (radio_enumerate_devices) contracts.
 *
 * Runs without any guarantee that radio hardware is present:
 *  - For every compiled-in device type, radio_list_devices() reports
 *    RADIO_SUCCESS (possibly with zero devices), every identifier is a
 *    non-NULL string, and a bogus id is never considered present. Types
 *    compiled out (ENABLE_HACKRF / ENABLE_BLADERF) fail cleanly.
 *  - radio_enumerate_devices() always succeeds, every entry carries a
 *    known live type with a non-empty id, entries are sorted by "type:id",
 *    and repeated enumeration is stable.
 *  - Both free functions null the pointer and tolerate double-free.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "radio_common.h"
#include "test_assert.h"

/* ---- radio_list_devices -------------------------------------------- */

static void check_compiled_in_type(radio_device_type_t type)
{
    char **identifiers = NULL;
    size_t count = 0u;

    /* Invalid argument handling: NULL out pointers. */
    TEST_ASSERT(radio_list_devices(type, NULL, &count) != RADIO_SUCCESS);
    TEST_ASSERT(radio_list_devices(type, &identifiers, NULL) != RADIO_SUCCESS);

    int result = radio_list_devices(type, &identifiers, &count);
    TEST_ASSERT(result == RADIO_SUCCESS);

    if (result == RADIO_SUCCESS)
    {
        for (size_t i = 0u; i < count; i++)
        {
            TEST_ASSERT(identifiers[i] != NULL);
            if (identifiers[i])
                TEST_ASSERT(identifiers[i][strlen(identifiers[i])] == '\0');
        }

        radio_free_device_list(&identifiers, count);
        TEST_ASSERT(identifiers == NULL);
    }

    /* Double-free safety: freeing an already-freed list must be a no-op. */
    radio_free_device_list(&identifiers, count);

    /* radio_device_exists(): a bogus id must never be considered present,
     * regardless of whether real hardware is connected. */
    TEST_ASSERT(radio_device_exists(type,
                                    "this_id_does_not_exist") ==
                RADIO_DEVICE_NOT_FOUND);

    printf("radio_list_devices: type %d ok (%zu device(s))\n",
           (int)type, count);
}

static void test_list_devices(void)
{
    for (int t = 0; t < (int)RADIO_DEVICE_TYPE_COUNT; t++)
    {
        radio_device_type_t type = (radio_device_type_t)t;
        const char *name = radio_device_type_name(type);

        if (type == RADIO_DEVICE_FILE)
        {
            /* File replay is not enumerable hardware: empty success. */
            char **ids = NULL;
            size_t n = 0u;
            TEST_ASSERT(name != NULL);
            TEST_ASSERT(radio_list_devices(type, &ids, &n) == RADIO_SUCCESS);
            TEST_ASSERT(n == 0u);
            radio_free_device_list(&ids, n);
            continue;
        }

        if (name == NULL)
        {
            /* Backend compiled out: enumeration and existence checks
             * must fail cleanly (never RADIO_SUCCESS / present). */
            char **ids = NULL;
            size_t n = 0u;
            TEST_ASSERT(radio_list_devices(type, &ids, &n) != RADIO_SUCCESS);
            TEST_ASSERT(radio_device_exists(type, "anything") !=
                        RADIO_SUCCESS);
            TEST_ASSERT(radio_device_exists(type, "anything") !=
                        RADIO_DEVICE_NOT_FOUND);
            continue;
        }

        check_compiled_in_type(type);
    }
}

/* ---- radio_enumerate_devices --------------------------------------- */

static void entry_key(const radio_device_entry_t *entry, char *buf, size_t len)
{
    const char *name = radio_device_type_name(entry->type);
    snprintf(buf, len, "%s:%s", name ? name : "", entry->id ? entry->id : "");
}

static void test_enumerate_devices(void)
{
    radio_device_entry_t *entries = NULL;
    size_t count = 0u;

    /* Invalid argument handling: NULL out pointers. */
    TEST_ASSERT(radio_enumerate_devices(NULL, &count) != RADIO_SUCCESS);
    TEST_ASSERT(radio_enumerate_devices(&entries, NULL) != RADIO_SUCCESS);

    TEST_ASSERT(radio_enumerate_devices(&entries, &count) == RADIO_SUCCESS);

    for (size_t i = 0u; i < count; i++)
    {
        TEST_ASSERT(radio_device_type_is_live(entries[i].type));
        TEST_ASSERT(radio_device_type_name(entries[i].type) != NULL);
        TEST_ASSERT(entries[i].id != NULL);
        if (entries[i].id)
            TEST_ASSERT(entries[i].id[0] != '\0');
    }

    /* Sorted by "type:id", except that BirriaSDR dongles (the host's own
     * Wi-Fi card until taken over) come last so they are never the default:
     * every adjacent pair must be ordered. */
    for (size_t i = 1u; i < count; i++)
    {
        char prev[512], cur[512];
        int rp = entries[i - 1u].type == RADIO_DEVICE_BIRRIA;
        int rc = entries[i].type == RADIO_DEVICE_BIRRIA;
        entry_key(&entries[i - 1u], prev, sizeof(prev));
        entry_key(&entries[i], cur, sizeof(cur));
        TEST_ASSERT(rp < rc || (rp == rc && strcmp(prev, cur) <= 0));
    }

    /* Repeated enumeration must agree (stable order). */
    {
        radio_device_entry_t *again = NULL;
        size_t again_count = 0u;
        TEST_ASSERT(radio_enumerate_devices(&again, &again_count) == RADIO_SUCCESS);
        TEST_ASSERT(again_count == count);
        for (size_t i = 0u; i < count && i < again_count; i++)
        {
            char first[512], second[512];
            TEST_ASSERT(again[i].type == entries[i].type);
            entry_key(&entries[i], first, sizeof(first));
            entry_key(&again[i], second, sizeof(second));
            TEST_ASSERT(strcmp(first, second) == 0);
        }
        radio_free_device_entries(&again, again_count);
        TEST_ASSERT(again == NULL);
    }

    radio_free_device_entries(&entries, count);
    TEST_ASSERT(entries == NULL);

    /* Double-free safety: freeing an already-freed list must be a no-op. */
    radio_free_device_entries(&entries, count);
    printf("radio_enumerate_devices: %zu device(s)\n", count);
}

int main(void)
{
    test_list_devices();
    test_enumerate_devices();
    return test_finish("test_radio_devices");
}
