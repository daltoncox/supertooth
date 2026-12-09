/**
 * @file test_packet_rate.c
 * @brief packet_rate_t: last-completed-second counting, gaps, late packets.
 */
#include "packet_rate.h"
#include "test_assert.h"

int main(void)
{
    packet_rate_t r = {0};
    TEST_ASSERT(packet_rate_get(&r, 0u) == 0u);

    /* 3 packets in second 10, 2 in second 11. */
    for (int i = 0; i < 3; i++)
        packet_rate_add(&r, 10u);
    TEST_ASSERT(packet_rate_get(&r, 10u) == 0u); /* second 9 was empty */
    TEST_ASSERT(packet_rate_get(&r, 11u) == 3u); /* second 10 complete */
    packet_rate_add(&r, 11u);
    packet_rate_add(&r, 11u);
    TEST_ASSERT(packet_rate_get(&r, 11u) == 3u);
    TEST_ASSERT(packet_rate_get(&r, 12u) == 2u);
    TEST_ASSERT(packet_rate_get(&r, 13u) == 0u); /* went quiet */

    /* A late packet stamped in the previous second still counts there. */
    packet_rate_add(&r, 10u);
    TEST_ASSERT(packet_rate_get(&r, 11u) == 4u);
    /* Anything older is ignored. */
    packet_rate_add(&r, 5u);
    TEST_ASSERT(packet_rate_get(&r, 11u) == 4u && packet_rate_get(&r, 12u) == 2u);

    /* A gap of more than a second clears the previous bucket. */
    packet_rate_add(&r, 20u);
    TEST_ASSERT(packet_rate_get(&r, 20u) == 0u);
    TEST_ASSERT(packet_rate_get(&r, 21u) == 1u);

    return test_finish("test_packet_rate");
}
