/* HCI inquiry result parsing (hci_inquiry.c): standard, with-RSSI (14- and
 * 15-byte layouts) and extended results, EIR names (complete beats short),
 * Tx power, and malformed / truncated events. No adapter needed. */
#include <string.h>

#include "hci_inquiry.h"
#include "test_assert.h"

static void put_addr(uint8_t *p, uint32_t lap, uint8_t uap, uint16_t nap)
{
    hci_bdaddr_t a = hci_bdaddr_make(lap, uap, nap);
    memcpy(p, a.b, 6);
}

static void test_standard(void)
{
    /* Two results, 14 bytes each (kernel's interleaved layout). */
    uint8_t ev[1 + 2 * 14];
    memset(ev, 0, sizeof(ev));
    ev[0] = 2;
    for (int i = 0; i < 2; i++)
    {
        uint8_t *q = ev + 1 + i * 14;
        put_addr(q, 0x123456u + (uint32_t)i, 0xAB, 0xC0DE);
        q[6] = 1;                         /* page scan repetition mode */
        q[9] = 0x0C; q[10] = 0x02; q[11] = 0x5A; /* CoD 0x5A020C (phone) */
        q[12] = 0x34; q[13] = 0x92;       /* clock offset, bit 15 = valid */
    }
    hci_inquiry_result_t r[4];
    size_t n = hci_inquiry_parse(HCI_EV_INQUIRY_RESULT, ev, sizeof(ev), r, 4);
    CHECK_U64("standard count", n, 2u);
    CHECK_TRUE("standard addr", r[1].bdaddr.b[0] == 0x57 && r[1].bdaddr.b[3] == 0xAB &&
                                    r[1].bdaddr.b[5] == 0xC0);
    CHECK_U64("standard cod", r[0].cod, 0x5A020Cu);
    CHECK_U64("standard clock offset", r[0].clock_offset, 0x1234u);
    CHECK_TRUE("standard no rssi", !r[0].rssi_valid && !r[0].name_valid);
    CHECK_U64("max respected",
              hci_inquiry_parse(HCI_EV_INQUIRY_RESULT, ev, sizeof(ev), r, 1), 1u);
    CHECK_U64("truncated rejected",
              hci_inquiry_parse(HCI_EV_INQUIRY_RESULT, ev, sizeof(ev) - 1u, r, 4), 0u);
}

static void test_rssi(void)
{
    uint8_t ev[1 + 14];
    memset(ev, 0, sizeof(ev));
    ev[0] = 1;
    uint8_t *q = ev + 1;
    put_addr(q, 0x9E1234u, 0x11, 0x0001);
    q[8] = 0x04; q[9] = 0x04; q[10] = 0x24; /* CoD 0x240404 (headset) */
    q[11] = 0x10; q[12] = 0x00;
    q[13] = (uint8_t)(int8_t)-61;
    hci_inquiry_result_t r;
    CHECK_U64("rssi count", hci_inquiry_parse(HCI_EV_INQUIRY_RESULT_RSSI, ev,
                                              sizeof(ev), &r, 1), 1u);
    CHECK_TRUE("rssi value", r.rssi_valid && r.rssi == -61);
    CHECK_U64("rssi cod", r.cod, 0x240404u);

    /* 15-byte variant with the obsolete scan-mode byte. */
    uint8_t ev15[1 + 15];
    memset(ev15, 0, sizeof(ev15));
    ev15[0] = 1;
    q = ev15 + 1;
    put_addr(q, 0x9E1234u, 0x11, 0x0001);
    q[9] = 0x04; q[10] = 0x04; q[11] = 0x24;
    q[14] = (uint8_t)(int8_t)-45;
    CHECK_U64("rssi15 count", hci_inquiry_parse(HCI_EV_INQUIRY_RESULT_RSSI, ev15,
                                                sizeof(ev15), &r, 1), 1u);
    CHECK_TRUE("rssi15 fields", r.rssi == -45 && r.cod == 0x240404u);
}

static size_t eir_put(uint8_t *p, uint8_t type, const void *data, size_t len)
{
    p[0] = (uint8_t)(len + 1u);
    p[1] = type;
    memcpy(p + 2, data, len);
    return len + 2u;
}

static void test_extended(void)
{
    uint8_t ev[1 + 14 + 240];
    memset(ev, 0, sizeof(ev));
    ev[0] = 1;
    uint8_t *q = ev + 1;
    put_addr(q, 0x0A0B0Cu, 0x5E, 0xF00D);
    q[8] = 0x0C; q[9] = 0x02; q[10] = 0x5A;
    q[13] = (uint8_t)(int8_t)-70;
    uint8_t *eir = q + 14;
    size_t o = 0;
    o += eir_put(eir + o, HCI_EIR_NAME_SHORT, "Pix", 3);
    int8_t tx = 4;
    o += eir_put(eir + o, HCI_EIR_TX_POWER, &tx, 1);
    o += eir_put(eir + o, HCI_EIR_NAME_COMPLETE, "Pixel 9", 7);
    o += eir_put(eir + o, HCI_EIR_NAME_SHORT, "Px", 2); /* ignored: complete wins */

    hci_inquiry_result_t r;
    CHECK_U64("ext count", hci_inquiry_parse(HCI_EV_EXT_INQUIRY_RESULT, ev,
                                             sizeof(ev), &r, 1), 1u);
    CHECK_TRUE("ext name complete", r.name_valid && r.name_complete &&
                                        strcmp(r.name, "Pixel 9") == 0);
    CHECK_TRUE("ext tx power", r.tx_power_valid && r.tx_power == 4);
    CHECK_TRUE("ext rssi/cod", r.rssi == -70 && r.cod == 0x5A020Cu);
    CHECK_TRUE("ext addr nap", r.bdaddr.b[4] == 0x0D && r.bdaddr.b[5] == 0xF0);

    /* Only a short name. */
    memset(eir, 0, 240);
    eir_put(eir, HCI_EIR_NAME_SHORT, "Buds", 4);
    hci_inquiry_parse(HCI_EV_EXT_INQUIRY_RESULT, ev, sizeof(ev), &r, 1);
    CHECK_TRUE("ext short name", r.name_valid && !r.name_complete &&
                                     strcmp(r.name, "Buds") == 0);

    /* A structure running past the end is ignored; nothing before it lost. */
    memset(eir, 0, 240);
    o = eir_put(eir, HCI_EIR_TX_POWER, &tx, 1);
    eir[o] = 0xF0; /* length beyond the buffer */
    eir[o + 1] = HCI_EIR_NAME_COMPLETE;
    hci_inquiry_parse(HCI_EV_EXT_INQUIRY_RESULT, ev, sizeof(ev), &r, 1);
    CHECK_TRUE("truncated eir", !r.name_valid && r.tx_power_valid);

    /* No EIR at all. */
    memset(eir, 0, 240);
    hci_inquiry_parse(HCI_EV_EXT_INQUIRY_RESULT, ev, sizeof(ev), &r, 1);
    CHECK_TRUE("empty eir", !r.name_valid && !r.tx_power_valid);
}

static void test_other_events(void)
{
    uint8_t ev[16] = {1};
    hci_inquiry_result_t r;
    CHECK_U64("other code", hci_inquiry_parse(HCI_EV_REMOTE_NAME, ev, sizeof(ev), &r, 1), 0u);
    ev[0] = 0;
    CHECK_U64("zero results", hci_inquiry_parse(HCI_EV_INQUIRY_RESULT, ev, sizeof(ev), &r, 1), 0u);
    CHECK_U64("empty", hci_inquiry_parse(HCI_EV_INQUIRY_RESULT, ev, 0, &r, 1), 0u);

    /* Inquiry Complete goes through the generic parser with its status. */
    uint8_t pkt[] = {0x04, HCI_EV_INQUIRY_COMPLETE, 1, 0x0C};
    hci_event_t e;
    TEST_ASSERT(hci_parse_event(pkt, sizeof(pkt), &e) == 0);
    CHECK_TRUE("complete status", e.code == HCI_EV_INQUIRY_COMPLETE && e.status == 0x0C &&
                                      e.params_len == 1u && e.params[0] == 0x0C);
}

int main(void)
{
    test_standard();
    test_rssi();
    test_extended();
    test_other_events();
    return test_finish("test_hci_inquiry_parse");
}
