/**
 * @file bredr_bitstream_decoder.c
 * @brief BR/EDR PHY-layer bitstream processor (see bredr_bitstream_decoder.h).
 */

#include "bredr_bitstream_decoder.h"

#include <string.h>

#include "bredr_codec.h"
#include "bt_bits.h"

/* Bits 57-63 of every valid sync word carry one of two complementary barker
 * patterns. Windows within BARKER_MAX_ERRORS of either pass the pre-filter. */
#define BARKER_A 0x27u /* 0b0100111 */
#define BARKER_B 0x58u /* 0b1011000 */
#define BARKER_MAX_ERRORS 1u

#define TRAILER_BITS (BREDR_AC_BITS - BREDR_AC_DETECT_BITS)
#define BODY_BITS (BREDR_HEADER_FEC_BITS + BREDR_MAX_AIR_PAYLOAD_BITS)

static bool barker_ok(uint64_t window)
{
    uint64_t b = (window >> 57) & 0x7Fu;
    unsigned int d0 = bt_popcount64(b ^ BARKER_A);
    unsigned int d1 = bt_popcount64(b ^ BARKER_B);
    return (d0 < d1 ? d0 : d1) <= BARKER_MAX_ERRORS;
}

/* Publish a frame (the collected body, or a header-less shortened access
 * code) and go back to searching. The sliding window is kept: it runs
 * across packets. */
static bredr_status_t emit_frame(bredr_bitstream_decoder_t *dec, int has_header)
{
    bredr_frame_t *f = &dec->last_frame;
    if (has_header)
        *f = dec->building;
    else
        memset(f, 0, sizeof(*f));
    f->phy = RECEIVER_PHY_BR;
    f->lap = dec->lap;
    f->ac_errors = dec->ac_errors;
    f->has_header = has_header ? 1u : 0u;
    dec->frame_ready = 1;
    dec->state = BREDR_DEC_SEARCHING;
    return BREDR_VALID_PACKET;
}

static bredr_status_t push_searching(bredr_bitstream_decoder_t *dec, uint8_t b)
{
    dec->sw_window = (dec->sw_window >> 1) | ((uint64_t)b << 63);
    if (dec->window_fill < 64u)
        dec->window_fill++;
    if (dec->window_fill < 64u || !barker_ok(dec->sw_window))
        return BREDR_SEARCHING;

    uint32_t lap = (uint32_t)((dec->sw_window >> 34) & BREDR_LAP_MASK);
    unsigned int errors = bt_popcount64(dec->sw_window ^ bredr_gen_syncword(lap));
    if (errors > dec->max_ac_errors)
        return BREDR_SEARCHING;

    dec->lap = lap;
    dec->ac_errors = (uint8_t)errors;

    /* Inquiry LAPs only ever carry ID packets (a shortened access code):
     * inquiry responses use the responder's own access code. */
    if (bredr_lap_is_inquiry(lap))
        return emit_frame(dec, 0);

    dec->sw_last = (uint8_t)(dec->sw_window >> 63);
    dec->trailer_bits = 0u;
    dec->trailer_count = 0u;
    dec->state = BREDR_DEC_TRAILER;
    return BREDR_COLLECTING;
}

/* The trailer alternates, starting with the complement of the last sync-word
 * bit: sw_last 1 -> received 0,1,0,1 (0xA packed LSB-first); sw_last 0 ->
 * 1,0,1,0 (0x5). Anything else is a shortened access code. */
static bredr_status_t push_trailer(bredr_bitstream_decoder_t *dec, uint8_t b)
{
    dec->trailer_bits |= (uint8_t)(b << dec->trailer_count);
    if (++dec->trailer_count < TRAILER_BITS)
        return BREDR_COLLECTING;

    if (dec->trailer_bits != (dec->sw_last ? 0xAu : 0x5u))
        return emit_frame(dec, 0);

    memset(&dec->building, 0, sizeof(dec->building));
    dec->body_bits = 0u;
    dec->state = BREDR_DEC_COLLECTING;
    return BREDR_COLLECTING;
}

static bredr_status_t push_collecting(bredr_bitstream_decoder_t *dec, uint8_t b)
{
    bredr_frame_t *f = &dec->building;
    if (dec->body_bits < BREDR_HEADER_FEC_BITS)
        f->header_raw |= (uint64_t)b << dec->body_bits;
    else
        bt_bit_or(f->air_payload, f->air_payload_bits++, b);

    if (++dec->body_bits < BODY_BITS)
        return BREDR_COLLECTING;
    return emit_frame(dec, 1);
}

void bredr_bitstream_decoder_init(bredr_bitstream_decoder_t *dec,
                                  uint8_t max_ac_errors)
{
    if (!dec)
        return;
    memset(dec, 0, sizeof(*dec));
    dec->max_ac_errors = max_ac_errors;
    dec->state = BREDR_DEC_SEARCHING;
}

bredr_status_t bredr_bitstream_decoder_push_bit(bredr_bitstream_decoder_t *dec,
                                                uint8_t bit)
{
    if (!dec)
        return BREDR_ERROR;

    uint8_t b = bit ? 1u : 0u;
    switch (dec->state)
    {
    case BREDR_DEC_SEARCHING:  return push_searching(dec, b);
    case BREDR_DEC_TRAILER:    return push_trailer(dec, b);
    case BREDR_DEC_COLLECTING: return push_collecting(dec, b);
    }
    return BREDR_ERROR;
}

int bredr_bitstream_decoder_get_frame(bredr_bitstream_decoder_t *dec,
                                      bredr_frame_t *out)
{
    if (!dec || !out || !dec->frame_ready)
        return -1;
    *out = dec->last_frame;
    dec->frame_ready = 0;
    return 0;
}
