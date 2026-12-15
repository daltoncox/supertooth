/**
 * @file bredr_bitstream_decoder.h
 * @brief BR/EDR PHY-layer bitstream processor: real-time, push-bit API.
 *
 * Captures BR/EDR (Classic Bluetooth) packets from a demodulated 1 Mbps
 * GFSK bitstream, one bit at a time. All state lives in a
 * bredr_bitstream_decoder_t owned by the caller (one per channel; not
 * thread-safe).
 *
 * @code
 *   bredr_bitstream_decoder_t dec;
 *   bredr_bitstream_decoder_init(&dec, 0);   // exact access-code match
 *
 *   if (bredr_bitstream_decoder_push_bit(&dec, bit) == BREDR_VALID_PACKET) {
 *       bredr_frame_t frame;
 *       bredr_bitstream_decoder_get_frame(&dec, &frame);
 *   }
 * @endcode
 *
 * Access code detection
 * ---------------------
 * The 72-bit access code (AC) is a 4-bit preamble, a 64-bit sync word derived
 * from the LAP by a (64,30) block code, and a 4-bit trailer. Detection slides
 * a 64-bit window over the stream, rejects most windows cheaply with the
 * 7-bit barker field (bits 57-63), then extracts the LAP from bits 34-57,
 * regenerates the sync word and accepts it within max_ac_errors bit errors.
 * Bit errors inside the LAP field cause a miss (the regenerated word is
 * wrong); this decoder is the only access-code acceptance gate.
 *
 * Packet collection
 * -----------------
 * After a valid trailer the decoder collects the 54-bit FEC-encoded header
 * and then a fixed BREDR_MAX_AIR_PAYLOAD_BITS of payload. The header is
 * whitened with the (unknown) piconet clock, so its TYPE field cannot size
 * the packet here; semantic decode is left to higher layers once UAP/CLK
 * context exists. Payload bits are stored raw (air order, still whitened).
 * An invalid trailer, or an inquiry (GIAC/LIAC) LAP, yields a header-less
 * frame (shortened access code / ID packet).
 *
 * Core Spec: Vol 2 Part B 6.3 (access code), 7 (packet format), 7.4 (FEC),
 * 8 (packet types).
 */

#ifndef BREDR_BITSTREAM_DECODER_H
#define BREDR_BITSTREAM_DECODER_H

#include <stdint.h>

#include "phy.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ---------------------------------------------------------------------------
 * Constants
 * ---------------------------------------------------------------------------*/

/** Access code bits: preamble + sync word + trailer (4 + 64 + 4). */
#define BREDR_AC_BITS 72u
/** Preamble + sync word bits (the access code is detected after these). */
#define BREDR_AC_DETECT_BITS 68u
/** FEC-encoded header bits on air (18 header bits, 1/3 repetition). */
#define BREDR_HEADER_FEC_BITS 54u
/** Mask of the FEC-coded header bits in bredr_frame_t.header_raw. */
#define BREDR_HEADER_FEC_MASK ((1ull << BREDR_HEADER_FEC_BITS) - 1u)

/** LT_ADDR values (0 = broadcast, 1-7 = peripherals). */
#define BREDR_LT_ADDR_COUNT 8u

/** Payload bits retained per frame: the longest 5-slot Basic Rate body. */
#define BREDR_MAX_AIR_PAYLOAD_BITS 2999u
#define BREDR_MAX_AIR_PAYLOAD_BYTES ((BREDR_MAX_AIR_PAYLOAD_BITS + 7u) / 8u)

/** Lower Address Part width. */
#define BREDR_LAP_MASK 0xFFFFFFu

/** General / Limited Inquiry Access Code LAPs. Their packets use the DCI as
 * the UAP for HEC generation, so the HEC can be checked without knowing the
 * remote address. */
#define BREDR_LAP_GIAC 0x9E8B33u
#define BREDR_LAP_LIAC 0x9E8B00u

/** Default Check Initialization: the UAP used for inquiry packet HECs. */
#define BREDR_DCI 0x00u

/** Demodulated samples (2 per bit) available when the access code is
 * detected: preamble + sync word, before the trailer. */
#define BREDR_AC_DETECT_SAMPLES (BREDR_AC_DETECT_BITS * 2u)

/* ---------------------------------------------------------------------------
 * bredr_frame_t: a captured frame
 * ---------------------------------------------------------------------------*/

/**
 * On-air layout (LSB-first):
 *  | Preamble (4) | Sync Word (64) | Trailer (4) | Header FEC (54) | Payload |
 */
typedef struct
{
    /** Physical-layer modulation/coding of the captured packet. */
    receiver_phy_t phy;

    /** Payload presence read off the signal (edr_payload_presence_t;
     *  0 = unknown). With phy, it constrains the header TYPE
     *  (bredr_type_fits_signal()). */
    uint8_t payload_presence;

    /** LAP extracted from the access-code sync word. */
    uint32_t lap;

    /** Sync-word bit errors at detection (<= the decoder's max_ac_errors). */
    uint8_t ac_errors;

    /** Raw FEC-encoded header bits; bit 0 = first received. Valid only
     * when has_header. */
    uint64_t header_raw;

    /** On-air payload bits in reception order, packed LSB-first, still
     * whitened. */
    uint8_t air_payload[BREDR_MAX_AIR_PAYLOAD_BYTES];
    unsigned int air_payload_bits;

    /** Nonzero when the frame carries a header and payload; zero for a
     * shortened access code (only lap and ac_errors are valid). */
    uint8_t has_header;
} bredr_frame_t;

static inline unsigned int bredr_frame_air_payload_bytes(const bredr_frame_t *frame)
{
    return frame ? ((frame->air_payload_bits + 7u) / 8u) : 0u;
}

/* ---------------------------------------------------------------------------
 * Decoder
 * ---------------------------------------------------------------------------*/

/** bredr_bitstream_decoder_push_bit() result (treat negatives as errors). */
typedef enum
{
    BREDR_ERROR = -1,
    BREDR_SEARCHING = 0,    /**< scanning for an access code */
    BREDR_COLLECTING = 1,   /**< access code matched; collecting the body */
    BREDR_VALID_PACKET = 2, /**< a frame is ready: call get_frame() */
} bredr_status_t;

typedef enum
{
    BREDR_DEC_SEARCHING = 0,
    BREDR_DEC_TRAILER,
    BREDR_DEC_COLLECTING,
} bredr_dec_state_t;

/** Per-channel decoder state. Treat as opaque. */
typedef struct
{
    uint8_t max_ac_errors;

    /** Sliding window over the stream: bit 0 oldest, bit 63 newest. */
    uint64_t sw_window;
    unsigned int window_fill; /**< bits in sw_window (saturates at 64) */

    bredr_dec_state_t state;

    /* Current access-code match. */
    uint32_t lap;
    uint8_t ac_errors;
    uint8_t sw_last;      /**< last sync-word bit: selects the trailer */
    uint8_t trailer_bits; /**< trailer bits so far, LSB-first */
    unsigned int trailer_count;

    /** Frame under construction (header, then payload bits). */
    bredr_frame_t building;
    unsigned int body_bits; /**< header + payload bits collected */

    /** Most recently completed frame, valid while frame_ready. */
    bredr_frame_t last_frame;
    int frame_ready;
} bredr_bitstream_decoder_t;

/**
 * @brief Initialise (or reset) a decoder.
 *
 * @param max_ac_errors  Sync-word bit errors accepted as an access-code
 *                       match (0 = exact).
 */
void bredr_bitstream_decoder_init(bredr_bitstream_decoder_t *dec,
                                  uint8_t max_ac_errors);

/** Push one demodulated bit (only the LSB is used), in reception order. */
bredr_status_t bredr_bitstream_decoder_push_bit(bredr_bitstream_decoder_t *dec,
                                                uint8_t bit);

/** True right after the push that completed the 54-bit FEC header of the
 *  packet being collected: everything after it may be EDR (DPSK), which
 *  the caller can only classify from the samples (see dsp/edr_detect.h). */
static inline int bredr_bitstream_decoder_header_complete(const bredr_bitstream_decoder_t *dec)
{
    return dec && dec->state == BREDR_DEC_COLLECTING &&
           dec->body_bits == BREDR_HEADER_FEC_BITS;
}

/** Copy out the frame signalled by BREDR_VALID_PACKET.
 * @return 0 on success, -1 when no frame is ready. */
int bredr_bitstream_decoder_get_frame(bredr_bitstream_decoder_t *dec,
                                      bredr_frame_t *out);

#ifdef __cplusplus
}
#endif

#endif /* BREDR_BITSTREAM_DECODER_H */
