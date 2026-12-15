/* BR/EDR PHY tagging through the real channel processor (no RF hardware).
 *
 * Synthesises full packets -- preamble, sync word, trailer and a 54-bit
 * header in GFSK, then a BR (GFSK) or EDR 2M / 3M (guard + DPSK sync +
 * payload) body -- runs them through the channelizer bank and
 * bredr_channel_processor in ragged blocks, and checks:
 *  - the emitted frame's phy matches the transmitted PHY, and it is
 *    tagged as carrying a payload;
 *  - the EDR capture starts at the header end (calibrates
 *    BREDR_HEADER_END_OFFSET): the captured samples match the stream from
 *    the true header end;
 *  - a capture straddling block boundaries gives the same answer.
 */
#include <complex.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "bredr_channel_processor.h"
#include "bredr_codec.h"
#include "bredr_edr_signal.h"
#include "collector.h"
#include "test_assert.h"

#define TEST_LAP 0x1FC475u
#define LEAD 40u
#define AC_HDR_BITS (72u + 54u)
/* Enough silence after the packet for the decoder's fixed-length body. */
#define TAIL_SAMPLES (2u * (BREDR_HEADER_FEC_BITS + BREDR_MAX_AIR_PAYLOAD_BITS + 64u))

static _Atomic unsigned int g_shutdown;

/* Preamble + sync word + trailer + random header, LSB-first air order. */
static void build_ac_header(uint8_t *bits, uint32_t seed)
{
    uint64_t sw = bredr_gen_syncword(TEST_LAP);
    unsigned int k = 0u;
    uint8_t first = (uint8_t)(sw & 1u);
    for (unsigned int i = 0; i < 4u; i++) /* preamble ends opposite to sw[0] */
        bits[k++] = (uint8_t)((i & 1u) ? !first : first) ^ 1u;
    for (unsigned int i = 0; i < 64u; i++)
        bits[k++] = (uint8_t)((sw >> i) & 1u);
    uint8_t last = (uint8_t)(sw >> 63);
    for (unsigned int i = 0; i < 4u; i++) /* alternating, from !last */
        bits[k++] = (uint8_t)((i & 1u) ? last : !last);
    uint32_t s = seed * 2654435761u + 1u;
    for (unsigned int i = 0; i < 54u; i++)
        bits[k++] = (uint8_t)((test_lcg_next(&s) >> 11) & 1u);
}

typedef struct
{
    receiver_phy_t phy;   /* emitted frame's phy (UNKNOWN if none) */
    uint8_t presence;     /* emitted frame's payload_presence */
    int frames;
    int align;            /* capture offset vs true header end; 99 = none */
} run_result_t;

static run_result_t run_packet(const edr_sig_params_t *p, unsigned int block)
{
    run_result_t res = {.phy = RECEIVER_PHY_UNKNOWN, .frames = 0, .align = 99};
    uint8_t bits[AC_HDR_BITS];
    build_ac_header(bits, p->seed);

    unsigned int cap = edr_sig_max_samples(LEAD, AC_HDR_BITS, p->payload_symbols);
    float complex *wide = malloc(cap * sizeof(*wide));
    unsigned int hdr_end = 0u;
    unsigned int n = edr_sig_build(p, LEAD, bits, AC_HDR_BITS, wide, &hdr_end);
    float complex *ch = NULL;
    unsigned int nch = edr_sig_channelize(wide, n, &ch);
    free(wide);

    /* Append silence for the decoder's fixed-length body. */
    unsigned int total = nch + TAIL_SAMPLES;
    ch = realloc(ch, total * sizeof(*ch));
    memset(ch + nch, 0, TAIL_SAMPLES * sizeof(*ch));
    const unsigned int true_start = hdr_end / 4u + EDR_SIG_CHAN_DELAY;

    collector_t out;
    collector_init(&out, sizeof(bredr_event_t), 16u, &g_shutdown);
    bredr_channel_processor_t *proc = calloc(1, sizeof(*proc));
    proc->rx.reader.view_stride = 1u;
    proc->rx.reader.view_decimation = 4u;
    proc->rx.reader.view_center_hz = 2441000000u;
    bredr_channel_config_t cfg = {.max_ac_errors = 2u};
    bredr_channel_processor_init(proc, 39u, &cfg, &out, false);

    /* Blocks must be whole symbols (2 samples). */
    block &= ~1u;
    bool aligned_checked = false;
    for (unsigned int off = 0; off < total; off += block)
    {
        unsigned int len = total - off < block ? total - off : block;
        len &= ~1u;
        if (!len)
            break;
        bredr_channel_processor_process_stream(proc, ch + off, len,
                                               (uint64_t)off * 4u);
        /* Once the capture is full, find where it starts in the stream. */
        if (!aligned_checked && proc->edr_fill >= EDR_DETECT_CAPTURE_SAMPLES)
        {
            aligned_checked = true;
            for (int d = -8; d <= 8; d++)
            {
                long st = (long)true_start + d;
                bool match = true;
                for (unsigned int i = 16u; i < 64u && match; i++)
                    match = proc->edr_buf[i] == ch[st + (long)i];
                if (match)
                {
                    res.align = d;
                    break;
                }
            }
        }
    }

    bredr_event_t ev;
    while (collector_count(&out) > 0u && collector_pop(&out, &ev) == 0)
    {
        if (!ev.frame.has_header || ev.frame.lap != TEST_LAP)
            continue;
        res.frames++;
        res.phy = ev.frame.phy;
        res.presence = ev.frame.payload_presence;
    }
    bredr_channel_processor_destroy(proc);
    free(proc);
    collector_destroy(&out);
    free(ch);
    return res;
}

static void test_phy_tagging(void)
{
    static const receiver_phy_t phys[] = {RECEIVER_PHY_BR, RECEIVER_PHY_EDR_2M,
                                          RECEIVER_PHY_EDR_3M};
    static const unsigned int blocks[] = {65536u, 1000u, 98u};
    static const float guards[] = {4.75f, 5.0f, 5.25f};
    /* The same packet at every block size: the verdict must not depend on
     * where the blocks split the capture. */
    receiver_phy_t first[3][3];
    for (unsigned int i = 0; i < 3u; i++)
        for (unsigned int b = 0; b < 3u; b++)
            for (unsigned int g = 0; g < 3u; g++)
            {
                edr_sig_params_t p = {
                    .phy = phys[i], .h = 0.32f, .cfo_hz = 25000.0f,
                    .snr_db = 25.0f, .guard_us = guards[g],
                    .payload_symbols = 300u, .seed = 11u + i * 9u + g,
                };
                run_result_t r = run_packet(&p, blocks[b]);
                if (b == 0u)
                    first[i][g] = r.phy;
                CHECK(r.phy == first[i][g], "%s guard=%.2f: block=%u tagged %s, "
                      "block=%u %s", receiver_phy_name(phys[i]), guards[g],
                      blocks[b], receiver_phy_name(r.phy), blocks[0],
                      receiver_phy_name(first[i][g]));
                CHECK(r.presence == EDR_PAYLOAD_PRESENT, "%s block=%u: presence %u",
                      receiver_phy_name(phys[i]), blocks[b], r.presence);
                CHECK(r.frames == 1, "%s block=%u: %d frames",
                      receiver_phy_name(phys[i]), blocks[b], r.frames);
                /* 8DPSK may come out as EDR of unknown rate. */
                CHECK(r.phy == phys[i] ||
                          (phys[i] == RECEIVER_PHY_EDR_3M && r.phy == RECEIVER_PHY_EDR),
                      "%s block=%u guard=%.2f: tagged %s",
                      receiver_phy_name(phys[i]), blocks[b], guards[g],
                      receiver_phy_name(r.phy));
                CHECK(r.align == 0,
                      "%s block=%u: capture starts %d samples off the header end",
                      receiver_phy_name(phys[i]), blocks[b], r.align);
                if (b == 0u && g == 1u)
                    printf("%-7s -> %-7s (capture offset %+d)\n",
                           receiver_phy_name(phys[i]), receiver_phy_name(r.phy),
                           r.align);
            }
}

int main(void)
{
    test_phy_tagging();
    return test_finish("test_bredr_edr_phy");
}
