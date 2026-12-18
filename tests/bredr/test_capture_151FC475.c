#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "bredr_codec.h"
#include "bredr_clock_recovery.h"
#include "receive_event_models.h"
#include "capture_151FC475.h"

int main(void)
{
    bredr_link_t *link = malloc(sizeof(*link));
    if(!link) return 1;
    bredr_link_init(link, CAP_LAP);
    int recovered=0;
    uint8_t got_uap=0, got_clk=0;
    for(int i=0;i<cap_151FC475_n;i++){
        const cap_pkt_t *p=&cap_151FC475[i];
        bredr_frame_t f;
        memset(&f,0,sizeof(f));
        f.has_header=1;
        f.header_raw=p->header_raw;
        f.air_payload_bits=p->air_payload_bits;
        unsigned nbytes=(p->air_payload_bits+7u)/8u;
        if(nbytes>sizeof(f.air_payload)) nbytes=sizeof(f.air_payload);
        memcpy(f.air_payload,p->air_payload,nbytes);
        bredr_event_t ev;
        memset(&ev,0,sizeof(ev));
        ev.meta.radio_sample_rate_hz=3200u;
        ev.meta.radio_start_sample_index=p->clkn;
        ev.meta.channel_index=(uint16_t)p->channel;
        ev.frame=f;
        int rc = bredr_recovery_process(link,&ev);
        if(rc){ recovered=1; got_uap=link->uap; got_clk=(uint8_t)link->clock_offset; printf("recovered at pkt %d: UAP=0x%02X clk6=%u\n",i,got_uap,got_clk); break; }
    }
    free(link);
    bredr_link_t *link2 = malloc(sizeof(*link2));
    if(!link2) return 1;
    if(!recovered){ fprintf(stderr,"FAIL: LAP 0x%08X never recovered (true UAP 0x%02X)\n", CAP_LAP, CAP_TRUE_UAP); return 1; }
    if(got_uap != CAP_TRUE_UAP){ fprintf(stderr,"FAIL: LAP 0x%08X wrong UAP got 0x%02X expected 0x%02X\n", CAP_LAP, got_uap, CAP_TRUE_UAP); return 1; }
    printf("PASS: LAP 0x%08X correctly recovered UAP 0x%02X (clk6 %u)\n", CAP_LAP, got_uap, got_clk);

    // 0-gap check: for every packet, decoding with its *true* clock must yield true UAP
    for(int i=0;i<cap_151FC475_n;i++){
        const cap_pkt_t *p=&cap_151FC475[i];
        uint8_t true_clk6 = (uint8_t)((p->clkn >> 1) & 0x3fu);
        bredr_frame_t f; memset(&f,0,sizeof(f));
        f.has_header=1; f.header_raw=p->header_raw;
        bredr_decoded_header_t hdr;
        int fec = bredr_header_decode(&f, true_clk6, BREDR_HEADER_FEC_TOLERANT, &hdr);
        uint8_t dec = bredr_header_uap(&hdr);
        if(fec < 0){
            fprintf(stderr,"FAIL: pkt %d header FEC decode failed\n", i);
            return 1;
        }
        if(dec != CAP_TRUE_UAP){
            fprintf(stderr,"FAIL: pkt %d true-clk decode 0x%02X != true 0x%02X\n", i, dec, CAP_TRUE_UAP);
            return 1;
        }
    }

    /* Real frames carrying the signal verdicts a correct classifier gives
     * for their true TYPEs (this is an EDR link: iPhone -> AirPods A2DP),
     * with 10% replaced by random ones (the real classifier errs on ~0.5%):
     * recovery never names a wrong UAP. With errors as the ONLY evidence
     * this does not hold (2 wrong in 5000 runs at 2%): evidence is only
     * safe because most of it is right and keeps striking the alias. */
    static const receiver_phy_t phys[] = {RECEIVER_PHY_UNKNOWN, RECEIVER_PHY_BR,
                                          RECEIVER_PHY_EDR, RECEIVER_PHY_EDR_2M,
                                          RECEIVER_PHY_EDR_3M};
    int wrong = 0, solved = 0;
    for (uint32_t seed = 1; seed <= 2000u; seed++)
    {
        uint32_t lcg = seed * 2654435761u;
        bredr_link_init(link2, CAP_LAP);
        for (int i = 0; i < cap_151FC475_n; i++)
        {
            const cap_pkt_t *p = &cap_151FC475[i];
            bredr_event_t ev;
            memset(&ev, 0, sizeof(ev));
            ev.meta.radio_sample_rate_hz = 3200u;
            ev.meta.radio_start_sample_index = p->clkn;
            ev.frame.has_header = 1;
            ev.frame.header_raw = p->header_raw;
            bredr_decoded_header_t th;
            bredr_header_decode(&ev.frame, (uint8_t)((p->clkn >> 1) & 0x3fu),
                                BREDR_HEADER_FEC_TOLERANT, &th);
            ev.frame.phy = bredr_edr_type_phy(th.type);
            ev.frame.payload_presence = th.type <= BREDR_PT_POLL ? EDR_PAYLOAD_ABSENT
                                                                 : EDR_PAYLOAD_PRESENT;
            lcg = lcg * 1664525u + 1013904223u;
            if ((lcg >> 8) % 100u < 10u)
            {
                ev.frame.phy = phys[(lcg >> 16) % 5u];
                ev.frame.payload_presence = (uint8_t)((lcg >> 24) % 3u);
            }
            if (bredr_recovery_process(link2, &ev))
            {
                solved++;
                if (link2->uap != CAP_TRUE_UAP)
                    wrong++;
                break;
            }
        }
    }
    free(link2);
    printf("fault injection: %d/2000 solved, %d wrong\n", solved, wrong);
    if (wrong)
    {
        fprintf(stderr, "FAIL: %d wrong UAPs under injected signal faults\n", wrong);
        return 1;
    }
    return 0;
}
