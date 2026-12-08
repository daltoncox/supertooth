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
    return 0;
}
