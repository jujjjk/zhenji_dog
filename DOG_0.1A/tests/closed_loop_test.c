/* Native host harness for sequence wrap and protocol safety invariants. */
#include "closed_loop.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
static unsigned sends;
static int queued(void *u,uint8_t port,uint32_t id,const uint8_t *data) {
    (void)u;(void)port;(void)id;(void)data;sends++;return 0;
}
static int receive(cl_context *c,cl_frame *f,uint32_t now) {
    uint8_t bytes[96];cl_encode(bytes,f);return cl_receive(c,bytes,96,now);
}
static void action(cl_context *c,uint32_t seq,uint32_t now) {
    cl_frame f;uint8_t p[78];unsigned i;uint32_t stamps[6];
    memset(p,0,sizeof(p));
    for(i=0;i<6;i++) {
        p[13*i]=(i<3)?1:2;p[13*i+1]=(uint8_t)((i<3?0x11:0x21)+i%3);
        p[13*i+4]=1;stamps[i]=now;
    }
    cl_health(c,63,stamps,0,1);
    memset(&f,0,sizeof(f));f.op=CL_PREPARE;f.board=0xa1;f.flags=CL_SHADOW;
    f.session=c->session;f.seq=seq;f.cycle=c->next_cycle;f.apply_us=c->next_tick;
    f.deadline_us=c->next_tick-1000;f.digest=cl_crc32(p,78);f.parts=2;f.length=39;
    memcpy(f.payload,p,39);assert(receive(c,&f,now)==CL_OK);
    f.part=1;memcpy(f.payload,p+39,39);assert(receive(c,&f,now)==CL_OK);
    f.op=CL_COMMIT;f.part=0;f.parts=0;f.length=0;memset(f.payload,0,52);
    assert(receive(c,&f,now)==CL_OK);
    cl_tick(c,c->next_tick,queued,0);
    assert(c->dispatched==seq && c->enqueue_mask==63 && c->tx_mask==0);
}
int main(void) {
    cl_context c;cl_frame f;uint8_t wire[96];unsigned i;
    cl_init(&c,0xa1,0x1234);
    memset(&f,0,sizeof(f));f.op=CL_OPEN;f.board=0xa1;f.flags=CL_SHADOW;
    f.session=10;f.cycle=1;f.apply_us=20000;f.length=8;f.payload[0]=0x34;f.payload[1]=0x12;
    assert(receive(&c,&f,0)==CL_OK);
    /* Set only the test fixture's historical sequence close to wrap. */
    c.received=0xfffffffeu;
    action(&c,0xffffffffu,1000);action(&c,0u,21000);action(&c,1u,41000);
    assert(sends==18);
    cl_note_tx(&c,0,0);assert(c.tx_mask==0);
    cl_note_tx(&c,1,0);assert(c.tx_mask==1);
    f.op=CL_PREPARE;f.seq=0;f.apply_us=c.next_tick;f.deadline_us=c.next_tick-1000;
    f.cycle=c.next_cycle;f.length=39;f.parts=2;memset(f.payload,0,52);
    assert(receive(&c,&f,61000)!=CL_OK);
    assert(c.state==CL_FAULT);
    /* Every truncated length must be rejected before any out-of-bounds read. */
    memset(wire,0,sizeof(wire));
    for(i=0;i<96;i++) { cl_frame decoded;assert(cl_decode(&decoded,wire,i)==CL_BAD_FRAME); }
    puts("C harness: sequence wrap, stale ACK, old sequence, truncation PASS");
    return 0;
}
