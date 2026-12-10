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
/* Focused cl_tick fixtures: one prior successful dispatch, then one absent
   transaction. No hardware or claimed motor response is involved. */
static void missed_period(cl_context *c,uint32_t base,uint8_t mode) {
    uint32_t stamps[6];unsigned i;
    cl_init(c,0xa1,123);c->wire_flags=mode;c->live_armed=1;
    c->session=1;c->state=CL_ACTIVE;c->has_active=1;c->dispatched=1;
    c->last_dispatch_us=base;c->next_tick=base+CL_PERIOD_US;c->next_cycle=2;
    memset(c->active,0xa5,sizeof(c->active));
    for(i=0;i<6;i++) stamps[i]=base;
    cl_health(c,63,stamps,0,1);sends=0;
    cl_tick(c,base+CL_PERIOD_US,queued,0);
    assert(c->state==CL_HOLD && c->missed==1 && !sends);
    assert(c->last_dispatch_us==base && c->dispatched==1 && c->active[0]==0xa5);
    assert(c->next_tick==base+40000u && c->next_cycle==3);
}
static void committed_current(cl_context *c) {
    c->state=CL_COMMITTED;c->pending_cycle=c->next_cycle;
    c->apply_us=c->next_tick;c->deadline_us=c->next_tick-1000;
    c->pending_seq=c->committed=2;
}
static int queue_failed(void *u,uint8_t port,uint32_t id,const uint8_t *data) {
    (void)u;(void)port;(void)id;(void)data;return 1;
}
static void watchdog_tests(void) {
    static const uint32_t bases[]={20000u,0xffff8ad0u};
    static const uint32_t jitter[]={0u,1u,200u,201u,500u,1000u};
    unsigned b,j,mode;cl_context c;
    for(mode=CL_SHADOW;mode<=CL_LIVE;mode++) for(b=0;b<2;b++) {
        uint32_t base=bases[b];
        for(j=0;j<sizeof(jitter)/sizeof(jitter[0]);j++) {
            uint32_t now=base+40000u+jitter[j];
            missed_period(&c,base,(uint8_t)mode);committed_current(&c);
            cl_tick(&c,base+39999u,queued,0);
            assert(c.state==CL_COMMITTED && !sends); /* never dispatch early */
            cl_tick(&c,now,queued,0);
            assert(c.state==CL_ACTIVE && c.dispatched==2 && sends==6);
            assert(c.last_dispatch_us==now && c.missed==1 && c.tx_mask==0);
            cl_tick(&c,now,queued,0);assert(sends==6); /* never duplicate dispatch */
        }
        missed_period(&c,base,(uint8_t)mode);committed_current(&c);
        cl_tick(&c,base+43001u,queued,0);
        assert(c.state==CL_FAULT && c.fault==CL_DEADLINE && !sends);
        assert(c.last_dispatch_us==base && c.dispatched==1);

        missed_period(&c,base,(uint8_t)mode);
        cl_tick(&c,base+39999u,queued,0);assert(c.state==CL_HOLD);
        cl_tick(&c,base+40000u,queued,0);
        assert(c.state==CL_HOLD && c.missed==2 && !sends && c.last_dispatch_us==base);
        cl_tick(&c,base+60000u,queued,0);assert(c.state==CL_HOLD && c.missed==3 && !sends);
        cl_tick(&c,base+80000u,queued,0);assert(c.state==CL_HOLD && c.missed==4 && !sends);
        cl_tick(&c,base+100000u,queued,0);assert(c.state==CL_HOLD && c.missed==5 && !sends);
        cl_tick(&c,base+104999u,queued,0);assert(c.state==CL_HOLD && !sends);
        cl_tick(&c,base+105000u,queued,0);
        assert(c.state==CL_FAULT && c.fault==CL_WATCHDOG && !sends);
        cl_tick(&c,base+105001u,queued,0);assert(c.state==CL_FAULT && !sends);

        missed_period(&c,base,(uint8_t)mode);committed_current(&c);
        c.next_tick+=50;c.apply_us+=50; /* small phase adjustment must not fault at 40 ms */
        cl_tick(&c,base+40000u,queued,0);
        assert(c.state==CL_COMMITTED && !sends);
        cl_tick(&c,base+40100u,queued,0);
        assert(c.state==CL_ACTIVE && sends==6 && c.last_dispatch_us==base+40100u);

        missed_period(&c,base,(uint8_t)mode);committed_current(&c);
        c.pending_cycle--;cl_tick(&c,base+40000u,queued,0);
        assert(c.fault==CL_STATE && !sends);
        missed_period(&c,base,(uint8_t)mode);committed_current(&c);
        c.apply_us--;cl_tick(&c,base+40000u,queued,0);
        assert(c.fault==CL_STATE && !sends);

        missed_period(&c,base,(uint8_t)mode);
        c.next_tick+=80000;committed_current(&c);
        cl_tick(&c,base+104999u,queued,0);assert(c.state==CL_COMMITTED && !sends);
        cl_tick(&c,base+105000u,queued,0);assert(c.fault==CL_WATCHDOG && !sends);
        cl_tick(&c,base+120000u,queued,0); /* even exact tick cannot revive old output */
        assert(c.fault==CL_WATCHDOG && !sends);

        missed_period(&c,base,(uint8_t)mode);
        c.next_tick=base+105000u;committed_current(&c);
        cl_tick(&c,base+105000u,queued,0); /* no COMMIT exception at hard timeout */
        assert(c.fault==CL_WATCHDOG && c.last_dispatch_us==base && !sends);

        missed_period(&c,base,(uint8_t)mode);committed_current(&c);
        cl_tick(&c,base+40001u,queue_failed,0);
        assert(c.fault==CL_CAN_QUEUE && c.last_dispatch_us==base && c.dispatched==1);

        for(j=CL_PREPARING;j<=CL_PREPARED;j++) {
            missed_period(&c,base,(uint8_t)mode);c.state=(uint8_t)j;
            c.deadline_us=base+39000u;cl_tick(&c,c.deadline_us,queued,0);
            assert(c.fault==CL_DEADLINE && !sends && c.last_dispatch_us==base);
        }
    }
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
    watchdog_tests();
    puts("C harness: sequence wrap, stale ACK, old sequence, truncation, watchdog jitter/HOLD/timeout/wrap PASS");
    return 0;
}
