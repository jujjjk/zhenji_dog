#include "closed_loop.h"
#include <string.h>
#include <math.h>

static uint16_t r16(const uint8_t *p) { return (uint16_t)(p[0]|((uint16_t)p[1]<<8)); }
static uint32_t r32(const uint8_t *p) {
    return (uint32_t)p[0]|((uint32_t)p[1]<<8)|((uint32_t)p[2]<<16)|((uint32_t)p[3]<<24);
}
static uint64_t r64(const uint8_t *p) { return r32(p)|((uint64_t)r32(p+4)<<32); }
static void w16(uint8_t *p,uint16_t x) { p[0]=(uint8_t)x;p[1]=(uint8_t)(x>>8); }
static void w32(uint8_t *p,uint32_t x) {
    p[0]=(uint8_t)x;p[1]=(uint8_t)(x>>8);p[2]=(uint8_t)(x>>16);p[3]=(uint8_t)(x>>24);
}
static void w64(uint8_t *p,uint64_t x) { w32(p,(uint32_t)x);w32(p+4,(uint32_t)(x>>32)); }
/* Valid time/sequence distances must be strictly less than half the uint32 range. */
static int newer(uint32_t a,uint32_t b) { uint32_t d=a-b;return d && d<0x80000000u; }
static int due(uint32_t now,uint32_t t) { return now==t || newer(now,t); }

uint32_t cl_crc32(const uint8_t *p,size_t n) {
    uint32_t c=0xffffffffu;size_t i;unsigned k;
    for(i=0;i<n;i++) { c^=p[i];for(k=0;k<8;k++) c=(c>>1)^((c&1u)?0xedb88320u:0u); }
    return c^0xffffffffu;
}
int cl_decode(cl_frame *f,const uint8_t *p,size_t n) {
    size_t i;
    if(n!=CL_FRAME_SIZE || memcmp(p,"LZC2",4) || p[4]!=2u ||
       (p[6]!=0xa1u && p[6]!=0xb1u) || r16(p+32)>CL_PAYLOAD_SIZE ||
       cl_crc32(p,92)!=r32(p+92)) return CL_BAD_FRAME;
    for(i=40u+r16(p+32);i<92;i++) if(p[i]) return CL_BAD_FRAME;
    memset(f,0,sizeof(*f));
    f->op=p[5];f->board=p[6];f->flags=p[7];f->session=r64(p+8);
    f->seq=r32(p+16);f->cycle=r32(p+20);f->apply_us=r32(p+24);
    f->deadline_us=r32(p+28);f->length=r16(p+32);f->part=p[34];f->parts=p[35];
    f->digest=r32(p+36);memcpy(f->payload,p+40,f->length);return CL_OK;
}
void cl_encode(uint8_t p[CL_FRAME_SIZE],const cl_frame *f) {
    memset(p,0,CL_FRAME_SIZE);memcpy(p,"LZC2",4);p[4]=2;p[5]=f->op;
    p[6]=f->board;p[7]=f->flags;w64(p+8,f->session);w32(p+16,f->seq);
    w32(p+20,f->cycle);w32(p+24,f->apply_us);w32(p+28,f->deadline_us);
    w16(p+32,f->length);p[34]=f->part;p[35]=f->parts;w32(p+36,f->digest);
    if(f->length<=CL_PAYLOAD_SIZE) memcpy(p+40,f->payload,f->length);
    w32(p+92,cl_crc32(p,92));
}
size_t cl_context_size(void) { return sizeof(cl_context); }
void cl_init(cl_context *c,uint8_t board,uint64_t boot) {
    memset(c,0,sizeof(*c));c->board=board;c->boot=boot;
    c->wire_flags=CL_SHADOW;c->selected_mask=63;
    c->watchdog_us=40000;c->feedback_max_age_us=60000;c->lateness_us=200;
}
void cl_health(cl_context *c,uint16_t mask,const uint32_t stamps[6],uint8_t off,uint8_t locked) {
    c->feedback_mask=mask;c->bus_off=off;c->clock_locked=locked;
    memcpy(c->feedback_us,stamps,sizeof(c->feedback_us));
}
static int healthy(const cl_context *c,uint32_t now) {
    unsigned i;
    if(!c->clock_locked || c->bus_off || c->feedback_mask!=63u) return 0;
    for(i=0;i<6;i++) if(now-c->feedback_us[i]>c->feedback_max_age_us) return 0;
    return 1;
}
static int fail(cl_context *c,int error) {
    c->rejected++;
    if(c->session) { c->state=CL_FAULT;c->fault=(uint8_t)error;c->parts_mask=0; }
    return error;
}
void cl_fault(cl_context *c,uint8_t error) { (void)fail(c,error); }
void cl_live_mode(cl_context *c) { c->wire_flags=CL_LIVE;c->selected_mask=0; }
int cl_live_arm(cl_context *c,uint16_t mask,const float centers[6]) {
    unsigned i;
    if(c->wire_flags!=CL_LIVE || c->state!=CL_READY || c->live_armed || mask>63) return CL_STATE;
    for(i=0;i<6;i++) if(!isfinite(centers[i])) return CL_COMMAND;
    memcpy(c->center,centers,sizeof(c->center));c->selected_mask=mask;c->live_armed=1;return CL_OK;
}
static int command_valid(const cl_context *c) {
    unsigned i;uint16_t seen=0;
    for(i=0;i<6;i++) {
        const uint8_t *p=c->pending+13*i;uint32_t id=r32(p+1);
        uint8_t motor=(uint8_t)id,group=(uint8_t)(motor>>4),joint=(uint8_t)(motor&15);
        uint8_t first=(c->board==0xa1u)?1u:3u,slot;
        if((id>>24)!=1u || joint<1u || joint>3u || group<first || group>first+1u ||
           p[0]!=(uint8_t)(group-first+1u)) return 0;
        slot=(uint8_t)((group-first)*3u+joint-1u);
        if(c->wire_flags==CL_LIVE) {
            float q=((p[5]*256u+p[6])*25.14f/65535.0f)-12.57f;
            float v=((p[7]*256u+p[8])*88.0f/65535.0f)-44.0f;
            float kp=(p[9]*256u+p[10])*500.0f/65535.0f;
            float kd=(p[11]*256u+p[12])*5.0f/65535.0f;
            float tq=((id>>8)&65535u)*34.0f/65535.0f-17.0f;
            /* Bench-only bounds, independent of formal policy PD. Enforce canonical
               order so masks/TX markers always identify the same motor. */
            if(slot!=i || fabsf(q-c->center[slot])>0.15f || fabsf(v)>0.201f ||
               kp>5.001f || kd>0.501f || fabsf(tq)>0.501f) return 0;
        }
        if(seen&(1u<<slot)) return 0;
        seen|=(uint16_t)(1u<<slot);
    }
    return seen==63u;
}
int cl_receive(cl_context *c,const uint8_t *data,size_t size,uint32_t now) {
    cl_frame f;int error=cl_decode(&f,data,size);
    if(error) return fail(c,error);
    if(f.board!=c->board) return fail(c,CL_BAD_FRAME);
    c->request_seq=f.seq;c->last_rx_us=now;
    /* Wire flags must match the explicitly selected firmware mode. */
    if(f.flags!=c->wire_flags) return fail(c,CL_NO_OUTPUT);
    if(f.op==CL_HELLO || f.op==CL_STATUS) {
        if(f.length || f.parts || f.part) return fail(c,CL_BAD_FRAME);
        return CL_OK; /* Never refresh watchdog or clear faults. */
    }
    if(f.op==CL_OPEN) {
        if(c->state!=CL_DISARMED || !c->boot || !f.session ||
           f.session<=c->highest_session || f.length!=8 || r64(f.payload)!=c->boot ||
           f.cycle!=1 || f.parts || f.part || !newer(f.apply_us,now) ||
           f.apply_us-now>1000000u) return fail(c,CL_SESSION);
        c->session=f.session;c->highest_session=f.session;c->next_tick=f.apply_us;
        c->next_cycle=1;c->received=c->prepared=c->committed=c->dispatched=0;
        c->parts_mask=0;c->has_active=0;c->fault=0;c->state=CL_READY;
        c->live_armed=0;
        c->enqueue_mask=c->tx_mask=0;return CL_OK;
    }
    if(c->wire_flags==CL_LIVE && f.op==CL_DISARM && !c->session && !f.session && !f.length) {
        c->state=CL_DISARMED;c->fault=0;c->live_armed=0;return CL_OK;
    }
    if(!c->session || f.session!=c->session) return fail(c,CL_SESSION);
    if(f.op==CL_DISARM) {
        if(f.length || f.part || f.parts) return fail(c,CL_BAD_FRAME);
        c->session=0;c->state=CL_DISARMED;c->fault=0;c->parts_mask=0;c->has_active=0;
        c->live_armed=0;
        return CL_OK; /* Explicit re-open with a new session is required. */
    }
    if(c->state==CL_FAULT) return CL_STATE;
    if(f.op==CL_CANCEL) {
        if(f.length || f.seq!=c->pending_seq || c->state==CL_COMMITTED)
            return fail(c,CL_STATE); /* Never pretend a committed frame was rolled back. */
        c->parts_mask=0;c->state=c->has_active?CL_HOLD:CL_READY;return CL_OK;
    }
    if(f.op!=CL_PREPARE && f.op!=CL_COMMIT) return fail(c,CL_BAD_FRAME);
    if(c->wire_flags==CL_LIVE && !c->live_armed) return fail(c,CL_NO_OUTPUT);
    if(!healthy(c,now)) return fail(c,CL_HEALTH);
    if(f.cycle!=c->next_cycle || f.apply_us!=c->next_tick ||
       !newer(f.deadline_us,now) || !newer(f.apply_us,f.deadline_us) ||
       f.apply_us-f.deadline_us<100u) { c->missed++;return fail(c,CL_DEADLINE); }
    if(f.op==CL_PREPARE) {
        if(f.parts!=2 || f.part>1 || f.length!=39) return fail(c,CL_BAD_FRAME);
        if(c->state==CL_PREPARING) {
            if(f.seq!=c->pending_seq || f.cycle!=c->pending_cycle ||
               f.apply_us!=c->apply_us || f.deadline_us!=c->deadline_us ||
               f.digest!=c->digest || (c->parts_mask&(1u<<f.part))) return fail(c,CL_SEQUENCE);
        } else {
            if(c->state==CL_PREPARED || c->state==CL_COMMITTED || f.part!=0 ||
               !newer(f.seq,c->received)) return fail(c,CL_SEQUENCE);
            c->pending_seq=f.seq;c->pending_cycle=f.cycle;c->apply_us=f.apply_us;
            c->deadline_us=f.deadline_us;c->digest=f.digest;c->parts_mask=0;
            c->received=f.seq;c->state=CL_PREPARING;
        }
        memcpy(c->pending+39u*f.part,f.payload,39);c->parts_mask|=(uint8_t)(1u<<f.part);
        if(c->parts_mask==3) {
            if(cl_crc32(c->pending,78)!=c->digest) return fail(c,CL_DIGEST);
            if(!command_valid(c)) return fail(c,CL_COMMAND);
            c->prepared=f.seq;c->state=CL_PREPARED;
        }
        return CL_OK;
    }
    if(f.length || f.part || f.parts || c->state!=CL_PREPARED ||
       f.seq!=c->pending_seq || f.digest!=c->digest || f.deadline_us!=c->deadline_us)
        return fail(c,CL_STATE);
    c->committed=f.seq;c->state=CL_COMMITTED;return CL_OK;
}
void cl_tick(cl_context *c,uint32_t now,cl_shadow_enqueue enqueue,void *user) {
    unsigned i;uint32_t late,slots,cycle,action_age;
    if(!c->session || c->state==CL_FAULT) return;
    if(c->wire_flags==CL_LIVE && !c->live_armed) return;
    if(!healthy(c,now)) { (void)fail(c,CL_HEALTH);return; }
    if((c->state==CL_PREPARING || c->state==CL_PREPARED) && due(now,c->deadline_us)) {
        c->missed++;(void)fail(c,CL_DEADLINE);return;
    }
    action_age=now-c->last_dispatch_us;
    if(c->has_active && action_age>=c->watchdog_us) {
        /* A missed period may HOLD the previous target without resending it or
           refreshing last_dispatch_us. At the watchdog boundary, permit ONLY a
           committed action for the current due tick, within the normal dispatch
           tolerance AND watchdog+tolerance. Exact timer equality is not required.
           With defaults: one missing 20 ms frame may recover at 40 ms + <=200 us;
           without that committed action, fault at 40 ms (no blanket grace period).
           A future/stale commitment or a long polling stall cannot revive output.
           Subtract after the >= check to avoid overflow in watchdog+tolerance. */
        if(c->state!=CL_COMMITTED || c->pending_cycle!=c->next_cycle ||
           c->apply_us!=c->next_tick || !due(now,c->next_tick) ||
           now-c->next_tick>c->lateness_us ||
           action_age-c->watchdog_us>c->lateness_us) {
            (void)fail(c,CL_WATCHDOG);return;
        }
    }
    if(!due(now,c->next_tick)) return;
    late=now-c->next_tick;slots=late/CL_PERIOD_US+1;cycle=c->next_cycle;
    c->next_tick+=slots*CL_PERIOD_US;c->next_cycle+=slots;c->missed+=slots-1;
    if(late>c->lateness_us) { c->missed++;(void)fail(c,CL_DEADLINE);return; }
    if(c->state!=CL_COMMITTED) {
        /* No transaction for this tick: count once, retain the active target and
           its original watchdog age. Partial PREPARE/COMMIT timeouts above are
           transaction failures (CL_DEADLINE), not recoverable missing frames. */
        c->missed++;if(c->has_active) c->state=CL_HOLD;return;
    }
    if(c->pending_cycle!=cycle || !enqueue) { (void)fail(c,CL_STATE);return; }
    c->enqueue_mask=0;c->tx_mask=0;
    for(i=0;i<6;i++) {
        const uint8_t *p=c->pending+13*i;
        if(!(c->selected_mask&(1u<<i))) continue;
        if(enqueue(user,p[0],r32(p+1),p+5)!=0) { (void)fail(c,CL_CAN_QUEUE);return; }
        c->enqueue_mask|=(uint16_t)(1u<<i);
    }
    memcpy(c->active,c->pending,78);c->has_active=1;c->parts_mask=0;
    /* Only complete enqueue success refreshes the dispatch-age watchdog.
       CAN TX evidence remains separate; queue failure above cannot feed it. */
    c->last_dispatch_us=now;c->dispatched=c->pending_seq;c->state=CL_ACTIVE;
}
void cl_note_tx(cl_context *c,uint32_t seq,uint8_t entry) {
    if(c->state!=CL_FAULT && c->has_active && seq==c->dispatched && entry<6)
        c->tx_mask|=(uint16_t)(1u<<entry);
}
void cl_response(const cl_context *c,uint8_t out[CL_FRAME_SIZE],uint32_t now) {
    cl_frame f;unsigned i;uint32_t age=0;
    memset(&f,0,sizeof(f));f.op=0x80u|CL_STATUS;f.board=c->board;f.flags=c->wire_flags;
    f.session=c->session;f.seq=c->request_seq;f.cycle=c->next_cycle;
    f.apply_us=c->last_rx_us;f.deadline_us=now;f.digest=c->digest;f.length=52;
    w64(f.payload,c->boot);f.payload[8]=c->state;f.payload[9]=c->fault;
    w16(f.payload+10,(c->wire_flags==CL_LIVE?4u:CL_CAP_SHADOW_ONLY)|CL_CAP_FRAGMENTED);
    w32(f.payload+12,c->received);w32(f.payload+16,c->prepared);
    w32(f.payload+20,c->committed);w32(f.payload+24,c->dispatched);
    w32(f.payload+28,c->next_cycle);w32(f.payload+32,c->next_tick);
    w32(f.payload+36,c->rejected);w32(f.payload+40,c->missed);
    w16(f.payload+44,c->enqueue_mask);w16(f.payload+46,c->tx_mask);
    for(i=0;i<6;i++) if(now-c->feedback_us[i]>age) age=now-c->feedback_us[i];
    if(c->feedback_mask!=63u) age=0xffffffffu;
    w32(f.payload+48,age);cl_encode(out,&f);
}
