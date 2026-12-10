/* Runs the actual firmware adapter against a host HAL double. No physical I/O. */
#define CL_HOST_TEST 1
#define CL_LIVE_BENCH 1
#include "../Core/Src/closed_loop_live.c"
#include <assert.h>
#include <stdio.h>

static void reset_board(uint8_t board) {
    memset(&test_timer,0,sizeof(test_timer));memset(&core,0,sizeof(core));
    memset((void *)motors,0,sizeof(motors));memset(can_regs,0,sizeof(can_regs));
    memset(events_at,0,sizeof(events_at));memset(events_end,0,sizeof(events_end));
    memset(config_stage,0,sizeof(config_stage));memset(config_at,0,sizeof(config_at));memset(config_torque,0,sizeof(config_torque));
    memset(&buffers,0,sizeof(buffers));
    cl_init(&core,board,123);cl_live_mode(&core);started=1;
    web_enabled=hold_mask=hold_unavailable=0;hold_started=0;hold_at=web_seen=hold_enqueue_failures=0;
    memset(run_mode,0,sizeof(run_mode));memset(target_valid,0,sizeof(target_valid));
    armed=configured=tx_pending=stop_mask=0;sent_count=0;queue_fail=bus_off=0;
    stop_at=stop_started=sync_count=sync_at=watchdogs=spi_errors=0;
    active=complete=recovering=stop_pending=spi_error=tick_event=bank=0;
    hspi1.hdmarx=&dma_rx;hspi1.hdmatx=&dma_tx;dma_rx.left=96;
    hspi1.State=HAL_SPI_STATE_READY;dma_rx.State=dma_tx.State=HAL_DMA_STATE_READY;
    for(unsigned i=0;i<6;i++) {
        motors[i].id=id_at(i);motors[i].valid=1;motors[i].stamp=1000;motors[i].count=1;
    }
    TIM2->CNT=1000;
}
static void open_arm(void) {
    uint8_t wire[96];cl_frame f;float centers[6]={0};memset(&f,0,sizeof(f));
    f.op=CL_OPEN;f.board=core.board;f.flags=CL_LIVE;f.session=1;f.cycle=1;f.apply_us=20000;f.length=8;f.payload[0]=123;
    cl_encode(wire,&f);assert(cl_receive(&core,wire,96,1000)==0);
    assert(cl_live_arm(&core,1,centers)==0);armed=1;arm_at=1000;sync_count=4;sync_at=1000;
}
static void feedback(uint32_t stamp,uint8_t mode) {
    TIM2->CNT=stamp;for(unsigned i=0;i<6;i++) {
        uint8_t d[8]={0x80,0,0x80,0,0x80,0,0,250};
        cl_live_rx(i/3+1,(2u<<24)|((uint32_t)mode<<22)|((uint32_t)id_at(i)<<8)|0xfd,d);
    }
}
static void test_stop_feedback(void) {
    reset_board(0xa1);open_arm();latch(CL_WATCHDOG);assert(!stop_pending);stop_pending=1;service_stop(1000);
    assert(armed==1 && watchdogs==1);
    service_stop(3000);assert(armed==1 && stop_mask==1); /* old Reset feedback is NOT a stop ACK */
    feedback(4000,0);service_stop(4000);assert(!armed && !stop_pending && core.state==CL_FAULT);
    latch(CL_BAD_FRAME);assert(core.fault==CL_WATCHDOG && watchdogs==1); /* preserve first cause */
}
static void test_config_wrap_and_rephase(void) {
    cl_frame f;reset_board(0xa1);open_arm();armed=0;core.live_armed=0;
    memset(&f,0,sizeof(f));f.board=core.board;f.flags=CL_LIVE;f.session=1;f.op=CONFIG;f.length=8;
    f.payload[1]=2;assert(special(&f,1000)==CL_COMMAND); /* no mode readback */
    config_stage[0]=3;config_at[0]=0xfffffff0;motors[0].param_stamp=5;
    motors[0].param_index=0x7005;motors[0].param_value=0;
    assert(special(&f,1000)==0 && config_torque[0]==0x41880000u); /* default 17.0 Nm */
    f.payload[1]=3;assert(special(&f,1000)==CL_COMMAND); /* no torque readback */
    motors[0].param_index=0x700b;motors[0].param_stamp=1001;motors[0].param_value=0x41880000u;
    assert(special(&f,1002)==0);
    f.payload[1]=4;motors[0].param_index=0x7028;motors[0].param_stamp=1003;motors[0].param_value=0;
    assert(special(&f,1004)==0 && configured==1);
    core.live_armed=1;core.state=CL_ACTIVE;core.selected_mask=core.tx_mask=1;core.next_tick=20000;core.next_cycle=2;
    f.op=REPHASE;f.length=0;f.cycle=2;f.apply_us=20040;
    assert(special(&f,1000)==0 && core.next_tick==20040 && core.next_cycle==2);
    f.apply_us=20100;assert(special(&f,1000)==CL_CLOCK);
    core.state=CL_COMMITTED;f.apply_us=20040;assert(special(&f,1000)==CL_CLOCK);
}
static void test_queue_tx_and_timer(uint8_t board) {
    reset_board(board);open_arm();feedback(19000,0);
    core.state=CL_COMMITTED;core.pending_seq=1;core.pending_cycle=1;core.apply_us=20000;
    core.pending[0]=1;put32(core.pending+1,(1u<<24)|(32767u<<8)|id_at(0));
    core.pending[5]=0x80;core.pending[7]=0x80; /* q and v close to zero */
    TIM2->CNT=20000;TIM2->CCR1=20000;cl_live_poll();assert(!sent_count); /* IRQ releases execution */
    TIM2->SR=TIM_SR_CC1IF;TIM2_IRQHandler();cl_live_poll();
    assert(core.dispatched==1 && core.enqueue_mask==1 && !core.tx_mask && sent_count==3);
    assert((sent[0].h.Identifier>>24)==1 && (sent[1].h.Identifier>>24)==3);
    TIM2->CNT=20020;cl_live_poll();assert(core.tx_mask==1 && motors[0].action_seq==1 && motors[0].tx==20010);
    feedback(21000,2);bus_off=1;cl_live_poll();assert(core.state==CL_FAULT && hold_started && !stop_pending);
}
static void test_partial_crc_and_boot(void) {
    reset_board(0xb1);cl_live_poll();assert(active);
    TIM2->CNT=2000;dma_rx.left=40;cl_live_poll();
    TIM2->CNT=5001;cl_live_poll();assert(core.state==CL_DISARMED && spi_errors==1 && recovering==1);
    TIM2->CNT=9000;dma_rx.left=96;cl_live_poll();assert(active && !recovering);
    memset(buffers.rx[bank],0,96);complete=1;active=0;rx_time=9000;cl_live_poll();
    assert(core.state==CL_FAULT && core.fault==CL_BAD_FRAME && !sent_count);
}
static void test_leaked_rx_dma_recovers(void) {
    /* Hardware state after the HAL_SPI_Abort_IT race: RXDMAEN clear, RX stream BUSY. */
    reset_board(0xa1);dma_rx.State=HAL_DMA_STATE_BUSY;
    cl_live_poll();assert(spi_error);
    TIM2->CNT=2000;cl_live_poll();
    assert(spi_errors==1 && recovering==1 && !active && dma_rx.State==HAL_DMA_STATE_READY);
    TIM2->CNT=6000;cl_live_poll();assert(active && !recovering && !spi_error && spi_errors==1);
    reset_board(0xb1);dma_tx.State=HAL_DMA_STATE_ERROR;
    cl_live_poll();TIM2->CNT=2000;cl_live_poll();
    assert(recovering==1 && dma_tx.State==HAL_DMA_STATE_READY);
}
static void test_rx_fault_timestamp_and_debug_can(void) {
    uint8_t zero8[8]={0},fault8[8]={1,0,0,0,0,0,0,0},reply[96];
    cl_frame f,decoded;
    reset_board(0xa1);
    /* Type 21 (0x15) with fault==0 must not clear valid or latch fault=0xff. */
    cl_live_rx(2,(0x15u<<24)|(0x23u<<8)|0xfdu,zero8);
    assert(motors[5].valid==1 && motors[5].fault==0);
    cl_live_rx(2,(0x15u<<24)|(0x23u<<8)|0xfdu,fault8);
    assert(motors[5].valid==0 && motors[5].fault==0xff);
    /* make_reply samples us() atomically with motors[i], avoiding now<stamp underflow. */
    motors[5].valid=1;motors[5].fault=0;motors[5].count=2;motors[5].stamp=1007;TIM2->CNT=1007;
    memset(&f,0,sizeof(f));f.op=MOTOR;f.board=0xa1;f.flags=CL_LIVE;f.part=5;
    make_reply(&f,reply,1000);
    assert(cl_decode(&decoded,reply,96)==0 && decoded.payload[1]==1 && decoded.deadline_us==1007);
    /* Single-slot REPORTS (length==1). */
    sent_count=0;memset(&f,0,sizeof(f));f.op=REPORTS;f.board=0xa1;f.flags=CL_LIVE;f.length=1;f.payload[0]=5;
    assert(special(&f,1007)==CL_OK && sent_count==1 && (sent[0].h.Identifier&0xffu)==0x23u);
    /* DEBUG_CAN when DISARMED and no session: accepts valid board/port motor, rejects mismatch. */
    sent_count=0;memset(&f,0,sizeof(f));f.op=DEBUG_CAN;f.board=0xa1;f.flags=CL_LIVE;f.length=16;
    f.payload[0]=0xdb;f.payload[1]=0x5a;f.payload[2]=1;f.payload[3]=2;
    put32(f.payload+4,(3u<<24)|(0xfdu<<8)|0x23u);
    assert(special(&f,1007)==CL_OK && sent_count==2 && sent[1].h.Identifier==((3u<<24)|(0xfdu<<8)|0x23u));
    /* Wrong CAN port rejected without queueing. */
    f.payload[3]=1;assert(special(&f,1007)==CL_COMMAND && sent_count==2);
    /* In CL_FAULT, non-stop rejected, STOP (cmd==4) allowed. */
    core.state=CL_FAULT;f.payload[3]=2;
    assert(special(&f,1007)==CL_STATE && sent_count==2);
    put32(f.payload+4,(4u<<24)|(0xfdu<<8)|0x23u);
    assert(special(&f,1007)==CL_OK && sent_count==3);
    /* Refused once a closed-loop session is open. */
    core.state=CL_READY;core.session=99;
    put32(f.payload+4,(3u<<24)|(0xfdu<<8)|0x23u);
    assert(special(&f,1007)==CL_STATE && sent_count==3);
    /* CAN RX arriving slightly after SPI rx_time (stamp > rx_time) must not underflow to CL_HEALTH. */
    {
        uint32_t stamps[6]={1000,1000,1000,1000,1000,1005};
        /* CONFIG stage 1 with s.stamp == rx_time + 5 succeeds (no uint32 underflow). */
        motors[5].valid=1;motors[5].mode=0;motors[5].stamp=1005;
        memset(&f,0,sizeof(f));f.op=CONFIG;f.board=0xa1;f.flags=CL_LIVE;f.session=99;
        f.length=8;f.payload[0]=5;f.payload[1]=1;
        assert(special(&f,1000)==CL_OK);
        /* Armed cl_tick with feedback_us[5] == now + 5 must remain healthy (not fault 7). */
        core.state=CL_READY;core.live_armed=1;core.next_tick=50000;
        cl_health(&core,63,stamps,0,1);
        cl_tick(&core,1000,enqueue,0);
        assert(core.state==CL_READY && core.fault==0);
        /* Genuine stale feedback (>60 ms) still latches CL_HEALTH (7). */
        stamps[5]=1000-150001u;
        cl_health(&core,63,stamps,0,1);
        cl_tick(&core,1000,enqueue,0);
        assert(core.state==CL_FAULT && core.fault==CL_HEALTH);
    }
}
static void test_fault_holds_without_disable(uint8_t board) {
    cl_frame f;uint8_t held[8];unsigned n;
    reset_board(board);open_arm();feedback(1000,2);
    target_valid[0]=1;target_id[0]=(1u<<24)|(32767u<<8)|id_at(0);
    hold_data[0][4]=0x14;hold_data[0][5]=0x7a; /* nonzero user kp */
    hold_data[0][6]=0xff;hold_data[0][7]=0xff;
    latch(CL_WATCHDOG);service_hold(1000);
    assert(hold_mask==1 && armed==1 && !stop_pending && !hold_unavailable);
    memcpy(held,hold_data[0],8);
    motors[0].q=1.0f;motors[0].stamp=20000;
    service_hold(21000);assert(!memcmp(held,hold_data[0],8));
    for(n=0;n<sent_count;n++) assert((sent[n].h.Identifier>>24)==1);
    queue_fail=1;service_hold(41000);assert(hold_enqueue_failures==1 && armed==1);
    queue_fail=0;
    memset(&f,0,sizeof(f));f.op=ESTOP;f.flags=CL_LIVE;f.board=board;
    assert(special(&f,42000)==0 && stop_pending && !hold_mask);
    service_stop(42000);service_stop(44000);
    assert((sent[sent_count-1].h.Identifier>>24)==4);
    feedback(45000,0);service_stop(45000);assert(!armed);

    reset_board(board);web_enabled=1;run_mode[0]=1;web_seen=1000;
    feedback(102000,2);cl_live_poll();
    assert(core.state==CL_FAULT && hold_mask==1 && web_enabled==1 && !stop_pending);
    assert((sent[sent_count-1].h.Identifier>>24)==0x12);
    assert(sent[sent_count-1].data[0]==0x24 && get32(sent[sent_count-1].data+4)==0);
    f.op=WEB_HEARTBEAT;assert(special(&f,103000)==CL_STATE); /* cannot auto-resume */
    reset_board(board);web_enabled=1;target_valid[0]=0;motors[0].valid=0;
    latch(CL_BAD_FRAME);service_hold(1000);
    assert(hold_unavailable==1 && sent_count==0); /* invalid feedback cannot fabricate support target */
}
int main(void) {
    test_fault_holds_without_disable(0xa1);test_fault_holds_without_disable(0xb1);
    test_stop_feedback();test_config_wrap_and_rephase();
    test_queue_tx_and_timer(0xa1);test_queue_tx_and_timer(0xb1);test_partial_crc_and_boot();
    test_leaked_rx_dma_recovers();test_rx_fault_timestamp_and_debug_can();
    puts("live adapter: stop freshness, configuration readback/wrap, guarded rephase, TIM2 dispatch, real adapter enqueue/TX, bus-off, SPI recovery, leaked-DMA recovery, 0x15/timestamp/debug-CAN passed (HAL double)");
    return 0;
}
