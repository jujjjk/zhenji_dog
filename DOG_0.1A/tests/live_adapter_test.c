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
    memset(config_stage,0,sizeof(config_stage));memset(config_at,0,sizeof(config_at));
    memset(&buffers,0,sizeof(buffers));
    cl_init(&core,board,123);cl_live_mode(&core);started=1;
    armed=configured=tx_pending=stop_mask=0;sent_count=0;queue_fail=bus_off=0;
    stop_at=stop_started=sync_count=sync_at=watchdogs=spi_errors=0;
    active=complete=recovering=stop_pending=spi_error=abort_done=tick_event=bank=0;
    hspi1.hdmarx=&dma_rx;dma_rx.left=96;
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
    reset_board(0xa1);open_arm();latch(CL_WATCHDOG);service_stop(1000);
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
    assert(special(&f,1000)==0);
    f.payload[1]=3;assert(special(&f,1000)==CL_COMMAND); /* no torque readback */
    motors[0].param_index=0x700b;motors[0].param_stamp=1001;motors[0].param_value=0x3f000000;
    assert(special(&f,1002)==0);
    f.payload[1]=4;motors[0].param_index=0x7028;motors[0].param_stamp=1003;motors[0].param_value=2000;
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
    feedback(21000,2);bus_off=1;cl_live_poll();assert(core.state==CL_FAULT && stop_pending);
}
static void test_partial_crc_and_boot(void) {
    reset_board(0xb1);cl_live_poll();assert(active);
    TIM2->CNT=2000;dma_rx.left=40;cl_live_poll();
    TIM2->CNT=5001;cl_live_poll();assert(core.state==CL_DISARMED && spi_errors==1 && recovering==1);
    TIM2->CNT=9000;dma_rx.left=96;cl_live_poll();assert(active && !recovering);
    memset(buffers.rx[bank],0,96);complete=1;active=0;rx_time=9000;cl_live_poll();
    assert(core.state==CL_FAULT && core.fault==CL_BAD_FRAME && !sent_count);
}
int main(void) {
    test_stop_feedback();test_config_wrap_and_rephase();
    test_queue_tx_and_timer(0xa1);test_queue_tx_and_timer(0xb1);test_partial_crc_and_boot();
    puts("live adapter: stop freshness, configuration readback/wrap, guarded rephase, TIM2 dispatch, real adapter enqueue/TX, bus-off and SPI recovery passed (HAL double)");
    return 0;
}
