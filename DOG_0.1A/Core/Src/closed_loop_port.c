#include "closed_loop_port.h"
#if CL_SHADOW_BENCH
#include "closed_loop.h"
#include "main.h"
#include "spi.h"
#include "fdcan.h"
#include <string.h>

/* No DMA: byte IT and CPU-owned static buffers avoid unverified H7 DMA/cache
   placement. Software NSS framing and sustained SPI rates still need a scope. */
static cl_context context;
static uint8_t rx[CL_FRAME_SIZE], tx[CL_FRAME_SIZE];
static volatile uint8_t received, spi_error, abort_done, active, timer_due;
static volatile uint16_t valid;
static volatile uint32_t feedback_stamp[6];
static uint32_t armed_at;
static uint8_t aborting;
volatile uint32_t cl_timer_irq_count, cl_timer_irq_us, cl_shadow_enqueue_count;

__weak uint64_t cl_port_boot_nonce(void) { return 0; }
__weak uint8_t cl_port_clock_locked(void) { return 0; }

static int shadow_queue(void *unused,uint8_t port,uint32_t id,const uint8_t *data) {
    (void)unused;(void)port;(void)id;(void)data;
    cl_shadow_enqueue_count++;
    return 0; /* NO HAL_FDCAN_AddMessageToTxFifoQ or enable/stop commands here. */
}
static uint32_t micros(void) { return TIM2->CNT; }
void cl_port_start(uint8_t board) {
    uint32_t timer_hz=HAL_RCC_GetPCLK1Freq();
    /* This port validates the current TIMPRE=0 clock tree instead of guessing. */
    if(RCC->CFGR&RCC_CFGR_TIMPRE) { Error_Handler();return; }
    if(RCC->D2CFGR&RCC_D2CFGR_D2PPRE1_2) timer_hz*=2u;
    if(timer_hz%1000000u || timer_hz<1000000u) { Error_Handler();return; }
    __HAL_RCC_TIM2_CLK_ENABLE();
    TIM2->CR1=0;TIM2->PSC=timer_hz/1000000u-1u;TIM2->ARR=0xffffffffu;
    TIM2->EGR=TIM_EGR_UG;TIM2->CNT=0;TIM2->CCR1=CL_PERIOD_US;
    TIM2->SR=0;TIM2->DIER=TIM_DIER_CC1IE;TIM2->CR1=TIM_CR1_CEN;
    HAL_NVIC_SetPriority(TIM2_IRQn,2,0);HAL_NVIC_EnableIRQ(TIM2_IRQn);
    HAL_NVIC_SetPriority(SPI1_IRQn,3,0);HAL_NVIC_EnableIRQ(SPI1_IRQn);
    cl_init(&context,board,cl_port_boot_nonce());
    __disable_irq();valid=0;memset((void *)feedback_stamp,0,sizeof(feedback_stamp));__enable_irq();
    cl_response(&context,tx,micros());
    received=spi_error=abort_done=active=aborting=timer_due=0;
}
void TIM2_IRQHandler(void) {
    uint32_t now,late,slots;
    if(!(TIM2->SR&TIM_SR_CC1IF)) return;
    TIM2->SR=~TIM_SR_CC1IF;
    now=micros();cl_timer_irq_us=now;cl_timer_irq_count++;timer_due=1;
    late=now-TIM2->CCR1;slots=late/CL_PERIOD_US+1u;
    TIM2->CCR1+=slots*CL_PERIOD_US; /* No catch-up loop or CAN/SPI work in ISR. */
}
void SPI1_IRQHandler(void) { HAL_SPI_IRQHandler(&hspi1); }
void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *h) {
    if(h==&hspi1) { received=1;active=0; }
}
void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *h) {
    if(h==&hspi1) spi_error=1;
}
void HAL_SPI_AbortCpltCallback(SPI_HandleTypeDef *h) {
    if(h==&hspi1) { abort_done=1;active=0; }
}
void cl_port_feedback(uint8_t slot,uint8_t fault) {
    if(slot>=6) return;
    feedback_stamp[slot]=micros(); /* CAN parser arrival, not motor sample time. */
    if(fault) valid&=(uint16_t)~(1u<<slot);
    else valid|=(uint16_t)(1u<<slot);
}
void cl_port_poll(void) {
    uint32_t now,stamps[6],primask;uint16_t mask;unsigned i;
    uint8_t off=0;
    FDCAN_ProtocolStatusTypeDef ps;
    if(HAL_FDCAN_GetProtocolStatus(&hfdcan1,&ps)!=HAL_OK || ps.BusOff) off|=1;
    if(HAL_FDCAN_GetProtocolStatus(&hfdcan2,&ps)!=HAL_OK || ps.BusOff) off|=2;
    primask=__get_PRIMASK();__disable_irq();
    mask=valid;for(i=0;i<6;i++) stamps[i]=feedback_stamp[i];
    __set_PRIMASK(primask);
    /* Read after the RX snapshot: an ISR between an earlier time read and this
       snapshot could otherwise look like a timestamp from the uint32 future. */
    now=micros();
    cl_health(&context,mask,stamps,off,cl_port_clock_locked());
    /* Guards run independently of SPI traffic, including silence or truncation. */
    cl_tick(&context,now,shadow_queue,0);
    timer_due=0;
    if(spi_error || (active && now-armed_at>40000u)) {
        spi_error=0;
        (void)cl_receive(&context,rx,0,now); /* Latch framing/timeout fault. */
        if(!aborting) {
            aborting=1;
            if(HAL_SPI_Abort_IT(&hspi1)!=HAL_OK) { active=0;return; }
        }
    }
    if(aborting) {
        if(!abort_done) return; /* Main/guard remain live; never busy-wait. */
        aborting=0;abort_done=0;received=0;
    }
    if(received) {
        received=0;
        (void)cl_receive(&context,rx,CL_FRAME_SIZE,now);
        if(context.session && context.state!=CL_FAULT) {
            /* OPEN selects the future compare phase; subsequent ticks preserve it. */
            TIM2->CCR1=context.next_tick;
        }
    }
    if(!active) {
        cl_response(&context,tx,micros());
        memset(rx,0,sizeof(rx));armed_at=micros();active=1;
        if(HAL_SPI_TransmitReceive_IT(&hspi1,tx,rx,CL_FRAME_SIZE)!=HAL_OK) {
            active=0;spi_error=1;
        }
    }
}
#endif
