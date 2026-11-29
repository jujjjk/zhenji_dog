/* Real unloaded-bench adapter. No automatic enable, no invented GPIO interlock.
   RM0433: DMA2 can access SRAM3 0x30040000; DTCM cannot be used for SPI DMA. */
#include "closed_loop_live.h"
#if CL_LIVE_BENCH
#include "closed_loop.h"
#ifdef CL_HOST_TEST
#include "live_hal_test.h"
#else
#include "main.h"
#include "spi.h"
#include "fdcan.h"
#endif
#include <string.h>
#include <math.h>

#define SYNC 8u
#define ARM 9u
#define CONFIG 10u
#define MOTOR 11u
#define DIAG 12u
#define PARAM 13u
#define ESTOP 14u
#define REPORTS 15u
#define REPHASE 16u
#define LIVE_CAPS 0x007eu /* + guarded commissioning and fixed armed epoch */
typedef struct {
    uint8_t valid,fault,mode,id;
    uint32_t stamp,count,enqueue,tx,action_seq,param_stamp,param_value;
    uint16_t param_index;
    float q,v,t,temp;
} motor_sample;
typedef struct { uint8_t rx[2][96],tx[2][96]; } dma_buffers;
/* Reserve SRAM3 first 1 KiB outside the project's DTCM/AXI linker regions.
   Do not allocate ZI here: startup clears ZI before the SRAM3 clock is enabled. */
#ifdef CL_HOST_TEST
static dma_buffers buffers; /* Host tests never touch a device/address. */
#else
#define buffers (*(dma_buffers *)0x30040000u)
#endif
static cl_context core;
static volatile motor_sample motors[6];
static DMA_HandleTypeDef dma_rx,dma_tx;
static volatile uint8_t complete,spi_error,started,abort_done,active,tick_event;
static volatile uint32_t rx_time,timer_time;
static uint8_t bank,recovering,stop_pending;
static uint32_t recovery_at,partial_at,last_remaining=96,sync_at,sync_count,sync_error;
static uint32_t prepared_at,committed_at,scheduled_at,dispatch_at,spi_errors,watchdogs;
static volatile uint32_t drops;
static uint32_t arm_at,stop_at,stop_started,tx_pending_at;
static uint16_t armed,stop_mask,tx_pending,configured;
static uint32_t tx_sequence[6],config_at[6];
static uint8_t config_stage[6];

static uint32_t us(void) { return TIM2->CNT; }
static uint32_t get32(const uint8_t *p) { return p[0]|((uint32_t)p[1]<<8)|((uint32_t)p[2]<<16)|((uint32_t)p[3]<<24); }
static void put32(uint8_t *p,uint32_t x) { p[0]=(uint8_t)x;p[1]=(uint8_t)(x>>8);p[2]=(uint8_t)(x>>16);p[3]=(uint8_t)(x>>24); }
static void put16(uint8_t *p,uint16_t x) { p[0]=(uint8_t)x;p[1]=(uint8_t)(x>>8); }
static uint8_t id_at(unsigned i) { return (uint8_t)((core.board==0xa1?0x11:0x31)+(i/3)*16+i%3); }
static FDCAN_HandleTypeDef *can_at(unsigned port) { return port==1?&hfdcan1:&hfdcan2; }
static void latch(uint8_t fault) {
    if(core.state!=CL_FAULT) {
        cl_fault(&core,fault);core.state=CL_FAULT;core.fault=fault;
        if(fault==CL_WATCHDOG) watchdogs++;
    }
    stop_pending=1;
}
static motor_sample sample_at(unsigned i) {
    motor_sample s;uint32_t mask=__get_PRIMASK();__disable_irq();
    s=motors[i];__set_PRIMASK(mask);return s;
}
static void set_epoch(uint32_t tick) {
    uint32_t mask=__get_PRIMASK();__disable_irq();
    core.next_tick=tick;core.next_cycle=1;TIM2->CCR1=tick;
    TIM2->SR=~TIM_SR_CC1IF;tick_event=0;__set_PRIMASK(mask);
}

static uint64_t boot_nonce(void) {
    uint32_t start,a,b;
    /* Enable independent 48 MHz RNG clock and retain clock/seed error checking. */
    __HAL_RCC_HSI48_ENABLE();start=HAL_GetTick();
    while(!__HAL_RCC_GET_FLAG(RCC_FLAG_HSI48RDY)) if(HAL_GetTick()-start>20) return 0;
    __HAL_RCC_RNG_CONFIG(RCC_RNGCLKSOURCE_HSI48);__HAL_RCC_RNG_CLK_ENABLE();
    RNG->CR=RNG_CR_RNGEN;start=HAL_GetTick();
    while(!(RNG->SR&RNG_SR_DRDY)) if(HAL_GetTick()-start>20) return 0;
    if(RNG->SR&(RNG_SR_CECS|RNG_SR_SECS)) return 0;
    a=RNG->DR;start=HAL_GetTick();
    while(!(RNG->SR&RNG_SR_DRDY)) if(HAL_GetTick()-start>20) return 0;
    if(RNG->SR&(RNG_SR_CECS|RNG_SR_SECS)) return 0;
    b=RNG->DR;if(a==b) return 0;
    return ((uint64_t)a<<32)|b; /* Random reboot identity; never replace by a constant. */
}
static int send_can(unsigned port,uint32_t id,const uint8_t *data,uint8_t marker) {
    FDCAN_TxHeaderTypeDef h;
    memset(&h,0,sizeof(h));h.Identifier=id;h.IdType=FDCAN_EXTENDED_ID;
    h.TxFrameType=FDCAN_DATA_FRAME;h.DataLength=FDCAN_DLC_BYTES_8;
    h.ErrorStateIndicator=FDCAN_ESI_ACTIVE;h.BitRateSwitch=FDCAN_BRS_OFF;
    h.FDFormat=FDCAN_CLASSIC_CAN;h.TxEventFifoControl=marker?FDCAN_STORE_TX_EVENTS:FDCAN_NO_TX_EVENTS;
    h.MessageMarker=marker;
    return HAL_FDCAN_AddMessageToTxFifoQ(can_at(port),&h,(uint8_t *)data)==HAL_OK?0:1;
}
static int command(unsigned i,uint8_t op,uint16_t index,uint32_t value) {
    uint8_t data[8]={0};
    if(op==0x11 || op==0x12) { put16(data,index);put32(data+4,value); }
    if(op==0x18) { unsigned j;for(j=0;j<6;j++) data[j]=(uint8_t)(j+1);data[6]=1; }
    return send_can(i/3+1,((uint32_t)op<<24)|(0xfdu<<8)|id_at(i),data,0);
}
static int enqueue(void *unused,uint8_t port,uint32_t id,const uint8_t *data) {
    unsigned i;uint8_t motor=(uint8_t)id;(void)unused;
    for(i=0;i<6 && id_at(i)!=motor;i++) {}
    if(i==6 || !(armed&(1u<<i)) || tx_pending&(1u<<i)) return 1;
    if(!core.has_active) {
        uint8_t neutral[8];memcpy(neutral,data,8);memset(neutral+4,0,4);
        /* Only at the scheduled tick: neutral target, enable, guarded target.
           No Type 1 or enable command is emitted while receiving PREPARE/ARM. */
        if(send_can(port,id,neutral,0) || command(i,3,0,0)) return 1;
    }
    tx_sequence[i]=core.pending_seq;motors[i].enqueue=us();motors[i].tx=0;
    if(send_can(port,id,data,(uint8_t)(i+1))) return 1;
    tx_pending|=(uint16_t)(1u<<i);tx_pending_at=us();return 0;
}
static void drain_tx(void) {
    unsigned port,n;FDCAN_TxEventFifoTypeDef e;
    for(port=1;port<=2;port++) {
        FDCAN_HandleTypeDef *h=can_at(port);
        if(h->Instance->TXEFS&FDCAN_TXEFS_TEFL) { latch(CL_CAN_QUEUE);continue; }
        for(n=0;n<16 && (h->Instance->TXEFS&FDCAN_TXEFS_EFFL);n++) {
            unsigned i;uint32_t now;uint16_t ctr;
            if(HAL_FDCAN_GetTxEvent(h,&e)!=HAL_OK) { latch(CL_CAN_QUEUE);break; }
            if(core.state==CL_FAULT) continue; /* cancelled/old events cannot revive an action */
            i=e.MessageMarker-1u;
            if(i>=6 || i/3+1!=port || !(tx_pending&(1u<<i)) || (uint8_t)e.Identifier!=id_at(i)) {
                latch(CL_CAN_QUEUE);continue;
            }
            ctr=HAL_FDCAN_GetTimestampCounter(h);now=us();
            /* Timestamp unit is CAN bit-time: verified configuration 1 Mbit/s. */
            motors[i].tx=now-(uint16_t)(ctr-e.TxTimestamp);
            motors[i].action_seq=tx_sequence[i];
            cl_note_tx(&core,tx_sequence[i],(uint8_t)i);tx_pending&=(uint16_t)~(1u<<i);
        }
    }
}
void cl_live_rx(uint8_t port,uint32_t id,const uint8_t data[8]) {
    unsigned i;uint8_t motor=(uint8_t)(id>>8),op=(uint8_t)((id>>24)&31);uint32_t now;
    if(!started || (uint8_t)id!=0xfd) return;
    now=us();for(i=0;i<6 && id_at(i)!=motor;i++) {}
    if(i>=6 || i/3+1!=port) return;
    if(op==0x11) {
        motors[i].param_index=(uint16_t)(data[0]|data[1]<<8);
        motors[i].param_value=get32(data+4);motors[i].param_stamp=now;return;
    }
    if(op==0x15) { motors[i].fault=0xff;motors[i].valid=0;return; }
    if(op!=2 && op!=0x18) return;
    if(motors[i].count && now-motors[i].stamp>30000u) drops++;
    motors[i].q=(data[0]*256u+data[1])*25.14f/65535.f-12.57f;
    motors[i].v=(data[2]*256u+data[3])*88.f/65535.f-44.f;
    motors[i].t=(data[4]*256u+data[5])*34.f/65535.f-17.f;
    motors[i].temp=(data[6]*256u+data[7])/10.f;
    motors[i].mode=(uint8_t)((id>>22)&3);motors[i].fault=(uint8_t)((id>>16)&63);
    motors[i].stamp=now;motors[i].count++;motors[i].valid=(uint8_t)!motors[i].fault;
}
static void dma_init(void) {
    MPU_Region_InitTypeDef m;unsigned k;
    __HAL_RCC_D2SRAM3_CLK_ENABLE();__HAL_RCC_DMA2_CLK_ENABLE();
    memset(&m,0,sizeof(m));m.Enable=MPU_REGION_ENABLE;m.Number=MPU_REGION_NUMBER1;
    m.BaseAddress=0x30040000;m.Size=MPU_REGION_SIZE_1KB;m.TypeExtField=MPU_TEX_LEVEL1;
    m.AccessPermission=MPU_REGION_FULL_ACCESS;m.DisableExec=MPU_INSTRUCTION_ACCESS_DISABLE;
    m.IsShareable=MPU_ACCESS_SHAREABLE;m.IsCacheable=MPU_ACCESS_NOT_CACHEABLE;
    m.IsBufferable=MPU_ACCESS_NOT_BUFFERABLE;
    HAL_MPU_Disable();HAL_MPU_ConfigRegion(&m);HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);
    __DSB();__ISB();memset(&buffers,0,sizeof(buffers));
    for(k=0;k<2;k++) {
        DMA_HandleTypeDef *d=k?&dma_tx:&dma_rx;
        d->Instance=k?DMA2_Stream1:DMA2_Stream0;d->Init.Request=k?DMA_REQUEST_SPI1_TX:DMA_REQUEST_SPI1_RX;
        d->Init.Direction=k?DMA_MEMORY_TO_PERIPH:DMA_PERIPH_TO_MEMORY;
        d->Init.PeriphInc=DMA_PINC_DISABLE;d->Init.MemInc=DMA_MINC_ENABLE;
        d->Init.PeriphDataAlignment=DMA_PDATAALIGN_BYTE;d->Init.MemDataAlignment=DMA_MDATAALIGN_BYTE;
        d->Init.Mode=DMA_NORMAL;d->Init.Priority=DMA_PRIORITY_VERY_HIGH;d->Init.FIFOMode=DMA_FIFOMODE_DISABLE;
        if(HAL_DMA_Init(d)!=HAL_OK) Error_Handler();
    }
    __HAL_LINKDMA(&hspi1,hdmarx,dma_rx);__HAL_LINKDMA(&hspi1,hdmatx,dma_tx);
    HAL_NVIC_SetPriority(DMA2_Stream0_IRQn,3,0);HAL_NVIC_EnableIRQ(DMA2_Stream0_IRQn);
    HAL_NVIC_SetPriority(DMA2_Stream1_IRQn,3,0);HAL_NVIC_EnableIRQ(DMA2_Stream1_IRQn);
    HAL_NVIC_SetPriority(SPI1_IRQn,3,0);HAL_NVIC_EnableIRQ(SPI1_IRQn);
}
void DMA2_Stream0_IRQHandler(void) { HAL_DMA_IRQHandler(&dma_rx); }
void DMA2_Stream1_IRQHandler(void) { HAL_DMA_IRQHandler(&dma_tx); }
void SPI1_IRQHandler(void) { HAL_SPI_IRQHandler(&hspi1); }
void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *h) { if(h==&hspi1) { rx_time=us();complete=1;active=0; } }
void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *h) { if(h==&hspi1) spi_error=1; }
void HAL_SPI_AbortCpltCallback(SPI_HandleTypeDef *h) { if(h==&hspi1) abort_done=1; }
void TIM2_IRQHandler(void) {
    uint32_t now,late;if(!(TIM2->SR&TIM_SR_CC1IF)) return;
    TIM2->SR=~TIM_SR_CC1IF;now=us();timer_time=now;tick_event=1;late=now-TIM2->CCR1;
    TIM2->CCR1+=(late/20000u+1u)*20000u;
}
void cl_live_start(uint8_t board) {
    uint32_t hz=HAL_RCC_GetPCLK1Freq();uint64_t boot;unsigned p;
    if(RCC->CFGR&RCC_CFGR_TIMPRE) Error_Handler();
    if(RCC->D2CFGR&RCC_D2CFGR_D2PPRE1_2) hz*=2;
    if(hz%1000000u) Error_Handler();
    __HAL_RCC_TIM2_CLK_ENABLE();TIM2->CR1=0;TIM2->PSC=hz/1000000u-1;
    TIM2->ARR=0xffffffff;TIM2->EGR=TIM_EGR_UG;TIM2->CNT=0;TIM2->CCR1=20000;
    TIM2->SR=0;TIM2->DIER=TIM_DIER_CC1IE;TIM2->CR1=TIM_CR1_CEN;
    HAL_NVIC_SetPriority(TIM2_IRQn,2,0);HAL_NVIC_EnableIRQ(TIM2_IRQn);
    boot=boot_nonce();cl_init(&core,board,boot);cl_live_mode(&core);
    dma_init();for(p=0;p<6;p++) motors[p].id=id_at(p);
    cl_response(&core,buffers.tx[0],us());started=1;
}
void cl_live_can_init(void) {
    unsigned p;
    for(p=1;p<=2;p++) {
        if(HAL_FDCAN_ConfigTimestampCounter(can_at(p),FDCAN_TIMESTAMP_PRESC_1)!=HAL_OK ||
           HAL_FDCAN_EnableTimestampCounter(can_at(p),FDCAN_TIMESTAMP_INTERNAL)!=HAL_OK) Error_Handler();
    }
}
static void make_reply(const cl_frame *request,uint8_t *out,uint32_t now) {
    cl_frame f;motor_sample s;uint32_t primask;unsigned i=request->part;
    cl_response(&core,out,now);cl_decode(&f,out,96);f.seq=request->seq;
    f.apply_us=rx_time;f.deadline_us=now;
    if(request->op==MOTOR && i<6) {
        primask=__get_PRIMASK();__disable_irq();s=motors[i];__set_PRIMASK(primask);
        memset(f.payload,0,52);f.op=0x80|MOTOR;f.part=(uint8_t)i;f.parts=6;
        f.payload[0]=s.id;f.payload[1]=(uint8_t)(s.valid && now-s.stamp<=60000);
        f.payload[2]=s.fault;f.payload[3]=s.mode;put32(f.payload+4,s.count);put32(f.payload+8,s.stamp);
        memcpy(f.payload+12,&s.q,4);memcpy(f.payload+16,&s.v,4);memcpy(f.payload+20,&s.t,4);memcpy(f.payload+24,&s.temp,4);
        put32(f.payload+28,s.enqueue);put32(f.payload+32,s.tx);put32(f.payload+36,s.action_seq);
        put32(f.payload+40,s.param_stamp);put32(f.payload+44,s.param_value);put16(f.payload+48,s.param_index);
        put16(f.payload+50,(uint16_t)((configured>>i)&1));
    } else if(request->op==DIAG) {
        f.op=0x80|DIAG;memset(f.payload,0,52);
        put32(f.payload,prepared_at);put32(f.payload+4,committed_at);put32(f.payload+8,scheduled_at);
        put32(f.payload+12,dispatch_at);put32(f.payload+16,timer_time);put32(f.payload+20,watchdogs);
        put32(f.payload+24,drops);put32(f.payload+28,spi_errors);put16(f.payload+32,armed);
        put16(f.payload+34,stop_mask);put32(f.payload+36,sync_error);put32(f.payload+40,sync_count);
        put32(f.payload+44,core.clock_locked);put32(f.payload+48,core.missed);
    } else put16(f.payload+10,LIVE_CAPS);
    cl_encode(out,&f);
}
static int special(const cl_frame *f,uint32_t now) {
    unsigned i;uint32_t value;float centers[6];motor_sample s;
    if(f->flags!=CL_LIVE || f->board!=core.board) return CL_BAD_FRAME;
    if(f->op==ESTOP) { if(f->length) return CL_BAD_FRAME;latch(CL_NO_OUTPUT);return CL_OK; }
    if(f->op==MOTOR || f->op==DIAG) return (f->length || f->part>=6)?CL_BAD_FRAME:CL_OK;
    if(f->op==SYNC) {
        uint64_t boot;if(f->length!=12) return CL_BAD_FRAME;memcpy(&boot,f->payload,8);
        value=get32(f->payload+8);
        if(boot!=core.boot || !boot || value>220 || (int32_t)(now-f->apply_us)<-250 ||
           (int32_t)(now-f->apply_us)>250) { sync_count=0;return CL_CLOCK; }
        sync_error=value;sync_at=now;if(sync_count<1000000) sync_count++;return CL_OK;
    }
    if(f->op==REPORTS) {
        if(core.session || armed || f->length) return CL_STATE;
        for(i=0;i<6;i++) if(command(i,0x18,0,0)) return CL_CAN_QUEUE;
        return CL_OK;
    }
    if(!core.session || f->session!=core.session || core.state==CL_FAULT) return CL_SESSION;
    if(f->op==REPHASE) {
        if(f->length || (int32_t)(f->apply_us-now)<6000 || f->apply_us-now>200000) return CL_STATE;
        if(core.live_armed) {
            int32_t adjustment=(int32_t)(f->apply_us-core.next_tick);uint32_t irq;
            /* Discipline only the NEXT unprepared tick after complete CAN TX.
               At most 50 us correction per 20 ms; never move a committed action. */
            if(core.state!=CL_ACTIVE || f->cycle!=core.next_cycle || tx_pending ||
               core.tx_mask!=core.selected_mask || adjustment < -50 || adjustment > 50) return CL_CLOCK;
            irq=__get_PRIMASK();__disable_irq();core.next_tick=f->apply_us;
            TIM2->CCR1=f->apply_us;TIM2->SR=~TIM_SR_CC1IF;tick_event=0;__set_PRIMASK(irq);return CL_OK;
        }
        if(armed) return CL_STATE;
        set_epoch(f->apply_us);return CL_OK;
    }
    if(f->op==CONFIG || f->op==PARAM) {
        if(armed || f->length!=8 || f->payload[0]>=6) return CL_STATE;
        i=f->payload[0];value=get32(f->payload+4);s=sample_at(i);
        if(f->op==PARAM) return command(i,0x11,(uint16_t)(f->payload[2]|f->payload[3]<<8),0)?CL_CAN_QUEUE:CL_OK;
        /* Fixed bench cap only: stop, motion mode, 0.5 Nm, 100 ms device watchdog.
           Each separate write/read is bounded and must be explicitly requested. */
        if(f->payload[1]==0) { configured&=(uint16_t)~(1u<<i);config_stage[i]=0;return command(i,4,0,0)?CL_CAN_QUEUE:CL_OK; }
        if(!s.valid || s.mode!=0 || now-s.stamp>60000) return CL_HEALTH;
        if(f->payload[1]==1) { config_stage[i]=3;config_at[i]=now;return command(i,0x12,0x7005,0)?CL_CAN_QUEUE:CL_OK; }
        if(f->payload[1]==2) {
            if(config_stage[i]!=3 || s.param_index!=0x7005 || (int32_t)(s.param_stamp-config_at[i])<0 ||
               (s.param_value&255u)!=0) return CL_COMMAND;
            config_stage[i]=1;config_at[i]=now;return command(i,0x12,0x700b,0x3f000000)?CL_CAN_QUEUE:CL_OK;
        }
        if(f->payload[1]==3) {
            if(config_stage[i]!=1 || s.param_index!=0x700b || (int32_t)(s.param_stamp-config_at[i])<0 ||
               s.param_value!=0x3f000000) return CL_COMMAND;
            config_stage[i]=2;config_at[i]=now;return command(i,0x12,0x7028,2000)?CL_CAN_QUEUE:CL_OK;
        }
        if(f->payload[1]==4) {
            if(config_stage[i]!=2 || s.param_index!=0x7028 || (int32_t)(s.param_stamp-config_at[i])<0 ||
               s.param_value!=2000) return CL_COMMAND;
            configured|=(uint16_t)(1u<<i);return CL_OK;
        }
        return CL_BAD_FRAME;
    }
    if(f->op==ARM) {
        uint16_t mask;
        if(f->length!=4 || f->payload[2]!=0xa5 || f->payload[3]!=0x5a || !core.clock_locked || core.live_armed) return CL_NO_OUTPUT;
        mask=(uint16_t)(f->payload[0]|f->payload[1]<<8);
        if(mask>63 || (mask&configured)!=mask || core.feedback_mask!=63 || core.bus_off ||
           (int32_t)(core.next_tick-now)<10000) return CL_HEALTH;
        for(i=0;i<6;i++) { s=sample_at(i);centers[i]=s.q;if(mask&(1u<<i)) {
            if(s.mode!=0 || now-s.stamp>30000 || fabsf(s.v)>.1f) return CL_HEALTH;
        }}
        if(cl_live_arm(&core,mask,centers)) return CL_STATE;
        armed=mask;arm_at=now;stop_mask=0;
        return CL_OK;
    }
    return CL_BAD_FRAME;
}
static void service_stop(uint32_t now) {
    unsigned i;motor_sample s;if(!stop_pending) return;
    if(!stop_at) {
        stop_at=stop_started=now;stop_mask=0;
        (void)HAL_FDCAN_AbortTxRequest(&hfdcan1,0xffffu);(void)HAL_FDCAN_AbortTxRequest(&hfdcan2,0xffffu);
        tx_pending=0;
    }
    /* Up to six nonblocking stop requests per 2 ms; no automatic clear-error. */
    if(now-stop_at>=2000u) {
        stop_at=now;
        for(i=0;i<6;i++) if(armed&(1u<<i)) {
            if(!command(i,4,0,0)) stop_mask|=(uint16_t)(1u<<i);
        }
    }
    for(i=0;i<6;i++) if(armed&(1u<<i)) {
        s=sample_at(i);
        if(!(stop_mask&(1u<<i)) || !s.valid || s.mode!=0 || now-s.stamp>30000 ||
           (int32_t)(s.stamp-stop_started)<=0) return;
    }
    /* Stopped feedback, not enqueue, ends retries. A broken CAN bus stays latched. */
    armed=0;core.live_armed=0;stop_pending=0;stop_at=0;configured=0;
}
void cl_live_poll(void) {
    unsigned i;uint16_t mask=0;uint32_t stamps[6],now,primask,previous;
    uint8_t off=0,event;FDCAN_ProtocolStatusTypeDef ps;
    primask=__get_PRIMASK();__disable_irq();
    for(i=0;i<6;i++) { stamps[i]=motors[i].stamp;if(motors[i].valid) mask|=(uint16_t)(1u<<i); }
    __set_PRIMASK(primask);now=us();
    if(HAL_FDCAN_GetProtocolStatus(&hfdcan1,&ps)!=HAL_OK || ps.BusOff) off|=1;
    if(HAL_FDCAN_GetProtocolStatus(&hfdcan2,&ps)!=HAL_OK || ps.BusOff) off|=2;
    cl_health(&core,mask,stamps,off,(uint8_t)(sync_count>=4 && now-sync_at<100000));
    drain_tx();previous=core.dispatched;
    if(tx_pending && now-tx_pending_at>5000) latch(CL_CAN_QUEUE);
    for(i=0;i<6;i++) if(armed&(1u<<i)) {
        if(fabsf(motors[i].q-core.center[i])>.16f || fabsf(motors[i].v)>.5f ||
           (core.has_active && now-arm_at>80000 && motors[i].mode!=2)) latch(CL_HEALTH);
    }
    if(core.live_armed && !core.has_active && now-arm_at>100000) latch(CL_WATCHDOG);
    primask=__get_PRIMASK();__disable_irq();event=tick_event;tick_event=0;__set_PRIMASK(primask);
    now=us(); /* dispatch/lateness timestamp excludes time already spent draining CAN */
    /* Health/deadlines are checked continuously; dispatch is released by TIM2. */
    if((int32_t)(now-core.next_tick)<0 || event) cl_tick(&core,now,enqueue,0);
    if(core.dispatched!=previous) { dispatch_at=now;scheduled_at=core.apply_us; }
    if(core.state==CL_FAULT && !stop_pending && core.live_armed) {
        if(core.fault==CL_WATCHDOG) watchdogs++;
        stop_pending=1;
    }
    service_stop(now);
    if(active) {
        uint32_t left=__HAL_DMA_GET_COUNTER(&dma_rx);
        if(left!=last_remaining) { last_remaining=left;partial_at=now; }
        if(left!=96 && now-partial_at>2000) spi_error=1;
    }
    if(spi_error) {
        spi_error=0;spi_errors++;if(core.session) latch(CL_BAD_FRAME);
        abort_done=0;
        if(HAL_SPI_Abort_IT(&hspi1)!=HAL_OK) { latch(CL_BAD_FRAME);recovering=2; }
        else recovering=1;
        active=complete=0;recovery_at=us();
        sync_count=0;
    }
    if(recovering) { if(recovering==2 || !abort_done || us()-recovery_at<3000) return;recovering=0; }
    if(complete) {
        cl_frame f;int error;complete=0;__DMB();error=cl_decode(&f,buffers.rx[bank],96);
        if(!error) {
            core.request_seq=f.seq;core.last_rx_us=rx_time;
            if(f.op<=CL_DISARM) {
                if(f.op==CL_DISARM && (armed || stop_pending)) { latch(CL_NO_OUTPUT);error=CL_STATE; }
                else error=cl_receive(&core,buffers.rx[bank],96,rx_time);
            } else error=special(&f,rx_time);
            if(!error && f.op==CL_PREPARE && core.state==CL_PREPARED) prepared_at=us();
            if(!error && f.op==CL_COMMIT) committed_at=us();
            if(!error && f.op==CL_OPEN) set_epoch(core.next_tick);
        }
        if(error) { latch((uint8_t)error);if(error==CL_BAD_FRAME) spi_error=1; }
        bank^=1;
        if(error) {
            cl_frame reply;cl_response(&core,buffers.tx[bank],us());cl_decode(&reply,buffers.tx[bank],96);
            put16(reply.payload+10,LIVE_CAPS);cl_encode(buffers.tx[bank],&reply);
        }
        else make_reply(&f,buffers.tx[bank],us());
    }
    if(!active && !recovering) {
        memset(buffers.rx[bank],0,96);__DMB();last_remaining=96;partial_at=us();active=1;
        if(HAL_SPI_TransmitReceive_DMA(&hspi1,buffers.tx[bank],buffers.rx[bank],96)!=HAL_OK) spi_error=1;
    }
}
#endif
