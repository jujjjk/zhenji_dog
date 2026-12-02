/* Minimal HAL double for executing the REAL live adapter on a host.
   This file is excluded from Keil targets and makes no hardware timing claim. */
#include <stdint.h>
#include <stdlib.h>
typedef struct { uint32_t CNT,CCR1,SR,CR1,PSC,ARR,EGR,DIER; } TestTimer;
typedef struct { uint32_t CFGR,D2CFGR; } TestRcc;
typedef struct { uint32_t CR,SR,DR; } TestRng;
typedef struct { uint32_t TXEFS; } TestCan;
static TestTimer test_timer;static TestRcc test_rcc;static TestRng test_rng;
#define TIM2 (&test_timer)
#define RCC (&test_rcc)
#define RNG (&test_rng)
typedef struct { TestCan *Instance; } FDCAN_HandleTypeDef;
typedef struct { uint32_t Identifier,IdType,TxFrameType,DataLength,ErrorStateIndicator,BitRateSwitch,FDFormat,TxEventFifoControl,MessageMarker; } FDCAN_TxHeaderTypeDef;
typedef struct { uint32_t Identifier,MessageMarker,TxTimestamp; } FDCAN_TxEventFifoTypeDef;
typedef struct { uint32_t BusOff; } FDCAN_ProtocolStatusTypeDef;
typedef struct { uint32_t Request,Direction,PeriphInc,MemInc,PeriphDataAlignment,MemDataAlignment,Mode,Priority,FIFOMode; } DmaInit;
typedef struct { int Instance;DmaInit Init;uint32_t left,State; } DMA_HandleTypeDef;
typedef struct { DMA_HandleTypeDef *hdmarx,*hdmatx;uint32_t State; } SPI_HandleTypeDef;
typedef struct { uint32_t Enable,Number,BaseAddress,Size,TypeExtField,AccessPermission,DisableExec,IsShareable,IsCacheable,IsBufferable; } MPU_Region_InitTypeDef;
static TestCan can_regs[2];
static FDCAN_HandleTypeDef hfdcan1={&can_regs[0]},hfdcan2={&can_regs[1]};
static SPI_HandleTypeDef hspi1;
#define HAL_OK 0
#define HAL_DMA_STATE_READY 1
#define HAL_DMA_STATE_BUSY 2
#define HAL_DMA_STATE_ERROR 4
#define HAL_SPI_STATE_READY 1
#define RCC_FLAG_HSI48RDY 1
#define RCC_RNGCLKSOURCE_HSI48 0
#define RNG_CR_RNGEN 1
#define RNG_SR_DRDY 1
#define RNG_SR_CECS 2
#define RNG_SR_SECS 4
#define RCC_CFGR_TIMPRE 1
#define RCC_D2CFGR_D2PPRE1_2 4
#define TIM_SR_CC1IF 2
#define TIM_EGR_UG 1
#define TIM_DIER_CC1IE 2
#define TIM_CR1_CEN 1
#define FDCAN_TXEFS_TEFL 0x1000000u
#define FDCAN_TXEFS_EFFL 0x3fu
#define FDCAN_EXTENDED_ID 1
#define FDCAN_DATA_FRAME 0
#define FDCAN_DLC_BYTES_8 8
#define FDCAN_ESI_ACTIVE 0
#define FDCAN_BRS_OFF 0
#define FDCAN_CLASSIC_CAN 0
#define FDCAN_STORE_TX_EVENTS 1
#define FDCAN_NO_TX_EVENTS 0
#define FDCAN_TIMESTAMP_PRESC_1 1
#define FDCAN_TIMESTAMP_INTERNAL 1
#define MPU_REGION_ENABLE 1
#define MPU_REGION_NUMBER1 1
#define MPU_REGION_SIZE_1KB 1024
#define MPU_TEX_LEVEL1 1
#define MPU_REGION_FULL_ACCESS 3
#define MPU_INSTRUCTION_ACCESS_DISABLE 1
#define MPU_ACCESS_SHAREABLE 1
#define MPU_ACCESS_NOT_CACHEABLE 0
#define MPU_ACCESS_NOT_BUFFERABLE 0
#define MPU_PRIVILEGED_DEFAULT 0
#define DMA2_Stream0 0
#define DMA2_Stream1 1
#define DMA_REQUEST_SPI1_TX 1
#define DMA_REQUEST_SPI1_RX 0
#define DMA_MEMORY_TO_PERIPH 1
#define DMA_PERIPH_TO_MEMORY 0
#define DMA_PINC_DISABLE 0
#define DMA_MINC_ENABLE 1
#define DMA_PDATAALIGN_BYTE 1
#define DMA_MDATAALIGN_BYTE 1
#define DMA_NORMAL 0
#define DMA_PRIORITY_VERY_HIGH 3
#define DMA_FIFOMODE_DISABLE 0
#define DMA2_Stream0_IRQn 0
#define DMA2_Stream1_IRQn 1
#define SPI1_IRQn 2
#define TIM2_IRQn 3
#define __HAL_RCC_HSI48_ENABLE() ((void)0)
#define __HAL_RCC_GET_FLAG(x) 1
#define __HAL_RCC_RNG_CONFIG(x) ((void)0)
#define __HAL_RCC_RNG_CLK_ENABLE() ((void)0)
#define __HAL_RCC_D2SRAM3_CLK_ENABLE() ((void)0)
#define __HAL_RCC_DMA2_CLK_ENABLE() ((void)0)
#define __HAL_RCC_TIM2_CLK_ENABLE() ((void)0)
#define __HAL_LINKDMA(h,field,d) ((h)->field=&(d))
#define __HAL_DMA_GET_COUNTER(d) ((d)->left)
#define __get_PRIMASK() 0u
#define __disable_irq() ((void)0)
#define __set_PRIMASK(x) ((void)(x))
#define __DSB() ((void)0)
#define __DMB() ((void)0)
#define __ISB() ((void)0)
#define HAL_MPU_Disable() ((void)0)
#define HAL_MPU_ConfigRegion(x) ((void)(x))
#define HAL_MPU_Enable(x) ((void)(x))
#define HAL_NVIC_SetPriority(a,b,c) ((void)0)
#define HAL_NVIC_EnableIRQ(a) ((void)0)
#define HAL_NVIC_DisableIRQ(a) ((void)0)
#define HAL_NVIC_ClearPendingIRQ(a) ((void)0)
static int HAL_DMA_Init(DMA_HandleTypeDef *d) { d->State=HAL_DMA_STATE_READY;return 0; }
static int HAL_DMA_Abort(DMA_HandleTypeDef *d) { if(d->State!=HAL_DMA_STATE_BUSY) return 1;d->State=HAL_DMA_STATE_READY;return 0; }
#define HAL_DMA_IRQHandler(x) ((void)(x))
#define HAL_SPI_IRQHandler(x) ((void)(x))
#define Error_Handler() abort()
static uint32_t HAL_GetTick(void) { static uint32_t t;return ++t; }
static uint32_t HAL_RCC_GetPCLK1Freq(void) { return 120000000; }
typedef struct { unsigned port;FDCAN_TxHeaderTypeDef h;uint8_t data[8]; } TestTx;
static TestTx sent[256];static unsigned sent_count;
static int queue_fail,bus_off;
static FDCAN_TxEventFifoTypeDef events[2][16];static unsigned events_at[2],events_end[2];
static int HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *h,FDCAN_TxHeaderTypeDef *tx,uint8_t *data) {
    unsigned p=h==&hfdcan1?0:1;if(queue_fail || sent_count>=256) return 1;
    sent[sent_count].port=p+1;sent[sent_count].h=*tx;
    for(unsigned j=0;j<8;j++) sent[sent_count].data[j]=data[j];
    sent_count++;
    if(tx->MessageMarker) {
        FDCAN_TxEventFifoTypeDef *e=&events[p][events_end[p]++];
        e->Identifier=tx->Identifier;e->MessageMarker=tx->MessageMarker;e->TxTimestamp=TIM2->CNT+10;
        h->Instance->TXEFS=events_end[p]-events_at[p];
    }
    return 0;
}
static int HAL_FDCAN_GetTxEvent(FDCAN_HandleTypeDef *h,FDCAN_TxEventFifoTypeDef *e) {
    unsigned p=h==&hfdcan1?0:1;*e=events[p][events_at[p]++];h->Instance->TXEFS=events_end[p]-events_at[p];return 0;
}
static uint16_t HAL_FDCAN_GetTimestampCounter(FDCAN_HandleTypeDef *h) { (void)h;return (uint16_t)TIM2->CNT; }
static int HAL_FDCAN_GetProtocolStatus(FDCAN_HandleTypeDef *h,FDCAN_ProtocolStatusTypeDef *s) { (void)h;s->BusOff=bus_off;return 0; }
static int HAL_FDCAN_ConfigTimestampCounter(FDCAN_HandleTypeDef *h,int v) { (void)h;(void)v;return 0; }
static int HAL_FDCAN_EnableTimestampCounter(FDCAN_HandleTypeDef *h,int v) { (void)h;(void)v;return 0; }
static int HAL_FDCAN_AbortTxRequest(FDCAN_HandleTypeDef *h,uint32_t m) { (void)h;(void)m;return 0; }
/* Worst case of the real HAL: once RXDMAEN is clear it no longer aborts the RX stream. */
static int HAL_SPI_Abort(SPI_HandleTypeDef *h) { h->State=HAL_SPI_STATE_READY;return 0; }
/* Like the real HAL, a stream that is not READY refuses the next transfer. */
static int HAL_SPI_TransmitReceive_DMA(SPI_HandleTypeDef *h,uint8_t *tx,uint8_t *rx,unsigned n) {
    (void)tx;(void)rx;(void)n;
    return h->hdmarx->State!=HAL_DMA_STATE_READY || h->hdmatx->State!=HAL_DMA_STATE_READY;
}
