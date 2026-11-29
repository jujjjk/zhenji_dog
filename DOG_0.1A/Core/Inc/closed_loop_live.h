#ifndef CLOSED_LOOP_LIVE_H
#define CLOSED_LOOP_LIVE_H
#include <stdint.h>
#ifndef CL_LIVE_BENCH
#define CL_LIVE_BENCH 0
#endif
#if CL_LIVE_BENCH
void cl_live_start(uint8_t board);
void cl_live_can_init(void);
void cl_live_poll(void);
void cl_live_rx(uint8_t port,uint32_t id,const uint8_t data[8]);
#endif
#endif
