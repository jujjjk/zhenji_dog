#ifndef CLOSED_LOOP_PORT_H
#define CLOSED_LOOP_PORT_H
#include <stdint.h>
/* Experimental compile-time bench mode; legacy production mode is unchanged. */
#ifndef CL_SHADOW_BENCH
#define CL_SHADOW_BENCH 0
#endif
#if CL_SHADOW_BENCH
void cl_port_start(uint8_t board);
void cl_port_poll(void);
void cl_port_feedback(uint8_t slot, uint8_t fault);
/* Board integration MUST supply a reboot-unique nonce and measured clock health.
   Default hooks return zero, so OPEN or PREPARE fails closed. */
uint64_t cl_port_boot_nonce(void);
uint8_t cl_port_clock_locked(void);
#endif
#endif
