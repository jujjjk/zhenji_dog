#ifndef CLOSED_LOOP_H
#define CLOSED_LOOP_H
/* Portable v2 transaction core. Physical output is supplied only by an adapter. */
#include <stdint.h>
#include <stddef.h>
#define CL_FRAME_SIZE 96u
#define CL_PAYLOAD_SIZE 52u
#define CL_PERIOD_US 20000u
/* Runtime fault thresholds tuned for non-RT Linux host (Jetson) + 50 Hz CAN. */
#define CL_WATCHDOG_PERIODS 4u
#define CL_WATCHDOG_GRACE_US 25000u
#define CL_DISPATCH_LATENESS_US 3000u
#define CL_SHADOW 1u
#define CL_LIVE 2u
#define CL_CAP_SHADOW_ONLY 1u
#define CL_CAP_FRAGMENTED 2u

enum cl_op { CL_HELLO=1, CL_OPEN=2, CL_PREPARE=3, CL_COMMIT=4,
             CL_CANCEL=5, CL_STATUS=6, CL_DISARM=7 };
enum cl_state { CL_DISARMED=0, CL_READY=1, CL_PREPARING=2, CL_PREPARED=3,
                CL_COMMITTED=4, CL_ACTIVE=5, CL_HOLD=6, CL_FAULT=7 };
enum cl_error { CL_OK=0, CL_BAD_FRAME=1, CL_SESSION=2, CL_SEQUENCE=3,
                CL_DEADLINE=4, CL_DIGEST=5, CL_COMMAND=6, CL_HEALTH=7,
                CL_CAN_QUEUE=8, CL_WATCHDOG=9, CL_STATE=10, CL_NO_OUTPUT=11,
                CL_PARTIAL=12, CL_CLOCK=13 };

typedef struct {
    uint8_t op, board, flags, part, parts;
    uint64_t session;
    uint32_t seq, cycle, apply_us, deadline_us, digest;
    uint16_t length;
    uint8_t payload[CL_PAYLOAD_SIZE];
} cl_frame;

typedef struct {
    uint8_t board, state, fault, parts_mask, clock_locked, bus_off;
    uint16_t feedback_mask, enqueue_mask, tx_mask;
    uint64_t boot, session, highest_session;
    uint32_t received, prepared, committed, dispatched, request_seq;
    uint32_t next_cycle, next_tick, pending_seq, pending_cycle;
    uint32_t apply_us, deadline_us, digest, last_rx_us, last_dispatch_us;
    uint32_t rejected, missed, watchdog_us, feedback_max_age_us, lateness_us;
    uint32_t feedback_us[6];
    uint8_t pending[78], active[78], has_active;
    uint8_t wire_flags, live_armed;
    uint16_t selected_mask;
    float center[6];
} cl_context;

/* Returns enqueue evidence only; the adapter must separately report CAN TX. */
typedef int (*cl_shadow_enqueue)(void *, uint8_t, uint32_t, const uint8_t *);
uint32_t cl_crc32(const uint8_t *, size_t);
int cl_decode(cl_frame *, const uint8_t *, size_t);
void cl_encode(uint8_t out[CL_FRAME_SIZE], const cl_frame *);
size_t cl_context_size(void);
void cl_init(cl_context *, uint8_t board, uint64_t boot_nonce);
void cl_health(cl_context *, uint16_t valid_mask, const uint32_t stamps[6],
               uint8_t bus_off_mask, uint8_t clock_locked);
int cl_receive(cl_context *, const uint8_t *, size_t, uint32_t now_us);
void cl_response(const cl_context *, uint8_t out[CL_FRAME_SIZE], uint32_t now_us);
void cl_tick(cl_context *, uint32_t now_us, cl_shadow_enqueue, void *);
/* TX evidence is separate from enqueue evidence; stale notifications ignored. */
void cl_note_tx(cl_context *, uint32_t seq, uint8_t entry);
void cl_live_mode(cl_context *);
int cl_live_arm(cl_context *, uint16_t mask, const float centers[6]);
void cl_fault(cl_context *, uint8_t error);
#endif
