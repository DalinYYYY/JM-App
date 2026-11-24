/** @file motor_cyclic.h CAN setpoint mailbox and bounded PVT trajectory queue.
 *  Motion quantities use output shaft rad, rad/s and Nm. No persistent fields.
 */
#ifndef __MOTOR_CYCLIC_H__
#define __MOTOR_CYCLIC_H__
#include <stdint.h>

#define MOTOR_CYCLIC_CMD_PVT    0x50u
#define MOTOR_CYCLIC_CMD_CSP    0x56u
#define MOTOR_CYCLIC_CMD_CSV    0x57u
#define MOTOR_CYCLIC_CMD_CST    0x58u
#define MOTOR_CYCLIC_TIMEOUT_MS 20u
#ifndef MOTOR_CYCLIC_SYNC_MODE
#define MOTOR_CYCLIC_SYNC_MODE 0u /* 0=immediate, 1=latch on 0x80/0xF2 */
#endif
#define MOTOR_CSP_START_TOL_RAD       0.1f
#define MOTOR_CYCLIC_FB_PERIOD_MS     5u /* 200 Hz, leave room on classic CAN */
#define MOTOR_CYCLIC_DEFAULT_VEL_RATE 50.0f
#define MOTOR_CYCLIC_DEFAULT_TQ_RATE  100.0f
#define MOTOR_PVT_QUEUE_SIZE          8u
#define MOTOR_PVT_START_MAX_SPEED     0.1f /* first anchor is stationary */
#define MOTOR_PVT_START               1u
#define MOTOR_PVT_END                 2u
#define MOTOR_PVT_PRELOAD             4u /* START only: execute after END arrives */
#define MOTOR_PVT_PRELOAD_TIMEOUT_MS  500u

typedef enum
{
	MOTOR_CYCLIC_IDLE = 0,
	MOTOR_CYCLIC_STARTING,
	MOTOR_CYCLIC_ACTIVE,
	MOTOR_CYCLIC_STALE,
	MOTOR_CYCLIC_STOPPING
} motor_cyclic_state_e;

typedef struct
{
	volatile uint32_t seq; /* odd while the single producer is writing */
	volatile uint32_t tick_ms;
	volatile uint8_t mode, extended;
	volatile float value, extra;
} motor_cyclic_mailbox_t;

typedef struct
{
	float pos, vel;
	uint16_t dt_ms;
	uint8_t seq, flags;
} motor_pvt_point_t;

typedef struct
{
	motor_cyclic_mailbox_t mb;
#if MOTOR_CYCLIC_SYNC_MODE
	motor_cyclic_mailbox_t staged;
#endif
	volatile uint8_t state, mode, need_handshake, halt_latched;
	volatile uint32_t start_ms, last_rx_ms;
	volatile uint32_t rx_count, drop_count, timeout_count, underrun_count;
	volatile uint32_t sync_count, sync_drop_count, last_sync_ms;
	volatile uint8_t sync_counter, sync_valid;
	/* Protocol thread produces with IRQs masked; control ISR consumes.
	 * Monotonic indices allow all eight slots to be used. */
	motor_pvt_point_t points[MOTOR_PVT_QUEUE_SIZE];
	volatile uint32_t pvt_head, pvt_tail;
	motor_pvt_point_t pvt_last;
	uint8_t pvt_last_valid, pvt_closed, pvt_preload;
} motor_cyclic_link_t;

typedef struct
{
	float pos, vel, torque;
	float pos_prev, pos_target, vel_ff;
	float vel_out, torque_out, rate;
	float elapsed_s, interval_s;
	uint32_t last_rx_ms, last_seq;
	uint8_t valid, stale, extended;
	motor_pvt_point_t pvt_from, pvt_to;
	uint32_t pvt_ticks, pvt_duration_ticks;
	uint8_t pvt_segment, pvt_done, pvt_waiting;
} motor_cyclic_rt_t;

struct system_state_s;
void motor_cyclic_link_init(motor_cyclic_link_t *link);
uint8_t motor_cyclic_is_active_cmd(const motor_cyclic_link_t *link, uint8_t cmd);
uint8_t motor_cyclic_is_active(const motor_cyclic_link_t *link);
/* 1=consumed without ACK; 0=enqueue first frame for normal validation. */
uint8_t motor_cyclic_publish(motor_cyclic_link_t *link, uint8_t cmd, const uint8_t *payload, uint16_t len, uint32_t tick_ms);
uint8_t motor_cyclic_payload_valid(uint8_t cmd, const uint8_t *payload, uint16_t len);
/* Called after state/position/payload validation, with IRQs masked. */
void motor_cyclic_begin(motor_cyclic_link_t *link, struct system_state_s *sys, uint8_t cmd, uint32_t tick_ms);
void motor_cyclic_abort(motor_cyclic_link_t *link, struct system_state_s *sys);
void motor_cyclic_stop(motor_cyclic_link_t *link, struct system_state_s *sys);
void motor_cyclic_sync(motor_cyclic_link_t *link, const uint8_t *payload, uint16_t len, uint32_t tick_ms);
/* With IRQs masked: 0=OK, 1=sequence/closed-trajectory error, 2=full or expired. */
uint8_t motor_cyclic_pvt_push(motor_cyclic_link_t *link, const motor_pvt_point_t *point, uint32_t tick_ms);
uint8_t motor_cyclic_pvt_segment_valid(const motor_cyclic_link_t *link, const motor_pvt_point_t *point, float max_speed);
void motor_cyclic_step(motor_cyclic_link_t *link, struct system_state_s *sys, uint32_t now_ms);
#endif
