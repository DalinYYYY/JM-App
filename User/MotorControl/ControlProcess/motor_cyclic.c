/** @file motor_cyclic.c Cyclic sessions, watchdog and PVT interpolation. */
#include "motor_cyclic.h"
#include "system_state.h"
#include "motor_mode.h"
#include "main.h"
#include <string.h>

static float cyclic_rd_f32(const uint8_t *p)
{
	float value;
	memcpy(&value, p, sizeof(value));
	return value;
}

static uint8_t cyclic_finite(float value)
{
	uint32_t bits;
	memcpy(&bits, &value, sizeof(bits));
	return (bits & 0x7f800000u) != 0x7f800000u;
}

static float cyclic_clamp(float value, float limit)
{
	return value > limit ? limit : (value < -limit ? -limit : value);
}

static float cyclic_rate(float value, float target, float rate, float dt)
{
	return value + cyclic_clamp(target - value, rate * dt);
}

static uint8_t cyclic_supported(uint8_t cmd)
{
	return cmd == MOTOR_CYCLIC_CMD_CSP || cmd == MOTOR_CYCLIC_CMD_CSV || cmd == MOTOR_CYCLIC_CMD_CST;
}

static void cyclic_latch_timeout(motor_cyclic_link_t *link)
{
	link->state = MOTOR_CYCLIC_STALE;
	link->halt_latched = 1u;
	link->timeout_count++;
}

uint8_t motor_cyclic_payload_valid(uint8_t cmd, const uint8_t *payload, uint16_t len)
{
	float extra;
	if (!cyclic_supported(cmd) || payload == NULL || (len != 4u && len != 8u))
		return 0u;
	if (!cyclic_finite(cyclic_rd_f32(payload)))
		return 0u;
	if (len == 4u)
		return 1u;
	extra = cyclic_rd_f32(payload + 4);
	return cyclic_finite(extra) && (cmd == MOTOR_CYCLIC_CMD_CSP || extra > 0.0f);
}

static void cyclic_write(motor_cyclic_mailbox_t *mb, uint8_t cmd, float value, float extra, uint8_t extended, uint32_t tick_ms)
{
	mb->seq++;
	__DMB();
	mb->mode = cmd;
	mb->value = value;
	mb->extra = extra;
	mb->extended = extended;
	mb->tick_ms = tick_ms;
	__DMB();
	mb->seq++;
}

void motor_cyclic_link_init(motor_cyclic_link_t *link)
{
	if (link != NULL)
		memset(link, 0, sizeof(*link));
}

uint8_t motor_cyclic_is_active(const motor_cyclic_link_t *link)
{
	return link != NULL && link->state != MOTOR_CYCLIC_IDLE;
}

uint8_t motor_cyclic_is_active_cmd(const motor_cyclic_link_t *link, uint8_t cmd)
{
	return motor_cyclic_is_active(link) && link->mode == cmd;
}

uint8_t motor_cyclic_publish(motor_cyclic_link_t *link, uint8_t cmd, const uint8_t *payload, uint16_t len, uint32_t tick_ms)
{
	uint8_t first;
	motor_cyclic_mailbox_t *mb;
	if (link == NULL || !cyclic_supported(cmd))
		return 0u;
	first = link->state == MOTOR_CYCLIC_IDLE;
	if (!first && link->mode != cmd)
		return 0u; /* dispatcher returns BUSY */
	if (!motor_cyclic_payload_valid(cmd, payload, len))
	{
		if (!first)
			link->drop_count++;
		return !first;
	}
	if (!first && (link->state == MOTOR_CYCLIC_STOPPING || link->state == MOTOR_CYCLIC_STALE))
	{
		link->drop_count++;
		return 1u; /* STOP is latched; arriving frames cannot resume motion. */
	}
	/* Latch a receive gap before replacing its timestamp. A late frame must
	 * not hide the expired watchdog from the next control interrupt. */
	if (!first && !link->need_handshake &&
	    (uint32_t)(tick_ms - link->last_rx_ms) > MOTOR_CYCLIC_TIMEOUT_MS)
	{
		cyclic_latch_timeout(link);
		link->drop_count++;
		return 1u;
	}
	if (first)
	{
		link->mode = cmd;
		link->start_ms = tick_ms;
		link->need_handshake = 1u;
		link->state = MOTOR_CYCLIC_STARTING;
	}
#if MOTOR_CYCLIC_SYNC_MODE
	mb = &link->staged;
#else
	mb = &link->mb;
#endif
	cyclic_write(mb, cmd, cyclic_rd_f32(payload), len == 8u ? cyclic_rd_f32(payload + 4) : 0.0f, len == 8u, tick_ms);
	link->rx_count++;
	link->last_rx_ms = tick_ms;
	return !first;
}

void motor_cyclic_begin(motor_cyclic_link_t *link, struct system_state_s *sys, uint8_t cmd, uint32_t tick_ms)
{
	motor_cyclic_rt_t *rt = &sys->motor.cyclic;
	memset(rt, 0, sizeof(*rt));
	rt->pos = sys->motor.fb.pos;
	rt->vel_out = sys->motor.ref.ctrl_type == REF_CTRL_VELOCITY ? sys->motor.ref.vel : 0.0f;
	rt->torque_out = sys->motor.ref.ctrl_type == REF_CTRL_TORQUE ? sys->motor.ref.torque : 0.0f;
	rt->last_seq = link->mb.seq - 2u;
	link->mode = cmd;
	link->start_ms = tick_ms;
	link->last_sync_ms = tick_ms;
	link->sync_valid = 0u;
	link->pvt_preload = 0u;
	link->need_handshake = 0u;
	link->state = MOTOR_CYCLIC_STARTING;
}

void motor_cyclic_abort(motor_cyclic_link_t *link, struct system_state_s *sys)
{
	/* Serialize reset against the CAN producer, from either thread or ISR. */
	uint32_t mask = __get_PRIMASK();
	__disable_irq();
	if (link != NULL)
	{
		link->state = MOTOR_CYCLIC_IDLE;
		link->mode = link->need_handshake = 0u;
		link->halt_latched = 0u;
		link->mb.mode = 0u;
#if MOTOR_CYCLIC_SYNC_MODE
		link->staged.mode = 0u;
#endif
		link->pvt_head = link->pvt_tail = 0u;
		link->pvt_last_valid = link->pvt_closed = link->pvt_preload = 0u;
	}
	if (sys != NULL)
		memset(&sys->motor.cyclic, 0, sizeof(sys->motor.cyclic));
	__set_PRIMASK(mask);
}

void motor_cyclic_stop(motor_cyclic_link_t *link, struct system_state_s *sys)
{
	if (motor_cyclic_is_active(link) && link->state != MOTOR_CYCLIC_STOPPING)
	{
		link->state = MOTOR_CYCLIC_STOPPING;
		link->need_handshake = 0u;
		link->pvt_tail = link->pvt_head;
		sys->motor.cyclic.stale = 1u;
		/* Freeze at the output reference, including an in-flight blend. PVT
		 * continues from this position with a bounded deceleration. */
		sys->motor.cyclic.pos = sys->motor.ref.ctrl_type == REF_CTRL_POSITION ? sys->motor.ref.pos : sys->motor.fb.pos;
		sys->motor.cyclic.vel = link->mode == MOTOR_CYCLIC_CMD_PVT ? sys->motor.ref.vel_ff : 0.0f;
	}
}

void motor_cyclic_sync(motor_cyclic_link_t *link, const uint8_t *payload, uint16_t len, uint32_t tick_ms)
{
	if (link == NULL || len > 1u || (len == 1u && payload == NULL))
		return;
#if MOTOR_CYCLIC_SYNC_MODE
	if (cyclic_supported(link->mode) && !link->need_handshake &&
	    (link->state == MOTOR_CYCLIC_STARTING || link->state == MOTOR_CYCLIC_ACTIVE) &&
	    (uint32_t)(tick_ms - link->last_sync_ms) > MOTOR_CYCLIC_TIMEOUT_MS)
	{
		cyclic_latch_timeout(link);
		return;
	}
#endif
	if (len == 1u)
	{
		uint8_t delta = (uint8_t)(payload[0] - link->sync_counter);
		if (link->sync_valid && delta == 0u)
			return;
		if (link->sync_valid && delta != 1u)
			link->sync_drop_count++;
		link->sync_counter = payload[0];
		link->sync_valid = 1u;
	}
	link->sync_count++;
	link->last_sync_ms = tick_ms;
#if MOTOR_CYCLIC_SYNC_MODE
	if (link->staged.mode == link->mode &&
	    (link->state == MOTOR_CYCLIC_STARTING || link->state == MOTOR_CYCLIC_ACTIVE))
	{
		cyclic_write(&link->mb, link->staged.mode, link->staged.value, link->staged.extra, link->staged.extended, link->staged.tick_ms);
		link->staged.mode = 0u;
	}
#endif
}

uint8_t motor_cyclic_pvt_push(motor_cyclic_link_t *link, const motor_pvt_point_t *point, uint32_t tick_ms)
{
	/* Reject late points before they can refresh the deadline or commit END. */
	if (link->pvt_preload && !link->pvt_closed &&
	    (uint32_t)(tick_ms - link->last_rx_ms) > MOTOR_PVT_PRELOAD_TIMEOUT_MS)
	{
		cyclic_latch_timeout(link);
		link->drop_count++;
		return 2u;
	}
	if (link->pvt_closed || (link->pvt_last_valid && point->seq != (uint8_t)(link->pvt_last.seq + 1u)))
	{
		link->drop_count++;
		return 1u;
	}
	if (link->pvt_head - link->pvt_tail >= MOTOR_PVT_QUEUE_SIZE)
	{
		link->drop_count++;
		return 2u;
	}
	link->points[link->pvt_head % MOTOR_PVT_QUEUE_SIZE] = *point;
	__DMB();
	link->pvt_head++;
	link->pvt_last = *point;
	link->pvt_last_valid = 1u;
	link->pvt_closed = (point->flags & MOTOR_PVT_END) != 0u;
	if (point->flags & MOTOR_PVT_PRELOAD)
		link->pvt_preload = 1u;
	link->last_rx_ms = tick_ms;
	link->rx_count++;
	return 0u;
}

uint8_t motor_cyclic_pvt_segment_valid(const motor_cyclic_link_t *link, const motor_pvt_point_t *point, float max_speed)
{
	float t, a, b, v, s;
	if (!link->pvt_last_valid)
		return point->vel == 0.0f;
	t = (float)point->dt_ms * 0.001f;
	a = 2.0f * (link->pvt_last.pos - point->pos) + t * (link->pvt_last.vel + point->vel);
	b = 3.0f * (point->pos - link->pvt_last.pos) - t * (2.0f * link->pvt_last.vel + point->vel);
	if (!(t > 0.0f) || !cyclic_finite(a) || !cyclic_finite(b))
		return 0u;
	/* Velocity is quadratic. Its only interior extremum is at -b/(3a). */
	if (a != 0.0f)
	{
		s = -b / (3.0f * a);
		if (s > 0.0f && s < 1.0f)
		{
			v = ((3.0f * a * s + 2.0f * b) * s) / t + link->pvt_last.vel;
			if (!cyclic_finite(v) || v > max_speed || v < -max_speed)
				return 0u;
		}
	}
	return point->vel <= max_speed && point->vel >= -max_speed;
}

static uint8_t cyclic_pvt_pop(motor_cyclic_link_t *link, motor_pvt_point_t *point)
{
	if (link->pvt_tail == link->pvt_head)
		return 0u;
	__DMB();
	*point = link->points[link->pvt_tail % MOTOR_PVT_QUEUE_SIZE];
	__DMB();
	link->pvt_tail++;
	return 1u;
}

static void cyclic_request_stop(motor_cyclic_link_t *link, system_state_t *sys)
{
	link->halt_latched = 1u;
	motor_cyclic_stop(link, sys);
	if (!sys->trans_mgr.stop_pending && !transition_mgr_on_stop(&sys->trans_mgr, sys))
		top_fsm_switch(sys, TOP_FSM_READY);
}

static void cyclic_pvt_step(motor_cyclic_link_t *link, system_state_t *sys)
{
	motor_cyclic_rt_t *rt = &sys->motor.cyclic;
	float duration, s, a, b;
	if (!rt->valid)
	{
		if (!cyclic_pvt_pop(link, &rt->pvt_from))
			return;
		rt->pos = rt->pvt_from.pos;
		rt->vel = rt->pvt_from.vel;
		rt->valid = 1u;
	}
	if (rt->pvt_done || rt->stale)
		return;
	if (!rt->pvt_segment)
	{
		float ticks;
		if (!cyclic_pvt_pop(link, &rt->pvt_to))
			return;
		ticks = (float)rt->pvt_to.dt_ms * 0.001f / sys->motor.dt;
		if (!cyclic_finite(ticks) || ticks > 1000000000.0f)
		{
			cyclic_request_stop(link, sys);
			return;
		}
		rt->pvt_duration_ticks = ticks < 1.0f ? 1u : (uint32_t)(ticks + 0.5f);
		rt->pvt_segment = 1u;
	}
	duration = (float)rt->pvt_to.dt_ms * 0.001f;
	/* Integer control ticks avoid accumulating float error over a 65 s segment. */
	rt->pvt_ticks++;
	s = (float)rt->pvt_ticks / (float)rt->pvt_duration_ticks;
	if (s > 1.0f)
		s = 1.0f;
	a = 2.0f * (rt->pvt_from.pos - rt->pvt_to.pos) + duration * (rt->pvt_from.vel + rt->pvt_to.vel);
	b = 3.0f * (rt->pvt_to.pos - rt->pvt_from.pos) - duration * (2.0f * rt->pvt_from.vel + rt->pvt_to.vel);
	rt->pos = ((a * s + b) * s + duration * rt->pvt_from.vel) * s + rt->pvt_from.pos;
	rt->vel = ((3.0f * a * s + 2.0f * b) * s) / duration + rt->pvt_from.vel;
	if (rt->pvt_ticks >= rt->pvt_duration_ticks)
	{
		rt->pos = rt->pvt_to.pos;
		rt->vel = rt->pvt_to.vel;
		rt->pvt_from = rt->pvt_to;
		rt->pvt_segment = 0u;
		rt->pvt_ticks = 0u;
		if (rt->pvt_from.flags & MOTOR_PVT_END)
		{
			rt->pvt_done = 1u;
			rt->vel = 0.0f;
		}
		else if (link->pvt_tail == link->pvt_head)
		{
			link->underrun_count++;
			cyclic_request_stop(link, sys);
		}
	}
}

void motor_cyclic_step(motor_cyclic_link_t *link, struct system_state_s *sys, uint32_t now_ms)
{
	motor_cyclic_rt_t *rt;
	uint32_t seq, tick;
	uint8_t mode, extended;
	float value, extra, dt, rate;
	if (link == NULL || sys == NULL || !motor_cyclic_is_active(link))
		return;
	rt = &sys->motor.cyclic;
	/* Reservation is not permission to run: READY or a prior RUN mode can
	 * persist until the protocol thread validates the queued first frame. */
	if (link->need_handshake)
	{
		if ((uint32_t)(now_ms - link->start_ms) > MOTOR_CYCLIC_TIMEOUT_MS)
			motor_cyclic_abort(link, sys);
		return;
	}
	if (sys->top_state != TOP_FSM_RUN || (sys->ctrl_mode != (ctrl_mode_e)link->mode && !sys->trans_mgr.stop_pending))
	{
		if (link->halt_latched && link->state == MOTOR_CYCLIC_STOPPING)
			return;
		motor_cyclic_abort(link, sys);
		return;
	}
	if (sys->trans_mgr.stop_pending)
		motor_cyclic_stop(link, sys);
	if (link->state == MOTOR_CYCLIC_STALE)
		cyclic_request_stop(link, sys);
	if (link->state == MOTOR_CYCLIC_STARTING)
		link->state = MOTOR_CYCLIC_ACTIVE;
	dt = sys->motor.dt;
	if (!(dt > 0.0f) || !cyclic_finite(dt))
		return;
	if (link->mode == MOTOR_CYCLIC_CMD_PVT)
	{
		rt->pvt_waiting = link->pvt_preload && !link->pvt_closed && !rt->stale;
		if (rt->pvt_waiting)
		{
			/* The anchor in rt->pos was set by begin(). Keep all queue slots
			 * until commit, so bounded GUI preloads cannot underrun on ACK lag. */
			if ((uint32_t)(now_ms - link->last_rx_ms) > MOTOR_PVT_PRELOAD_TIMEOUT_MS)
			{
				link->timeout_count++;
				cyclic_request_stop(link, sys);
			}
			return;
		}
		if (link->state == MOTOR_CYCLIC_STOPPING)
		{
			float old_vel = rt->vel;
			rate = sys->trans_mgr.smooth_cfg.vel_rate;
			if (!(rate > 0.0f) || !cyclic_finite(rate))
				rate = MOTOR_CYCLIC_DEFAULT_VEL_RATE;
			rt->vel = cyclic_rate(old_vel, 0.0f, rate, dt);
			rt->pos += (old_vel + rt->vel) * 0.5f * dt;
		}
		else
		{
			cyclic_pvt_step(link, sys);
			if (!rt->pvt_segment && !rt->pvt_done && !rt->stale &&
			    link->pvt_head == link->pvt_tail &&
			    (uint32_t)(now_ms - link->last_rx_ms) > MOTOR_CYCLIC_TIMEOUT_MS)
			{
				link->timeout_count++;
				cyclic_request_stop(link, sys);
			}
		}
		return;
	}
	if (link->state == MOTOR_CYCLIC_ACTIVE)
	{
		seq = link->mb.seq;
		__DMB();
		tick = link->mb.tick_ms;
		mode = link->mb.mode;
		value = link->mb.value;
		extra = link->mb.extra;
		extended = link->mb.extended;
		__DMB();
		if (!(seq & 1u) && seq == link->mb.seq && seq != rt->last_seq && mode == link->mode)
		{
			uint32_t interval = rt->valid ? tick - rt->last_rx_ms : 1u;
			if (interval < 1u)
				interval = 1u;
			if (interval > MOTOR_CYCLIC_TIMEOUT_MS)
				interval = MOTOR_CYCLIC_TIMEOUT_MS;
			rt->last_seq = seq;
			rt->last_rx_ms = tick;
			rt->interval_s = (float)interval * 0.001f;
			rt->elapsed_s = 0.0f;
			rt->extended = extended;
			if (mode == MOTOR_CYCLIC_CMD_CSP)
			{
				float limit = motor_mode_output_max_speed(sys->motor.param) * rt->interval_s;
				rt->pos_prev = rt->pos;
				rt->pos_target = rt->pos + cyclic_clamp(value - rt->pos, limit);
				rt->vel_ff = extra;
			}
			else if (mode == MOTOR_CYCLIC_CMD_CSV)
				rt->vel = value;
			else
				rt->torque = value;
			rt->rate = extra;
			rt->valid = 1u;
		}
		if ((uint32_t)(now_ms - (rt->valid ? rt->last_rx_ms : link->start_ms)) > MOTOR_CYCLIC_TIMEOUT_MS
#if MOTOR_CYCLIC_SYNC_MODE
		    || (uint32_t)(now_ms - link->last_sync_ms) > MOTOR_CYCLIC_TIMEOUT_MS
#endif
		)
		{
			link->timeout_count++;
			cyclic_request_stop(link, sys);
		}
	}
	if (!rt->valid)
		return;
	if (link->mode == MOTOR_CYCLIC_CMD_CSP)
	{
		if (rt->stale)
			rt->vel = 0.0f;
		else
		{
			float s;
			rt->elapsed_s += dt;
			s = rt->elapsed_s / rt->interval_s;
			if (s > 1.0f)
				s = 1.0f;
			rt->pos = rt->pos_prev + (rt->pos_target - rt->pos_prev) * s;
			/* Do not keep a nonzero derivative after reaching a held endpoint. */
			rt->vel = s >= 1.0f ? 0.0f : (rt->extended ? rt->vel_ff : (rt->pos_target - rt->pos_prev) / rt->interval_s);
		}
	}
	else if (link->mode == MOTOR_CYCLIC_CMD_CSV)
	{
		rate = rt->extended && !rt->stale ? rt->rate : sys->trans_mgr.smooth_cfg.vel_rate;
		if (!(rate > 0.0f) || !cyclic_finite(rate))
			rate = MOTOR_CYCLIC_DEFAULT_VEL_RATE;
		rt->vel_out = cyclic_rate(rt->vel_out, rt->stale ? 0.0f : cyclic_clamp(rt->vel, motor_mode_output_max_speed(sys->motor.param)), rate, dt);
	}
	else
	{
		rate = rt->extended && !rt->stale ? rt->rate : sys->trans_mgr.smooth_cfg.torque_rate;
		if (!(rate > 0.0f) || !cyclic_finite(rate))
			rate = MOTOR_CYCLIC_DEFAULT_TQ_RATE;
		rt->torque_out = cyclic_rate(rt->torque_out, rt->stale ? 0.0f : cyclic_clamp(rt->torque, motor_mode_output_peak_torque(sys->motor.param)), rate, dt);
	}
}
