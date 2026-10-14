/**
 * @file ctrl_transition_profile.c
 * @brief JOG/PV/PT 参考值变化，供过渡管理器统一调用。
 */
#include "ctrl_transition_profile.h"
#include "motor_mode.h"

#define TRANS_JOG_DEFAULT_RATE 100.0f
#define TRANS_PV_DEFAULT_RATE 500.0f
#define TRANS_PT_SPEED_GUARD_RATIO 0.25f
#define TRANS_PT_SPEED_GUARD_MIN_RAD_S 0.5f

/** @brief 按单拍最大变化量逼近目标，避免越过目标；非正步长直接到达目标。 */
static float approach(float cur, float target, float step)
{
	if (step <= 0.0f) return target;
	if (cur < target)
	{
		cur += step;
		return (cur > target) ? target : cur;
	}
	if (cur > target)
	{
		cur -= step;
		return (cur < target) ? target : cur;
	}
	return cur;
}

/** @brief 清除轮廓激活标志，下次进入模式时从反馈重新建立起点。 */
void transition_profile_reset(transition_profile_state_t *state)
{
	state->active = 0u;
}

/** @brief 对 JOG/PV 施加加减速约束，对 PT 施加力矩斜率和限速包络。 */
void transition_profile_step(transition_profile_state_t *state,
	                            const motor_ctrl_t *ctrl, run_state_e mode,
	                            motor_ref_t *ref)
{
	float dt = ctrl->dt;
	if (mode == RUN_STATE_JOG || mode == RUN_STATE_PROFILE_VELOCITY)
	{
		float max_spd = motor_mode_output_max_speed(ctrl->param);
		float target = ref->vel;
		float old;
		float acc, dec, rate;
		if (state->active == 0u || state->mode != mode)
		{
			state->vel = motor_mode_clamp(ctrl->fb.vel, -max_spd, max_spd);
			state->active = 1u;
			state->mode = mode;
		}
		old = state->vel;
		if (mode == RUN_STATE_JOG)
		{
			acc = (ctrl->cmd.jog_acc > 0.0f) ? ctrl->cmd.jog_acc : TRANS_JOG_DEFAULT_RATE;
			dec = (ctrl->cmd.jog_dec > 0.0f) ? ctrl->cmd.jog_dec : TRANS_JOG_DEFAULT_RATE;
		}
		else
		{
			acc = (ctrl->cmd.acc > 0.0f) ? ctrl->cmd.acc : TRANS_PV_DEFAULT_RATE;
			dec = (ctrl->cmd.dec > 0.0f) ? ctrl->cmd.dec : acc;
		}
		/* 换向分两段：先以 dec 到零，下一拍按 acc 反向起步。 */
		if (old * target < 0.0f)
			state->vel = approach(old, 0.0f, dec * dt);
		else
		{
			rate = ((old > 0.0f ? old : -old) < (target > 0.0f ? target : -target))
			           ? acc : dec;
			state->vel = approach(old, target, rate * dt);
		}
		ref->vel = state->vel;
		ref->accel = (dt > 0.0f) ? (state->vel - old) / dt : 0.0f;
		return;
	}

	if (mode == RUN_STATE_PROFILE_TORQUE)
	{
		float limit = motor_mode_output_peak_torque(ctrl->param);
		float kt = ctrl->param->motor_base.kt * motor_mode_torque_ratio(ctrl->param);
		float cl = ctrl->cmd.pt_current_lim;
		float vl = (ctrl->cmd.pt_vel_lim > 0.0f) ? ctrl->cmd.pt_vel_lim
		                                                 : motor_mode_output_max_speed(ctrl->param);
		float target;
		float guard_band;
		float speed_in_torque_dir;
		float speed_scale;
		if (state->active == 0u || state->mode != mode)
		{
			state->torque = ctrl->fb.torque;
			state->active = 1u;
			state->mode = mode;
		}
		if (cl > 0.0f && kt > 0.0f && cl * kt < limit)
			limit = cl * kt;
		target = motor_mode_clamp(ref->torque, -limit, limit);
		state->torque = approach(state->torque, target, ctrl->cmd.pt_slope * dt);
		state->torque = motor_mode_clamp(state->torque, -limit, limit);
		/* 小惯量电机在硬阈值处会反复断转矩、降速、重新爬坡。
		 * 仅对继续加速的转矩施加连续限速包络；反向制动保持完整转矩。
		 * 斜率状态保存用户请求值，限速时不重置，避免下一次恢复从零爬坡。 */
		guard_band = vl * TRANS_PT_SPEED_GUARD_RATIO;
		if (guard_band < TRANS_PT_SPEED_GUARD_MIN_RAD_S)
			guard_band = TRANS_PT_SPEED_GUARD_MIN_RAD_S;
		if (guard_band > vl)
			guard_band = vl;
		speed_in_torque_dir = (state->torque >= 0.0f) ? ctrl->fb.vel : -ctrl->fb.vel;
		speed_scale = 1.0f;
		if (speed_in_torque_dir >= vl)
			speed_scale = 0.0f;
		else if (guard_band > 0.0f && speed_in_torque_dir > vl - guard_band)
			speed_scale = (vl - speed_in_torque_dir) / guard_band;
		ref->torque = state->torque * speed_scale;
	}
}
