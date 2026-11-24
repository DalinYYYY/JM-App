/**
 * @file motor_mode_cyclic.c
 * @brief CSP/CSV/CST 周期同步模式参考生成。
 * @details 周期设定值由 motor_cyclic_step 写入 ctrl->cyclic，
 *          本文件只负责参考类型、限幅与输出映射。
 */
#include "motor_mode.h"
#include "motor_cyclic.h"

void motor_mode_cyclic_position_run(motor_ctrl_t *ctrl)
{
	motor_ref_t *ref = &ctrl->ref;
	const motor_cyclic_rt_t *cy = &ctrl->cyclic;

	ref->pos_profile = MOTOR_PID_PROFILE_POSITION;
	ref->vel_profile = MOTOR_PID_PROFILE_VELOCITY;
	ref->ctrl_type = REF_CTRL_POSITION;
	ref->torque_ff = 0.0f;
	if (!cy->valid)
	{
		ref->pos = ctrl->fb.pos;
		ref->vel_ff = 0.0f;
		return;
	}
	ref->pos = cy->pos;
	ref->vel_ff = cy->stale ? 0.0f : motor_mode_clamp(cy->vel, -motor_mode_output_max_speed(ctrl->param), motor_mode_output_max_speed(ctrl->param));
}

void motor_mode_cyclic_velocity_run(motor_ctrl_t *ctrl)
{
	motor_ref_t *ref = &ctrl->ref;
	const motor_cyclic_rt_t *cy = &ctrl->cyclic;
	float max_speed = motor_mode_output_max_speed(ctrl->param);

	ref->pos_profile = MOTOR_PID_PROFILE_POSITION;
	ref->vel_profile = MOTOR_PID_PROFILE_VELOCITY;
	ref->ctrl_type = REF_CTRL_VELOCITY;
	ref->torque_ff = 0.0f;
	ref->vel = cy->valid ? motor_mode_clamp(cy->vel_out, -max_speed, max_speed) : 0.0f;
	ref->accel = 0.0f;
}

void motor_mode_cyclic_torque_run(motor_ctrl_t *ctrl)
{
	motor_ref_t *ref = &ctrl->ref;
	const motor_cyclic_rt_t *cy = &ctrl->cyclic;
	float peak_torque = motor_mode_output_peak_torque(ctrl->param);

	ref->pos_profile = MOTOR_PID_PROFILE_POSITION;
	ref->vel_profile = MOTOR_PID_PROFILE_VELOCITY;
	ref->ctrl_type = REF_CTRL_TORQUE;
	ref->torque_ff = 0.0f;
	ref->torque = cy->valid ? motor_mode_clamp(cy->torque_out, -peak_torque, peak_torque) : 0.0f;
}

void motor_mode_pvt_run(motor_ctrl_t *ctrl)
{
	motor_ref_t *ref = &ctrl->ref;
	const motor_cyclic_rt_t *cy = &ctrl->cyclic;
	ref->pos_profile = MOTOR_PID_PROFILE_POSITION;
	ref->vel_profile = MOTOR_PID_PROFILE_VELOCITY;
	ref->ctrl_type = REF_CTRL_POSITION;
	ref->torque_ff = 0.0f;
	ref->pos = cy->valid || cy->pvt_waiting ? cy->pos : ctrl->fb.pos;
	ref->vel_ff = cy->valid ? cy->vel : 0.0f;
}
