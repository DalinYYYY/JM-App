/**
 * @file motor_mode_velocity.c
 * @brief 速度模式：VELOCITY / VELOCITY_TORQUE
 */
#include "motor_mode.h"

/** @brief 生成输出轴速度参考及可选力矩前馈。 */
void motor_mode_velocity_run(motor_ctrl_t *ctrl)
{
	motor_param_t *p = ctrl->param;
	motor_ref_t *ref = &ctrl->ref;
	float max_spd = motor_mode_output_max_speed(p);
	float peak_t = motor_mode_output_peak_torque(p);

	ref->pos_profile = MOTOR_PID_PROFILE_POSITION;
	ref->vel_profile = MOTOR_PID_PROFILE_VELOCITY;
	ref->ctrl_type = REF_CTRL_VELOCITY;
	ref->vel = motor_mode_clamp(ctrl->cmd.vel, -max_spd, max_spd);
	/* 普通速度/速度加力矩限幅的载荷不含力矩前馈，不能继承 MIT 的残留字段。 */
	ref->torque_ff = 0.0f;

	/* VELOCITY_TORQUE 变体：额外设置力矩限幅 */
	if (ctrl->run_state == RUN_STATE_VELOCITY_TORQUE)
	{
		ref->torque = motor_mode_clamp(ctrl->cmd.torque, -peak_t, peak_t);
	}
}
