/**
 * @file motor_mode_profile_velocity.c
 * @brief PV 目标参考；加减速由过渡管理器处理。
 */
#include "motor_mode.h"

/** @brief 生成 PV 速度目标，变化率由过渡轮廓模块统一限制。 */
void motor_mode_profile_velocity_run(motor_ctrl_t *ctrl)
{
	motor_ref_t *ref = &ctrl->ref;
	float max_spd = motor_mode_output_max_speed(ctrl->param);
	ref->pos_profile = MOTOR_PID_PROFILE_POSITION;
	ref->vel_profile = MOTOR_PID_PROFILE_VELOCITY;
	ref->ctrl_type = REF_CTRL_VELOCITY;
	ref->current_lim = ctrl->cmd.pv_current_lim;
	ref->vel = motor_mode_clamp(ctrl->cmd.vel, -max_spd, max_spd);
	ref->torque_ff = 0.0f;
}
