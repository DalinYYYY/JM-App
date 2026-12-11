/**
 * @file motor_mode_jog.c
 * @brief JOG 目标参考；加减速由过渡管理器处理。
 */
#include "motor_mode.h"

/** @brief 生成 JOG 速度目标，变化率由过渡轮廓模块统一限制。 */
void motor_mode_jog_run(motor_ctrl_t *ctrl)
{
	motor_ref_t *ref = &ctrl->ref;
	float max_spd = motor_mode_output_max_speed(ctrl->param);
	ref->pos_profile = MOTOR_PID_PROFILE_POSITION;
	ref->vel_profile = MOTOR_PID_PROFILE_JOG;
	ref->ctrl_type = REF_CTRL_VELOCITY;
	if (ctrl->jog_keepalive_ticks > 0u)
	{
		ctrl->jog_keepalive_ticks--;
		ref->vel = motor_mode_clamp(ctrl->cmd.vel, -max_spd, max_spd);
	}
	else
		ref->vel = 0.0f; /* 过渡模块用 JOG dec 减速 */
	ref->torque_ff = 0.0f;
}
