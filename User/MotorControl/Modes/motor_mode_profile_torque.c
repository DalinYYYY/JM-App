/**
 * @file motor_mode_profile_torque.c
 * @brief PT 目标参考；斜坡、限幅和监护由过渡管理器处理。
 */
#include "motor_mode.h"

/** @brief 生成 PT 力矩目标和电流限制，轮廓斜率由过渡模块处理。 */
void motor_mode_profile_torque_run(motor_ctrl_t *ctrl)
{
	motor_ref_t *ref = &ctrl->ref;
	ref->pos_profile = MOTOR_PID_PROFILE_POSITION;
	ref->vel_profile = MOTOR_PID_PROFILE_VELOCITY;
	ref->ctrl_type = REF_CTRL_TORQUE;
	/* 限制随目标参考透传，混合完成后由级联执行层统一应用。 */
	ref->current_lim = ctrl->cmd.pt_current_lim;
	ref->speed_lim = ctrl->cmd.pt_vel_lim;
	ref->torque = ctrl->cmd.torque;
	ref->torque_ff = 0.0f;
}
