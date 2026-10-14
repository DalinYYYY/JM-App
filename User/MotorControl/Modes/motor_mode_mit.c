/**
 * @file motor_mode_mit.c
 * @brief MIT Cheetah 控制：kp*pos_err + kd*vel_err + torque_ff
 */
#include "motor_mode.h"

/** @brief 组合 MIT 位置、速度、刚度、阻尼和前馈力矩参考。 */
void motor_mode_mit_run(motor_ctrl_t *ctrl)
{
	motor_param_t *p = ctrl->param;
	motor_ref_t *ref = &ctrl->ref;
	float peak_t = motor_mode_output_peak_torque(p);

	float pos_err = ctrl->cmd.pos - ctrl->fb.pos;
	float vel_err = ctrl->cmd.vel - ctrl->fb.vel;
	float torque = ctrl->cmd.kp * pos_err + ctrl->cmd.kd * vel_err + ctrl->cmd.torque_ff;

	ref->pos_profile = MOTOR_PID_PROFILE_POSITION;
	ref->vel_profile = MOTOR_PID_PROFILE_VELOCITY;
	ref->ctrl_type = REF_CTRL_TORQUE;
	/* MIT 的位置/速度是内部 PD 目标；即使以转矩层入环，也要同步到
	 * 遥测参考，避免曲线沿用上一模式的目标值。 */
	ref->pos = ctrl->cmd.pos;
	ref->vel = ctrl->cmd.vel;
	ref->kp = ctrl->cmd.kp;
	ref->kd = ctrl->cmd.kd;
	/* motor_info 参数 162 已同步到运行期阻抗控制上限。0 表示仅使用
	 * 电机峰值限幅。 */
	ref->current_lim = p->impedance_ctrl.iq_max;
	ref->torque = motor_mode_clamp(torque, -peak_t, peak_t);
	ref->torque_ff = 0.0f;
}
