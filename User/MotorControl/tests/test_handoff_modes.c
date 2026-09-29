/* Host test: clang -std=c11 -IUser/MotorControl/ControlProcess -IUser/MotorControl/PidManager
 * -IUser/DataHub -IUser/Common -IUser/Config -IUser/Devices -IUser/MotorAlgorithms
 * -IUser/Protocol/joint_proto -IBoard/V1/Config
 * User/MotorControl/tests/test_handoff_modes.c and the five corresponding mode .c files
 * plus User/MotorControl/ControlProcess/ctrl_transition_profile.c
 * -o handoff_modes_test.exe; then run the executable. */
#include "motor_mode.h"
#include "ctrl_transition_profile.h"
#include "jm_cmd_def.h"
#include <assert.h>
#include <math.h>
#include <string.h>

static int near(float a, float b, float eps)
{
	return fabsf(a - b) <= eps;
}


static void test_jog(motor_ctrl_t *c)
{
	transition_profile_state_t profile = {0};
	c->dt = 0.1f;
	c->fb.vel = 0.0f;
	c->cmd.jog_acc = 2.0f;
	c->cmd.jog_dec = 4.0f;
	c->cmd.vel = 1.0f;
	c->jog_keepalive_ticks = 10u;
	motor_mode_jog_run(c);
	transition_profile_step(&profile, c, RUN_STATE_JOG, &c->ref);
	assert(near(c->ref.vel, 0.2f, 1e-5f));
	c->cmd.vel = -1.0f;
	motor_mode_jog_run(c);
	transition_profile_step(&profile, c, RUN_STATE_JOG, &c->ref);
	assert(near(c->ref.vel, 0.0f, 1e-5f));
	motor_mode_jog_run(c);
	transition_profile_step(&profile, c, RUN_STATE_JOG, &c->ref);
	assert(near(c->ref.vel, -0.2f, 1e-5f));
	c->cmd.vel = 0.0f;
	motor_mode_jog_run(c);
	transition_profile_step(&profile, c, RUN_STATE_JOG, &c->ref);
	assert(near(c->ref.vel, 0.0f, 1e-5f));
	c->cmd.vel = 1.0f;
	c->jog_keepalive_ticks = 1u;
	motor_mode_jog_run(c);
	transition_profile_step(&profile, c, RUN_STATE_JOG, &c->ref);
	assert(near(c->ref.vel, 0.2f, 1e-5f));
	motor_mode_jog_run(c); /* 看门狗到期后由过渡模块减速 */
	transition_profile_step(&profile, c, RUN_STATE_JOG, &c->ref);
	assert(near(c->ref.vel, 0.0f, 1e-5f));
}

static void test_pv(motor_ctrl_t *c)
{
	transition_profile_state_t profile = {0};
	c->dt = 0.1f;
	c->fb.vel = 0.0f;
	c->cmd.vel = 1.0f;
	c->cmd.acc = 2.0f;
	c->cmd.dec = 4.0f;
	motor_mode_profile_velocity_run(c);
	transition_profile_step(&profile, c, RUN_STATE_PROFILE_VELOCITY, &c->ref);
	assert(near(c->ref.vel, 0.2f, 1e-5f));
	assert(near(c->ref.accel, 2.0f, 1e-5f));
	c->cmd.vel = -1.0f;
	motor_mode_profile_velocity_run(c);
	transition_profile_step(&profile, c, RUN_STATE_PROFILE_VELOCITY, &c->ref);
	assert(near(c->ref.vel, 0.0f, 1e-5f));
	motor_mode_profile_velocity_run(c);
	transition_profile_step(&profile, c, RUN_STATE_PROFILE_VELOCITY, &c->ref);
	assert(near(c->ref.vel, -0.2f, 1e-5f));
	assert(near(c->ref.accel, -2.0f, 1e-5f));
}

static void test_pt_mit(motor_ctrl_t *c)
{
	transition_profile_state_t profile = {0};
	c->dt = 0.1f;
	c->param->motor_base.peak_torque = 5.0f;
	c->param->motor_base.kt = 0.5f;
	c->param->motor_base.max_speed = 10.0f;
	c->cmd.torque = 3.0f;
	c->cmd.pt_slope = 10.0f;
	c->cmd.pt_current_lim = 2.0f;
	c->cmd.pt_vel_lim = 2.0f;
	c->ref.torque = 0.0f;
	c->fb.vel = 0.0f;
	c->fb.torque = 0.0f;
	motor_mode_profile_torque_run(c);
	transition_profile_step(&profile, c, RUN_STATE_PROFILE_TORQUE, &c->ref);
	assert(near(c->ref.torque, 1.0f, 1e-5f));
	c->fb.vel = 3.0f;
	motor_mode_profile_torque_run(c);
	transition_profile_step(&profile, c, RUN_STATE_PROFILE_TORQUE, &c->ref);
	assert(near(c->ref.torque, 0.0f, 1e-5f));
	assert(near(profile.torque, 1.0f, 1e-5f)); /* 限速不清除斜率状态 */
	c->fb.vel = 1.75f; /* 进入 25% 保护带，连续恢复转矩 */
	motor_mode_profile_torque_run(c);
	transition_profile_step(&profile, c, RUN_STATE_PROFILE_TORQUE, &c->ref);
	assert(near(c->ref.torque, 0.5f, 1e-5f));
	c->fb.vel = 1.5f;
	motor_mode_profile_torque_run(c);
	transition_profile_step(&profile, c, RUN_STATE_PROFILE_TORQUE, &c->ref);
	assert(near(c->ref.torque, 1.0f, 1e-5f));
	c->cmd.torque = -3.0f; /* 超速方向相反时允许制动 */
	c->fb.vel = 3.0f;
	motor_mode_profile_torque_run(c);
	transition_profile_step(&profile, c, RUN_STATE_PROFILE_TORQUE, &c->ref);
	motor_mode_profile_torque_run(c);
	transition_profile_step(&profile, c, RUN_STATE_PROFILE_TORQUE, &c->ref);
	assert(near(c->ref.torque, -1.0f, 1e-5f));
	c->fb.vel = NAN; /* 测速异常不能让限速计算注入 NaN 转矩 */
	motor_mode_profile_torque_run(c);
	transition_profile_step(&profile, c, RUN_STATE_PROFILE_TORQUE, &c->ref);
	assert(isfinite(c->ref.torque));
	c->fb.vel = 3.0f;
	c->cmd.pos = 2.0f;
	c->fb.pos = 1.0f;
	c->cmd.vel = 0.0f;
	c->cmd.kp = 1.0f;
	c->cmd.kd = 1.0f;
	c->cmd.torque_ff = 0.0f;
	c->param->impedance_ctrl.iq_max = 2.0f;
	motor_mode_mit_run(c);
	assert(near(c->ref.torque, -2.0f, 1e-5f));
	assert(near(c->ref.pos, c->cmd.pos, 1e-5f));
	assert(near(c->ref.vel, c->cmd.vel, 1e-5f));
	assert(near(c->ref.kp, c->cmd.kp, 1e-5f));
	assert(near(c->ref.kd, c->cmd.kd, 1e-5f));
	assert(near(c->ref.current_lim, 2.0f, 1e-5f));
}

static void test_pp(motor_ctrl_t *c)
{
	unsigned i;
	c->dt = 0.0001f;
	c->fb.pos = 0.0f;
	c->fb.vel = 0.0f;
	c->cmd.pos = 1.0f;
	c->cmd.vel = 2.0f;
	c->cmd.acc = 5.0f;
	c->cmd.dec = 5.0f;
	c->cmd.jerk = 50.0f;
	c->cmd.pp_flags = 0u;
	c->cmd.pp_seq = 1u;
	c->pp.active = 0u;
	for (i = 0; i < 30000u; ++i)
	{
		motor_mode_profile_position_run(c);
		c->fb.pos = c->ref.pos;
		c->fb.vel = c->ref.vel_ff;
	}
	assert(near(c->ref.pos, 1.0f, 0.005f));
	c->cmd.pp_flags = JM_PP_FLAG_RELATIVE | JM_PP_FLAG_S_CURVE;
	c->cmd.pos = 0.5f;
	c->cmd.pp_seq++;
	for (i = 0; i < 40000u; ++i)
	{
		motor_mode_profile_position_run(c);
		c->fb.pos = c->ref.pos;
		c->fb.vel = c->ref.vel_ff;
	}
	assert(near(c->ref.pos, 1.5f, 0.005f));
}

int main(void)
{
	static motor_ctrl_t ctrl;
	static motor_param_t param;
	memset(&ctrl, 0, sizeof(ctrl));
	memset(&param, 0, sizeof(param));
	ctrl.param = &param;
	param.motor_base.max_speed = 10.0f;
	test_jog(&ctrl);
	test_pv(&ctrl);
	test_pt_mit(&ctrl);
	test_pp(&ctrl);
	return 0;
}
