/* Host regression for transition manager mode-switch policy.
 * Build with ctrl_transition.c, ctrl_transition_mgr.c and
 * ctrl_transition_profile.c using the same include paths as test_handoff_modes.c. */
#include "system_state.h"
#include "motor_info.h"
#include <assert.h>
#include <math.h>
#include <string.h>

static unsigned g_tick;

void motor_ctrl_dispatch(motor_ctrl_t *ctrl)
{
	g_tick++;
	switch (ctrl->run_state)
	{
		case RUN_STATE_PROFILE_POSITION:
			ctrl->ref.ctrl_type = REF_CTRL_POSITION;
			ctrl->ref.pos = (float)g_tick * 0.01f;
			ctrl->ref.vel_ff = 2.0f;
			break;
		case RUN_STATE_MIT:
			ctrl->ref.ctrl_type = REF_CTRL_TORQUE;
			ctrl->ref.torque = (g_tick & 1u) ? 0.2f : -0.2f;
			break;
		case RUN_STATE_JOG:
			ctrl->ref.ctrl_type = REF_CTRL_VELOCITY;
			ctrl->ref.vel = ctrl->cmd.vel;
			break;
		case RUN_STATE_VELOCITY:
			ctrl->ref.ctrl_type = REF_CTRL_VELOCITY;
			ctrl->ref.vel = ctrl->cmd.vel;
			break;
		case RUN_STATE_TEST_SWEEP_FREQ:
			ctrl->ref.ctrl_type = REF_CTRL_TORQUE;
			ctrl->ref.torque = 0.5f;
			break;
		default:
			assert(0);
	}
}

void top_fsm_switch(system_state_t *sys, top_fsm_e new_state)
{
	sys->top_state = new_state;
}

static void init_system(system_state_t *sys, motor_param_t *param)
{
	memset(sys, 0, sizeof(*sys));
	memset(param, 0, sizeof(*param));
	param->motor_base.max_speed = 10.0f;
	sys->motor.param = param;
	sys->motor.dt = 0.01f;
	sys->motor.run_state = RUN_STATE_VELOCITY;
	sys->motor.ref.ctrl_type = REF_CTRL_VELOCITY;
	transition_mgr_init(&sys->trans_mgr, sys->motor.dt);
	g_tick = 0u;
}

static void test_dynamic_pp_completes(void)
{
	static system_state_t sys;
	static motor_param_t param;
	init_system(&sys, &param);
	transition_mgr_on_mode_switch(&sys.trans_mgr, RUN_STATE_PROFILE_POSITION,
	                              40u, &sys.motor.ref);
	for (unsigned i = 0u; i < 39u; i++)
	{
		transition_mgr_step(&sys.trans_mgr, &sys);
		assert(sys.motor.run_state == RUN_STATE_VELOCITY);
		assert(sys.trans_mgr.trans.duration == 40u);
		if (i == 0u)
		{
			assert(fabsf(sys.motor.ref.vel_ff - 2.0f) < 1.0e-5f);
			assert(fabsf(sys.motor.ref.pos - 0.01f) < 1.0e-5f);
		}
	}
	transition_mgr_step(&sys.trans_mgr, &sys);
	assert(sys.motor.run_state == RUN_STATE_PROFILE_POSITION);
	assert(sys.trans_mgr.trans.state == TRANSITION_COMPLETED);
	assert(fabsf(sys.motor.ref.pos - 0.4f) < 1.0e-5f);
}

static void test_dynamic_mit_completes(void)
{
	static system_state_t sys;
	static motor_param_t param;
	init_system(&sys, &param);
	sys.trans_mgr.smooth_cfg.torque_rate = 0.0f;
	transition_mgr_on_mode_switch(&sys.trans_mgr, RUN_STATE_MIT, 20u,
	                              &sys.motor.ref);
	for (unsigned i = 0u; i < 20u; i++)
		transition_mgr_step(&sys.trans_mgr, &sys);
	assert(sys.motor.run_state == RUN_STATE_MIT);
	assert(sys.trans_mgr.trans.state == TRANSITION_COMPLETED);
}

static void test_static_target_change_keeps_switch_deadline(void)
{
	static system_state_t sys;
	static motor_param_t param;
	init_system(&sys, &param);
	sys.motor.run_state = RUN_STATE_POSITION;
	sys.motor.ref.ctrl_type = REF_CTRL_POSITION;
	sys.trans_mgr.smooth_cfg.vel_rate = 10000.0f;
	sys.trans_mgr.smooth_cfg.smooth_duration = 1u;
	sys.motor.cmd.vel = 1.0f;
	transition_mgr_on_mode_switch(&sys.trans_mgr, RUN_STATE_VELOCITY,
	                              20u, &sys.motor.ref);
	for (unsigned i = 0u; i < 5u; i++)
		transition_mgr_step(&sys.trans_mgr, &sys);
	sys.motor.cmd.vel = 3.0f;
	transition_mgr_step(&sys.trans_mgr, &sys);
	assert(sys.trans_mgr.trans.duration == 15u);
	assert(sys.motor.run_state == RUN_STATE_POSITION);
	for (unsigned i = 0u; i < 14u; i++)
		transition_mgr_step(&sys.trans_mgr, &sys);
	assert(sys.motor.run_state == RUN_STATE_VELOCITY);
	assert(sys.trans_mgr.trans.state == TRANSITION_COMPLETED);
}

static void test_same_mode_jog_uses_profile(void)
{
	static system_state_t sys;
	static motor_param_t param;
	init_system(&sys, &param);
	sys.motor.run_state = RUN_STATE_JOG;
	sys.motor.cmd.vel = 1.0f;
	sys.motor.cmd.jog_acc = 2.0f;
	sys.motor.cmd.jog_dec = 4.0f;
	transition_mgr_step(&sys.trans_mgr, &sys);
	assert(fabsf(sys.motor.ref.vel - 0.02f) < 1.0e-5f);
	assert(sys.trans_mgr.trans.state == TRANSITION_IDLE);
	sys.motor.cmd.vel = -1.0f;
	transition_mgr_step(&sys.trans_mgr, &sys);
	assert(fabsf(sys.motor.ref.vel) < 1.0e-5f);
	assert(sys.trans_mgr.trans.state == TRANSITION_IDLE);
}

static void test_same_mode_buffer_policy(void)
{
	static system_state_t sys;
	static motor_param_t param;
	init_system(&sys, &param);
	sys.trans_mgr.smooth_cfg.vel_rate = 0.0f;
	sys.motor.cmd.vel = 3.0f;
	transition_mgr_step(&sys.trans_mgr, &sys);
	assert(sys.trans_mgr.trans.state == TRANSITION_IN_PROGRESS);
	assert(sys.trans_mgr.target_run_state == RUN_STATE_VELOCITY);

	init_system(&sys, &param);
	sys.motor.run_state = RUN_STATE_MIT;
	sys.motor.ref.ctrl_type = REF_CTRL_TORQUE;
	transition_mgr_step(&sys.trans_mgr, &sys);
	transition_mgr_step(&sys.trans_mgr, &sys);
	assert(sys.trans_mgr.trans.state == TRANSITION_IDLE);

	init_system(&sys, &param);
	sys.motor.run_state = RUN_STATE_PROFILE_POSITION;
	sys.motor.ref.ctrl_type = REF_CTRL_POSITION;
	sys.trans_mgr.smooth_cfg.pos_thresh = 0.0f;
	transition_mgr_step(&sys.trans_mgr, &sys);
	transition_mgr_step(&sys.trans_mgr, &sys);
	assert(sys.trans_mgr.trans.state == TRANSITION_IDLE);
}

static void test_sweep_zero_duration_policy(void)
{
	static system_state_t sys;
	static motor_param_t param;
	init_system(&sys, &param);
	transition_mgr_on_mode_switch(&sys.trans_mgr, RUN_STATE_TEST_SWEEP_FREQ,
	                              0u, &sys.motor.ref);
	assert(sys.trans_mgr.trans.state == TRANSITION_IN_PROGRESS);
	transition_mgr_step(&sys.trans_mgr, &sys);
	assert(sys.motor.run_state == RUN_STATE_TEST_SWEEP_FREQ);
	assert(sys.trans_mgr.trans.state == TRANSITION_COMPLETED);
}

static void test_moving_target_feedforward(void)
{
	transition_t trans;
	motor_ref_t old_ref = {0};
	motor_ref_t new_ref = {0};
	motor_ref_t mixed_ref;
	old_ref.ctrl_type = REF_CTRL_VELOCITY;
	new_ref.ctrl_type = REF_CTRL_VELOCITY;
	new_ref.vel = 2.0f;
	new_ref.vel_ff = 4.0f;
	new_ref.accel = 1.0f;
	transition_init(&trans);
	transition_start(&trans, 4u, &old_ref, TRANSITION_SHAPE_SCURVE);
	assert(!transition_update(&trans, &new_ref, &mixed_ref, 0.5f));
	assert(fabsf(mixed_ref.vel_ff - 0.625f) < 1.0e-5f);
	assert(fabsf(mixed_ref.accel - 1.28125f) < 1.0e-5f);
}

static void test_softstart_valid_runtime_selection(void)
{
	transition_mgr_t mgr;
	motor_info_t info = {0};
	transition_mgr_init(&mgr, 0.0001f);
	ref_smooth_cfg_t defaults = mgr.smooth_cfg;
	info.blocks.advanced.softstart_valid = 1u;
	info.blocks.advanced.softstart_enable = 0u;
	info.blocks.advanced.softstart_shape = 0u;
	info.blocks.advanced.softstart_duration = 900u;
	info.blocks.advanced.softstart_pos_rate = 1.25f;
	info.blocks.advanced.softstart_vel_rate = 2.5f;
	info.blocks.advanced.softstart_torque_rate = 0.75f;
	info.blocks.advanced.softstart_current_rate = 3.0f;
	transition_mgr_apply_softstart(&mgr, &info);
	assert(!mgr.smooth_cfg.enable && mgr.smooth_cfg.shape == TRANSITION_SHAPE_LINEAR);
	assert(mgr.smooth_cfg.smooth_duration == 900u && mgr.smooth_cfg.pos_rate == 1.25f);
	assert(mgr.smooth_cfg.vel_rate == 2.5f && mgr.smooth_cfg.torque_rate == 0.75f);
	assert(mgr.smooth_cfg.current_rate == 3.0f);
	mgr.trans.state = TRANSITION_IN_PROGRESS;
	mgr.trans.elapsed = 37u;
	mgr.trans.duration = 100u;
	transition_t active = mgr.trans;
	info.blocks.advanced.softstart_valid = 0u;
	transition_mgr_apply_softstart(&mgr, &info);
	assert(mgr.smooth_cfg.enable == defaults.enable && mgr.smooth_cfg.shape == defaults.shape);
	assert(mgr.smooth_cfg.smooth_duration == defaults.smooth_duration);
	assert(mgr.smooth_cfg.pos_rate == defaults.pos_rate && mgr.smooth_cfg.vel_rate == defaults.vel_rate);
	assert(mgr.smooth_cfg.torque_rate == defaults.torque_rate && mgr.smooth_cfg.current_rate == defaults.current_rate);
	assert(mgr.smooth_cfg.pos_thresh == defaults.pos_thresh && mgr.smooth_cfg.vel_thresh == defaults.vel_thresh);
	assert(memcmp(&mgr.trans, &active, sizeof(active)) == 0);
	assert(info.blocks.advanced.softstart_pos_rate == 1.25f);
	info.blocks.advanced.softstart_valid = 1u;
	transition_mgr_apply_softstart(&mgr, &info);
	assert(mgr.smooth_cfg.pos_rate == 1.25f);
	transition_mgr_apply_softstart(NULL, &info);
	transition_mgr_apply_softstart(&mgr, NULL);
}

int main(void)
{
	test_dynamic_pp_completes();
	test_dynamic_mit_completes();
	test_static_target_change_keeps_switch_deadline();
	test_same_mode_jog_uses_profile();
	test_same_mode_buffer_policy();
	test_sweep_zero_duration_policy();
	test_moving_target_feedforward();
	test_softstart_valid_runtime_selection();
	return 0;
}
