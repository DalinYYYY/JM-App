/**
 * @file motor_mode_load_sim.c
 * @brief 对拖台负载模拟模式 (0x60~0x67)
 * @details 本电机作为对拖台的加载电机，输出与被测电机方向相反的制动转矩。
 *          第一版仅实现 0x60 被动恒转矩；0x61~0x67 由本文件公共框架扩展，
 *          app_mode_is_supported 未放行前不可达。
 *          指令参数与运行时状态内聚于 motor_ctrl_t.load_sim，模式进入时经
 *          motor_load_sim_reset 复位，参数热更新不复位相位。
 */
#include "motor_mode.h"
#include <math.h>

/* 加载既受绝对斜率限制，也至少用 80ms 从零建立完整设定值。
 * 仅用固定 5Nm/s 时，0.05Nm 在 10ms 内就满载，低速容易反复咬合。
 * 减载使用绝对斜率；零速/反向的速度包络优先于斜坡，禁止残留驱动力。 */
#define LOAD_SIM_TORQUE_RAMP_NM_S       5.0f
#define LOAD_SIM_TORQUE_BUILD_MS      80.0f

/* 低速方向判定参数。滤波只用于方向判定，不改变 FOC 电流环反馈。 */
#define LOAD_SIM_VEL_FILTER_BW_HZ       10.0f
#define LOAD_SIM_DIR_CONFIRM_MS         50.0f
#define LOAD_SIM_RELEASE_CONFIRM_MS     80.0f

/** @brief 进入负载模拟模式时复位运行时状态，由 run_state_switch 在过渡启动前调用 */
void motor_load_sim_reset(motor_ctrl_t *ctrl)
{
	motor_load_sim_t *ls = &ctrl->load_sim;

	ls->phase_acc = 0u;
	ls->elapsed_ticks = 0u;
	ls->dir_state = 0.0f;
	ls->torque_out = 0.0f;
	ls->vel_filt = isfinite(ctrl->fb.vel) ? ctrl->fb.vel : 0.0f;
	ls->dir_candidate = 0.0f;
	ls->dir_confirm_ticks = 0u;
	ls->release_ticks = 0u;
	ls->vel_prev = ls->vel_filt;
	ls->a_est = 0.0f;
	ls->overload_active = 1u;
	ls->overload_ticks = 0u;
	ls->cooldown_ticks = 0u;
}

/** @brief Backward-Euler first-order low-pass coefficient. */
static float load_filter_alpha(float dt)
{
	float x;

	if (dt <= 0.0f)
		return 1.0f;
	x = 6.28318530718f * LOAD_SIM_VEL_FILTER_BW_HZ * dt;
	return x / (1.0f + x);
}

/** @brief 将负载模式保持时间从 ms 换算为控制拍数。 */
static uint32_t load_time_to_ticks(float time_ms, float dt)
{
	float ticks;

	if (dt <= 0.0f)
		return 1u;
	ticks = (time_ms * 0.001f) / dt;
	if (ticks < 1.0f)
		return 1u;
	return (uint32_t)(ticks + 0.5f);
}

/** @brief 在速度死区之外判断运动方向，死区内返回零。 */
static int load_velocity_sign(float velocity, float threshold)
{
	if (velocity >= threshold)
		return 1;
	if (velocity <= -threshold)
		return -1;
	return 0;
}

/** @brief Update the direction state machine with filtered velocity and time confirmation. */
static void load_update_direction(motor_ctrl_t *ctrl, float velocity, float dead)
{
	motor_load_sim_t *ls = &ctrl->load_sim;
	float enter_threshold = dead;
	float exit_threshold = dead * 0.5f;
	uint32_t confirm_ticks = load_time_to_ticks(LOAD_SIM_DIR_CONFIRM_MS, ctrl->dt);
	uint32_t release_ticks = load_time_to_ticks(LOAD_SIM_RELEASE_CONFIRM_MS, ctrl->dt);
	int current = (ls->dir_state > 0.0f) ? 1 :
		(ls->dir_state < 0.0f) ? -1 : 0;
	int candidate;

	if (current == 0)
	{
		candidate = load_velocity_sign(velocity, enter_threshold);
		ls->release_ticks = 0u;

		if (candidate != (int)ls->dir_candidate)
		{
			ls->dir_candidate = (float)candidate;
			ls->dir_confirm_ticks = 0u;
		}
		if (candidate == 0)
		{
			ls->dir_confirm_ticks = 0u;
		}
		else if (++ls->dir_confirm_ticks >= confirm_ticks)
		{
			ls->dir_state = (float)candidate;
			ls->dir_candidate = 0.0f;
			ls->dir_confirm_ticks = 0u;
		}
		return;
	}

	/* A reversal must remain in the opposite direction for the same
	 * confirmation interval. The torque calculation below forces zero while
	 * this is pending, so the transition always passes through zero torque. */
	candidate = load_velocity_sign(velocity, enter_threshold);
	if (candidate == -current)
	{
		ls->release_ticks = 0u;
		if (ls->dir_candidate != (float)candidate)
		{
			ls->dir_candidate = (float)candidate;
			ls->dir_confirm_ticks = 0u;
		}
		if (++ls->dir_confirm_ticks >= confirm_ticks)
		{
			ls->dir_state = (float)candidate;
			ls->dir_candidate = 0.0f;
			ls->dir_confirm_ticks = 0u;
			ls->release_ticks = 0u;
		}
		return;
	}

	ls->dir_candidate = 0.0f;
	ls->dir_confirm_ticks = 0u;
	if ((current > 0 && velocity < exit_threshold) ||
		(current < 0 && velocity > -exit_threshold))
	{
		if (++ls->release_ticks >= release_ticks)
		{
			ls->dir_state = 0.0f;
			ls->release_ticks = 0u;
		}
	}
	else
	{
		ls->release_ticks = 0u;
	}
}

/** @brief 单值速率限制: 向 target 逼近, 每拍变化量 <= ramp*dt */
static float load_ramp_step(float current, float target, float ramp, float dt)
{
	float delta = target - current;
	float step = ramp * dt;

	if (delta > step)
		return current + step;
	if (delta < -step)
		return current - step;
	return target;
}

/** @brief 速度 <= dead 时无载荷，在 dead~2*dead 之间以 S 曲线恢复负载。 */
static float load_speed_gain(float velocity, float dead)
{
	float x = motor_mode_clamp((velocity - dead) / dead, 0.0f, 1.0f);
	return x * x * (3.0f - 2.0f * x);
}

/**
 * @brief 被动恒转矩 0x60：确认方向后柔和加载，零速和反向优先卸载。
 * 滤波速度负责方向确认，本拍速度负责及时卸载；两者共同约束负载幅值，
 * 防止滤波滞后和转矩斜坡在过零后继续沿旧方向推轴。完整死区与更宽的
 * S 曲线缓冲区避免在方向刚确认或速度微抖时立即恢复满载。
 */
static void load_passive_torque_run(motor_ctrl_t *ctrl)
{
	motor_param_t *p = ctrl->param;
	motor_ref_t *ref = &ctrl->ref;
	motor_load_sim_t *ls = &ctrl->load_sim;
	float peak_t = motor_mode_output_peak_torque(p);
	float dead = p->load_sim_param.load_sim_dead_zone_rad_s;
	float vel;
	float speed_for_load;
	float torque_gain;
	float t_set;
	float limit;
	float ramp = LOAD_SIM_TORQUE_RAMP_NM_S;
	float target;

	if (!isfinite(dead) || dead <= 0.0f)
		dead = 0.5f;
	/* Existing motor-parameter dead zone is motor-side; feedback is joint-side. */
	dead /= motor_mode_gear_ratio(p);

	/* 无效反馈不能沿用滤波器旧方向；恢复后重新进行方向确认。 */
	vel = ctrl->fb.vel;
	if (!isfinite(vel) || !isfinite(ctrl->dt) || ctrl->dt <= 0.0f)
	{
		ls->vel_filt = 0.0f;
		ls->dir_state = 0.0f;
		ls->dir_candidate = 0.0f;
		ls->dir_confirm_ticks = 0u;
		ls->release_ticks = 0u;
		ls->torque_out = 0.0f;
		goto publish;
	}
	/* 滤波仅用于加载与方向确认，不得延迟本拍速度触发的卸载。 */
	if (!isfinite(ls->vel_filt))
		ls->vel_filt = vel;
	ls->vel_filt += load_filter_alpha(ctrl->dt) * (vel - ls->vel_filt);
	load_update_direction(ctrl, ls->vel_filt, dead);

	ls->elapsed_ticks++;

	/* 沿已确认方向投影；任一速度为零/反向时增益即为零。
	 * 采用两者较小值，加载等待滤波器，减载跟随本拍反馈。 */
	speed_for_load = ls->dir_state * ls->vel_filt;
	if (ls->dir_state * vel < speed_for_load)
		speed_for_load = ls->dir_state * vel;
	torque_gain = load_speed_gain(speed_for_load, dead);
	if (!isfinite(peak_t) || peak_t < 0.0f)
		peak_t = 0.0f;
	t_set = isfinite(ls->t_set) ? motor_mode_clamp(ls->t_set, 0.0f, peak_t) : 0.0f;
	target = -ls->dir_state * t_set * torque_gain;
	if (fabsf(target) > fabsf(ls->torque_out))
	{
		float build_rate = t_set / (LOAD_SIM_TORQUE_BUILD_MS * 0.001f);
		if (build_rate < ramp)
			ramp = build_rate;
	}
	ls->torque_out = load_ramp_step(ls->torque_out, target, ramp, ctrl->dt);

	/* 热更新允许转矩平滑减小，但不能突破当前速度包络或峰值限幅。
	 * 在斜坡之后限幅，保证低速/换向时旧转矩不会继续驱动。 */
	limit = fabsf(ls->torque_out);
	if (t_set > limit)
		limit = t_set;
	limit = motor_mode_clamp(limit, 0.0f, peak_t) * torque_gain;
	if (ls->dir_state > 0.0f)
		ls->torque_out = motor_mode_clamp(ls->torque_out, -limit, 0.0f);
	else
		ls->torque_out = motor_mode_clamp(ls->torque_out, 0.0f, limit);

publish:
	ref->pos_profile = MOTOR_PID_PROFILE_POSITION;
	ref->vel_profile = MOTOR_PID_PROFILE_VELOCITY;
	ref->ctrl_type = REF_CTRL_TORQUE;
	ref->torque = ls->torque_out;
	ref->torque_ff = 0.0f;
}

/** @brief 根据选定负载模型生成受限的输出轴力矩参考。 */
void motor_mode_load_sim_run(motor_ctrl_t *ctrl)
{
	switch (ctrl->run_state)
	{
		case RUN_STATE_PASSIVE_TORQUE:
			load_passive_torque_run(ctrl);
			break;

		default:
			/* 0x61~0x67，当前不可达 */
			ctrl->ref.ctrl_type = REF_CTRL_IDLE;
			break;
	}
}
