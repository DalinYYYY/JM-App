/**
 * @file        cascade_control.c
 * @brief       三环级联控制算法层实现（PID 经 motor_pid_profile 统一封装）
 *
 * @author      yangsl
 * @version     1.0
 * @date        2026-06-11
 *
 * @copyright   Copyright (c) 2026 RuidiculousTech.co, Ltd. All rights reserved.
 *
 * @note        本文件遵循《嵌入式C代码规范V1.0》开发
 */

#include "cascade_control.h"
#include "motor_speed_limit.h"
#include "motor_loop_config.h" /* MOTOR_LOOP_POS_DEADBAND_EN: 位置误差死区开关 */
#include "friction_comp.h"     /* friction_comp_current: 摩擦前馈（模块内可裁剪） */
#include "cogging_comp.h"      /* cogging_comp_current: 齿槽前馈（模块内可裁剪） */
#include "fault_manager.h"     /* fault_mgr_get_derate: 故障降功率系数 */
#include <math.h>
#include <string.h>

#define DERATE_MAX_CURRENT_A 20.0f

/** @brief 将标量限制在给定上下界内。 */
static float clamp(float value, float min, float max)
{
	if (value < min)
		return min;
	if (value > max)
		return max;
	return value;
}

/** @brief 快速绝对值（避免引入 math.h） */
static float abs_f(float x)
{
	return (x >= 0.0f) ? x : -x;
}

/** @brief 无运动前馈的位置参考按静止定位处理，换向零速拍仍由加速度识别。 */
static bool cascade_position_reference_stationary(const motor_ref_t *ref)
{
	return ref->vel_ff == 0.0f && ref->accel == 0.0f;
}

/** @brief 初始化级联控制器 */
void cascade_control_init(cascade_ctrl_t *c, motor_param_t *param, float dt_pos, float dt_vel)
{
	memset(c, 0, sizeof(cascade_ctrl_t));

	c->param = param;
	c->dt_pos = dt_pos;
	c->dt_vel = dt_vel;
	c->last_ctrl_type = REF_CTRL_IDLE;
	c->last_pos_profile = MOTOR_PID_PROFILE_POSITION;
	c->last_vel_profile = MOTOR_PID_PROFILE_VELOCITY;

	motor_pid_profile_init_state(&c->pid_pos);
	motor_pid_profile_init_state(&c->pid_vel);
}

/** @brief 复位级联控制器（清零所有外环积分与状态） */
void cascade_control_reset(cascade_ctrl_t *c)
{
	motor_pid_profile_reset_state(&c->pid_pos);
	motor_pid_profile_reset_state(&c->pid_vel);
	cascade_control_reset_torque_speed(c);
	c->vel_setpoint = 0.0f;
	c->pos_in_deadband = 0u;
	c->last_ctrl_type = REF_CTRL_IDLE;
}

/** @brief 扭矩限速与普通速度环分别保存积分，禁止跨方向/模式残留。 */
void cascade_control_reset_torque_speed(cascade_ctrl_t *c)
{
	c->torque_speed_integral = 0.0f;
	c->torque_speed_direction = 0;
	c->torque_fast_history[0] = c->torque_fast_history[1] = 0.0f;
	c->torque_fast_valid = 0u;
}

/**
 * @brief 在错峰位置/速度拍中首次看到新参考时，准备新入环 PID。
 * @details 位置 PID 只预装载速度前馈之外的部分；速度/位置模式共用的
 *          速度 PI 保留状态。初始化必须早于位置计算，后续速度拍不得
 *          再覆盖位置拍刚生成的 vel_setpoint。
 */
static void cascade_bumpless_preload(cascade_ctrl_t *c, const motor_ref_t *ref, const cascade_fb_t *fb)
{
	bool velocity_was_active = (c->last_ctrl_type == REF_CTRL_POSITION ||
	                            c->last_ctrl_type == REF_CTRL_VELOCITY);
	if (ref->ctrl_type == REF_CTRL_POSITION &&
	    (c->last_ctrl_type != REF_CTRL_POSITION || ref->pos_profile != c->last_pos_profile))
	{
		float vel_ff = ref->vel_ff * c->param->position_loop.velocity_ff_gain;
		float vel_now = velocity_was_active ? c->vel_setpoint : fb->vel;
		motor_pid_profile_preload(&c->pid_pos, ref->pos_profile, vel_now - vel_ff, fb->pos);
		c->vel_setpoint = vel_now; /* 首个位置拍之前继续已有速度目标。 */
		c->pos_in_deadband = 0u;
	}
	if ((ref->ctrl_type == REF_CTRL_POSITION || ref->ctrl_type == REF_CTRL_VELOCITY) &&
	    (!velocity_was_active || ref->vel_profile != c->last_vel_profile))
		motor_pid_profile_preload(&c->pid_vel, ref->vel_profile, fb->iq, fb->vel);
	if (ref->ctrl_type != REF_CTRL_TORQUE || c->last_ctrl_type != REF_CTRL_TORQUE ||
	    ref->vel_profile != c->last_vel_profile)
		cascade_control_reset_torque_speed(c);
	c->last_ctrl_type = ref->ctrl_type;
	c->last_pos_profile = ref->pos_profile;
	c->last_vel_profile = ref->vel_profile;
}

/** @brief 运行位置环（输出速度设定，写入 c->vel_setpoint） */
void cascade_control_run_position(cascade_ctrl_t *c, const motor_ref_t *ref, const cascade_fb_t *fb)
{
	if (ref->ctrl_type != REF_CTRL_POSITION)
		return;
	cascade_bumpless_preload(c, ref, fb);

	/* Joint-coordinate soft limits have already been applied by motor_loop. */
	float pos_ref = ref->pos;

#if (MOTOR_LOOP_POS_DEADBAND_EN)
	/* 电机侧位置误差死区（带迟滞）: 带内 vel_sp=0，速度环主动刹停。
	 * 默认保留抵抗静态载荷所需的速度积分；可选泄漏由配置显式开启。
	 * 位置 profile 为纯 P（ki=0）, 跳过计算无状态残留。
	 * 迟滞退出: 无迟滞时噪声/齿槽使误差在边界来回穿越, 每次出界触发一次
	 * 全增益位置环打击, 形成边界极限环（周期性"嗒"声）。 */
	float abs_err = abs_f(pos_ref - fb->pos);
	/* 运动轨迹/POSITION_VELOCITY 的小误差意味着跟踪良好，不能刹停。
	 * 换向零速拍由非零 accel 识别；终点 vel_ff/accel 均为零才允许保持。 */
	bool stationary_ref = cascade_position_reference_stationary(ref);
	if (!stationary_ref)
	{
		c->pos_in_deadband = 0u;
	}
	else if (c->pos_in_deadband)
	{
		if (abs_err < MOTOR_LOOP_POS_DEADBAND_HYS_RAD)
		{
			c->vel_setpoint = 0.0f;
			if (MOTOR_LOOP_VEL_INT_LEAK_TAU > 0.0f)
				c->pid_vel.integral *= MOTOR_LOOP_VEL_INT_LEAK_TAU / (MOTOR_LOOP_VEL_INT_LEAK_TAU + c->dt_pos);
			return;
		}
		c->pos_in_deadband = 0u; /* 超出迟滞阈值, 恢复位置环出力 */
	}
	else if (abs_err < MOTOR_LOOP_POS_DEADBAND_RAD)
	{
		c->pos_in_deadband = 1u;
		c->vel_setpoint = 0.0f;
		if (MOTOR_LOOP_VEL_INT_LEAK_TAU > 0.0f)
			c->pid_vel.integral *= MOTOR_LOOP_VEL_INT_LEAK_TAU / (MOTOR_LOOP_VEL_INT_LEAK_TAU + c->dt_pos);
		return;
	}
#endif

	// 位置环：位置误差 → 速度设定（motor_pid_profile 内部已按 max_speed 限幅）
	float vel_sp = motor_pid_profile_calculate(&c->pid_pos, ref->pos_profile, pos_ref, fb->pos, c->dt_pos);

	// 叠加速度前馈
	vel_sp += ref->vel_ff * (c->param)->position_loop.velocity_ff_gain;

	// 速度限幅
	c->vel_setpoint = clamp(vel_sp, -(c->param)->motor_base.max_speed, (c->param)->motor_base.max_speed);
}

/** @brief 按本拍实际电流上限运行速度 PI，避免外层截断后仍按峰值电流积分。 */
static float cascade_velocity_calculate(cascade_ctrl_t *c, motor_pid_profile_id_e id,
	float target, float actual, float feedforward, float current_limit)
{
	const pid_param_t *profile = motor_pid_profile_get(id);
	if (profile == NULL || current_limit <= 0.0f)
	{
		motor_pid_profile_reset_state(&c->pid_vel);
		return 0.0f;
	}
	/* PID profile 由协议维护；使用局部限幅副本，不改动配置和持久化值。 */
	pid_param_t limited = *profile;
	if (limited.output_limit > current_limit)
		limited.output_limit = current_limit;
	if (limited.integral_limit > limited.output_limit)
		limited.integral_limit = limited.output_limit;
	/* 降额或运行期限流缩小时，已有积分也必须立即服从新边界。 */
	c->pid_vel.integral = clamp(c->pid_vel.integral, -limited.integral_limit, limited.integral_limit);
	return pid_core_calculate_with_ff(&c->pid_vel, &limited, target, actual,
		feedforward, c->dt_vel);
}

/** @brief 限速增益不随扭矩请求放大；有效惯量进一步限制响应带宽。 */
static float cascade_speed_limit_gain(const cascade_ctrl_t *c, const motor_ref_t *ref,
	float max_speed, float current_limit)
{
	const pid_param_t *profile = motor_pid_profile_get(ref->vel_profile);
	float gain = current_limit / (0.25f * max_speed);
	if (profile != NULL && motor_speed_limit_is_finite(profile->kp) && profile->kp > 0.0f && profile->kp < gain)
		gain = profile->kp;
	if (motor_speed_limit_is_finite(c->param->motor_base.inertia) && c->param->motor_base.inertia > 0.0f &&
	    motor_speed_limit_is_finite(c->param->motor_base.kt) && c->param->motor_base.kt > 0.0f)
	{
		/* 10 ms 机械响应时间，避免用空载小惯量放大限速环带宽。 */
		float model_gain = c->param->motor_base.inertia / (c->param->motor_base.kt * 0.010f);
		if (model_gain < gain) gain = model_gain;
	}
	return gain;
}

/**
 * @brief 扭矩指令限制驱动电流，限速 PI 在该范围内消除带载静差。
 * @note 低于限速且 PI 饱和时保持请求扭矩；零请求/反向制动不转成稳速驱动。
 *       速度 Kp 沿用保守增益上界，Ki 取速度 profile 并限制积分时间不少于 50 ms。
 *       积分使用滤波速度，比例阻尼使用三拍中值快速速度，避免 max 选值整流。
 *       快速测速同时约束超速包络：中值剔除单拍
 *       尖峰，2%带外连续减扭，3%带外制动；下游限幅通过回算退积分，禁止
 *       阈值处清零积分造成满幅电流跳变。普通电流模式保留原包络。
 */
static float cascade_torque_speed_limit(cascade_ctrl_t *c, const motor_ref_t *ref,
	const cascade_fb_t *fb, float request, float limit, float peak_i)
{
	const pid_param_t *profile = motor_pid_profile_get(ref->vel_profile);
	float gain = cascade_speed_limit_gain(c, ref, limit, peak_i);
	float ki = profile != NULL ? profile->ki : 0.0f;
	float direction, speed, fast, error, requested, proportional, candidate, output, band;
	float a, b, guard_speed, ceiling, upper, tracking;
	int8_t sign;
	int preload;
	if (!motor_speed_limit_is_finite(request) || !motor_speed_limit_is_finite(fb->vel_fast) ||
	    !motor_speed_limit_is_finite(fb->iq) || !motor_speed_limit_is_finite(peak_i) || peak_i <= 0.0f ||
	    !motor_speed_limit_is_finite(gain) || gain <= 0.0f ||
	    !motor_speed_limit_is_finite(ki) || ki < 0.0f ||
	    !motor_speed_limit_is_finite(c->torque_speed_integral) ||
	    !motor_speed_limit_is_finite(c->dt_vel) || c->dt_vel <= 0.0f || request == 0.0f)
	{
		cascade_control_reset_torque_speed(c);
		return 0.0f;
	}
	sign = request > 0.0f ? 1 : -1;
	direction = (float)sign;
	speed = direction * fb->vel;
	fast = direction * fb->vel_fast;
	/* 换向用当前角差方向，避免 PLL 旧方向把制动反转为驱动。 */
	if ((speed > 0.0f && fast < 0.0f) || (speed < 0.0f && fast > 0.0f))
	{
		if (fast <= 0.0f)
		{
			cascade_control_reset_torque_speed(c);
			return request;
		}
		speed = fast; /* PLL 尚未转向；快速反馈仍能限制真正的同向超速。 */
	}
	if (speed <= 0.0f && fast <= 0.0f)
	{
		cascade_control_reset_torque_speed(c);
		return request;
	}
	if (speed <= 0.0f) speed = fast;

	requested = direction * request;
	error = limit - speed;
	preload = c->torque_speed_direction != sign;
	if (preload)
		c->torque_fast_valid = 0u;
	/* 三拍中值用于比例阻尼和快速后备；初次进入不延迟真实超速的制动。 */
	if (!c->torque_fast_valid)
	{
		c->torque_fast_history[0] = c->torque_fast_history[1] = fast;
		c->torque_fast_valid = 1u;
	}
	a = c->torque_fast_history[0];
	b = c->torque_fast_history[1];
	c->torque_fast_history[1] = a;
	c->torque_fast_history[0] = fast;
	if (a > b) { float swap = a; a = b; b = swap; }
	guard_speed = fast < a ? a : (fast > b ? b : fast);
	/* 比例项保留快速机械阻尼；积分不跟随角差测速的高频纹波。
	 * 首拍角差测速为零时回落 PLL，避免人为生成满幅驱动。 */
	proportional = gain * (limit - (guard_speed > 0.0f ? guard_speed : speed));
	if (preload)
	{
		c->torque_speed_integral = clamp(direction * fb->iq - proportional, 0.0f, requested);
		c->torque_speed_direction = sign;
	}
	if (speed > guard_speed) guard_speed = speed;
	/* 连续后备包络：带内不削减保持电流，外侧半带线性降到零，再进入制动。
	 * 独立快速故障仍使用未经此滤波的原始测速及原有门限。 */
	band = 0.02f * limit;
	if (band < 0.05f) band = 0.05f;
	if (band > 0.1f * limit) band = 0.1f * limit;
	ceiling = requested;
	if (guard_speed > limit + band)
	{
		float remaining = limit + 1.5f * band - guard_speed;
		ceiling = remaining >= 0.0f ? requested * remaining / (0.5f * band) : gain * remaining;
		ceiling = clamp(ceiling, -peak_i, requested);
	}
	upper = ceiling < requested ? ceiling : requested;

	if (ki > gain / 0.050f) ki = gain / 0.050f;
	/* 命令减小、限流或降额必须立即收紧已有积分；Ki=0 明确关闭积分。 */
	c->torque_speed_integral = ki > 0.0f ? clamp(c->torque_speed_integral, 0.0f, requested) : 0.0f;
	candidate = clamp(c->torque_speed_integral + ki * error * c->dt_vel, 0.0f, requested);
	output = proportional + candidate;
	/* 按本拍非对称电流边界抗饱和，堵转时不蓄积隐藏的加速电流。 */
	if (!((output > upper && error > 0.0f) || (output < -peak_i && error < 0.0f)))
		c->torque_speed_integral = candidate;
	output = proportional + c->torque_speed_integral;
	/* 对快速后备造成的实际执行约束回算，5 ms 退饱和；不用阈值清零积分。 */
	tracking = clamp(output, -peak_i, upper) - output;
	if (ki > 0.0f && tracking < 0.0f)
		c->torque_speed_integral = clamp(c->torque_speed_integral +
			(c->dt_vel / (0.005f + c->dt_vel)) * tracking, 0.0f, requested);
	output = clamp(proportional + c->torque_speed_integral, -peak_i, upper);
	return direction * output;
}

/** @brief 运行速度环 + 入环分发，输出 dq 电流参考 */
void cascade_control_run(cascade_ctrl_t *c, const motor_ref_t *ref, const cascade_fb_t *fb, cascade_out_t *out)
{
	motor_param_t *p = c->param;
	float kt = (p)->motor_base.kt;
	float max_speed = motor_speed_limit_effective(p->motor_base.max_speed, ref->speed_lim);
	out->id_ref = 0.0f;
	out->iq_ref = 0.0f;
	if (max_speed <= 0.0f || !motor_speed_limit_is_finite(fb->vel))
	{
		cascade_control_reset(c);
		return;
	}
	/* 降功率时保留原有较低的限幅，电流参考最高 20 A。 */
	float derate = fault_mgr_get_derate();
	float peak_i = p->motor_base.peak_current * derate;
	if (derate < 1.0f && peak_i > DERATE_MAX_CURRENT_A)
		peak_i = DERATE_MAX_CURRENT_A;
	if ((ref->ctrl_type == REF_CTRL_VELOCITY || ref->ctrl_type == REF_CTRL_TORQUE) &&
	    ref->current_lim > 0.0f &&
	    ref->current_lim < peak_i)
		peak_i = ref->current_lim;

	// 入环层级或配置文件变化：先做无扰预装载（仅闭环模式需要）
	cascade_bumpless_preload(c, ref, fb);

	switch (ref->ctrl_type)
	{
		// 位置模式：使用位置环输出的速度设定跑速度环（叠加摩擦/齿槽前馈）
		case REF_CTRL_POSITION:
		{
			/* 位置拍与速度拍错峰；热修改上限或切换预装载后仍须最终限幅。 */
			c->vel_setpoint = clamp(c->vel_setpoint, -max_speed, max_speed);
			/* 静止定位（含死区外的小误差纠偏）由 PI 提供保持/纠偏电流。
			 * 按微动速度施加摩擦前馈会削弱制动，不能只在死区内关掉后
			 * 又在退出边界恢复约 Tf/Kt 的电流。运动轨迹保留原前馈。 */
			float iq_ff = 0.0f;
			if (!cascade_position_reference_stationary(ref))
				iq_ff = friction_comp_current(kt, (p)->position_loop.friction_coulomb, (p)->position_loop.friction_viscous, fb->vel);
			iq_ff += cogging_comp_current(fb->mech_single_rad, (p)->position_loop.cogging_comp_enable, (p)->position_loop.cogging_comp_gain);
			float iq = cascade_velocity_calculate(c, ref->vel_profile, c->vel_setpoint, fb->vel, iq_ff, peak_i);
			out->iq_ref = clamp(iq, -peak_i, peak_i);
			break;
		}

		// 速度模式：速度环 + 前馈（前馈以电流形式叠加）
		case REF_CTRL_VELOCITY:
		{
			/* 模式入口之后还有平滑/跨模式锚定，最终参考不能越过上限。 */
			c->vel_setpoint = clamp(ref->vel, -max_speed, max_speed);
			/* 力矩前馈(N·m→A) + 惯量加速度前馈(accel_ff_gain=J/Kt)。
			 * accel 为解析参考加速度(PV斜坡/过渡导数/扫频)，无差分噪声；
			 * 前馈在环外叠加，不改变环路特征方程，经 calculate_with_ff
			 * 统一限幅+抗饱和。
			 * 惯量前馈经 MOTOR_LOOP_VEL_ACCEL_FF_ENABLE 门控: 空载速度闭环
			 * 失稳问题排查期间默认关闭, 见 motor_loop_config.h。 */
			float iq_ff = 0.0f;
			if (kt > 0.0f)
				iq_ff += ref->torque_ff / kt;
#if (MOTOR_LOOP_VEL_ACCEL_FF_ENABLE)
			iq_ff += p->position_loop.accel_ff_gain * ref->accel;
#endif
			iq_ff += friction_comp_current(kt, (p)->position_loop.friction_coulomb, (p)->position_loop.friction_viscous, fb->vel);
			iq_ff += cogging_comp_current(fb->mech_single_rad, (p)->position_loop.cogging_comp_enable, (p)->position_loop.cogging_comp_gain);
			float iq = cascade_velocity_calculate(c, ref->vel_profile, c->vel_setpoint, fb->vel, iq_ff, peak_i);
			out->iq_ref = clamp(iq, -peak_i, peak_i);
			break;
		}

		// 力矩模式：请求约束驱动电流，独立限速 PI 在达到扭矩上限前稳速
		case REF_CTRL_TORQUE:
			out->iq_ref = (kt > 0.0f) ? clamp(ref->torque / kt, -peak_i, peak_i) : 0.0f;
			out->iq_ref = cascade_torque_speed_limit(c, ref, fb, out->iq_ref, max_speed, peak_i);
			break;

		// 电流模式：直接使用 dq 电流参考，跳过全部外环
		case REF_CTRL_CURRENT:
		{
			out->id_ref = clamp(ref->id, -peak_i, peak_i);
			out->iq_ref = clamp(ref->iq, -peak_i, peak_i);
			out->iq_ref = motor_speed_limit_govern(out->iq_ref, fb->vel, fb->vel_fast, max_speed,
				cascade_speed_limit_gain(c, ref, max_speed, peak_i), peak_i);
			/* 两轴同时有给定时，合成电流也必须符合降功率限幅。 */
			if (derate < 1.0f)
			{
				float current_sq = out->id_ref * out->id_ref + out->iq_ref * out->iq_ref;
				if (current_sq > peak_i * peak_i)
				{
					float scale = peak_i / sqrtf(current_sq);
					out->id_ref *= scale;
					out->iq_ref *= scale;
				}
			}
			break;
		}

		// 开环电压 / 占空比：电流参考置零，由电流环以电压直通模式处理
		case REF_CTRL_VOLTAGE:
		case REF_CTRL_DUTY:
		case REF_CTRL_IDLE:
		default: break;
	}
}
