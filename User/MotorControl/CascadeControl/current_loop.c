/**
 * @file        current_loop.c
 * @brief       FOC 电流环控制模块实现
 *
 * @author      yangsl
 * @version     1.0
 * @date        2026-06-11
 *
 * @copyright   Copyright (c) 2026 RuidiculousTech.co, Ltd. All rights reserved.
 *
 * @note        本文件遵循《嵌入式C代码规范V1.0》开发
 *              电流环 PI 使用 motor_pid_profile（MOTOR_PID_PROFILE_CURRENT_D / _Q）。
 *              底层链路（Clarke/Park/反Park/SVPWM/PWM）复用 dev_motor 的 foc 与
 *              half_bridge 接口，调用方式参考 foc_current_control.c。
 */

#include "current_loop.h"
#include "motor_pid_profile.h"
#include "foc_core.h"
#include "motor_loop_config.h"
#include "motor_speed_limit.h"
#include "fault_manager.h"
#include "dev_dwt_counter.h"
#include "runtime_param.h" /* SYS_TIMER_RECORD_ 打点索引 */
#include "current_sample_window.h"
#include <math.h>
#include <string.h>
#if MOTOR_LOOP_ENABLE_DEV_DRIVER
#include "dev_power_monitor.h" /* 真实电机：SVPWM 归一化用 Vbus */
#endif

/** @brief 判断浮点是否为有限值(排除 NaN/Inf)，异常时走安全输出路径 */
static int cur_float_is_finite(float value)
{
	uint32_t bits;
	memcpy(&bits, &value, sizeof(bits));
	return (bits & 0x7F800000u) != 0x7F800000u;
}

/** @brief 补偿后总电压按 SVPWM 全电角度线性区等比限幅；未饱和不做开方。 */
static float cur_loop_bus_voltage_scale(float ud, float uq, float vbus)
{
	float limit = vbus * ONE_BY_SQRT3;
	float norm_sq;
	if (!cur_float_is_finite(ud) || !cur_float_is_finite(uq))
		return 1.0f; /* 保留非法值，由输出前的统一检查关闭 PWM。 */
	norm_sq = ud * ud + uq * uq;
	if (cur_float_is_finite(norm_sq))
	{
		if (norm_sq <= limit * limit)
			return 1.0f;
		return limit / sqrtf(norm_sq);
	}
	/* 有限但极大的指令可能在平方时溢出，缩放后求模以保持限幅方向。 */
	{
		float d_abs = ud < 0.0f ? -ud : ud;
		float q_abs = uq < 0.0f ? -uq : uq;
		float peak = d_abs > q_abs ? d_abs : q_abs;
		float d = ud / peak;
		float q = uq / peak;
		float scale = (limit / peak) / sqrtf(d * d + q * q);
		return scale < 1.0f ? scale : 1.0f;
	}
}

/** @brief 两相可测窗口与电压矢量限幅共同参与抗积分饱和。 */
static float cur_loop_voltage_scale(cur_loop_t *cl, float ud, float uq, float vbus)
{
	float scale = cur_loop_bus_voltage_scale(ud, uq, vbus);
#if MOTOR_LOOP_ENABLE_DEV_DRIVER && defined(PHASE_CURRENT_RECONSTRUCT_EN) && PHASE_CURRENT_RECONSTRUCT_EN
	if (cl->motor->phase_current.reconstruction_active &&
	    cur_float_is_finite(ud) && cur_float_is_finite(uq))
	{
		foc_t *foc = &cl->motor->foc;
		float sample_theta = foc->Theta;
		float sample_sin = foc->foc_sin, sample_cos = foc->foc_cos;
		float theta = foc->Theta + cl->motor->motor_param.slide_rad_s *
			(float)cl->param->motor_base.pole_pairs * FOC_ELE_ANGLE_LEAD_CYCLES * cl->dt;
		/* 临时计算将来电压方向，随后完整恢复采样角缓存，避免最终逆Park二次超前。 */
		foc->set_udq(foc, ud * scale, uq * scale);
		foc_inverse_park_at_angle(foc, theta);
		const dev_phase_current_t *pc = &cl->motor->phase_current;
#if defined(PHASE_CURRENT_COMMON_WINDOW_EN) && PHASE_CURRENT_COMMON_WINDOW_EN
		scale *= current_sample_voltage_scale_per_phase(foc->u_alphaBeta.alpha, foc->u_alphaBeta.beta,
			vbus, pc->minimum_duty_phase, pc->next_pwm_phase_mask);
#else
		scale *= current_sample_voltage_scale_per_phase(foc->u_alphaBeta.alpha, foc->u_alphaBeta.beta,
			vbus, pc->minimum_duty_phase, 7u);
#endif
		foc->Theta = sample_theta;
		foc->foc_sin = sample_sin;
		foc->foc_cos = sample_cos;
	}
#else
	(void)cl;
#endif
	return scale;
}

/** @brief 总电压饱和时，保持仍向约束外推进的积分，反向退积分正常执行。 */
static float cur_loop_hold_outward_integral(
	pid_state_t *state, const pid_state_t *before,
	motor_pid_profile_id_e profile, float target, float actual, float dt,
	float total_voltage, float pi_voltage)
{
	const pid_param_t *param = motor_pid_profile_get(profile);
	float delta = state->integral - before->integral;
	if (param != NULL && (param->flags & PID_FLAG_ANTI_WINDUP) != 0u &&
		((total_voltage > 0.0f && delta > 0.0f) ||
		 (total_voltage < 0.0f && delta < 0.0f)))
	{
		/* 恢复完整状态后重算本拍，保证 P/D、输出滤波及 prev_* 只推进一次。 */
		*state = *before;
		return pid_core_calculate_with_ff_conditional(state, param, target, actual,
			0.0f, dt, false);
	}
	return pi_voltage;
}

/** @brief 占空比[0,1] → TIM 比较寄存器值，越界/非法输入钳位到安全值 */
static uint32_t cur_pwm_compare(float duty)
{
	if (!cur_float_is_finite(duty))
		return 0u;
	if (duty <= 0.0f)
		return 0u;
	if (duty >= 1.0f)
		return PWM_PERIOD;
	return (uint32_t)(PWM_PERIOD * duty);
}

#if MOTOR_LOOP_ENABLE_DEV_DRIVER && defined(PHASE_CURRENT_RECONSTRUCT_EN) && PHASE_CURRENT_RECONSTRUCT_EN
/**
 * @brief 无效电流采样拍的安全续行输出：不推进 PI，输出反电势匹配的滑行电压。
 * @details 静止或窗口参数未知时回退 50%/50%/50% 零线电压；高速且磁链有效时输出
 *          we*flux 经母线圆和采样窗口缩放后的 q 轴电压，避免零矢量等效三相短路制动
 *          产生 -we*flux/Lq 的反向电流尖峰，同时保证下一拍重新打开可测窗口。
 */
static void cur_loop_output_safe_recovery_pwm(cur_loop_t *cl)
{
	dev_motor_t *m = cl->motor;
	const dev_phase_current_t *pc = &m->phase_current;
	float vbus = dev_power_monitor.vbus;
	float omega = m->motor_param.slide_rad_s;
	float flux = cl->param->motor_base.flux;
	float theta_sample = (m->foc.ele_radian_callback != NULL) ?
		m->foc.ele_radian_callback() : m->motor_param.ele_radian;

	if (!cur_float_is_finite(vbus))
	{
		m->half_bridge.set_3pwm(&m->half_bridge, 0u, 0u, 0u);
		return;
	}
	if (vbus < 1.0f)
		vbus = 1.0f;
	cl->diag_vbus = vbus;

	if (pc->pwm_sample_known && pc->minimum_duty < 0.5f &&
	    cur_float_is_finite(omega) && cur_float_is_finite(flux) && flux > 0.0f &&
	    cur_float_is_finite(theta_sample))
	{
		float we = (float)cl->param->motor_base.pole_pairs * omega;
		float theta = theta_sample + we * FOC_ELE_ANGLE_LEAD_CYCLES * cl->dt;
		float uq_safe = we * flux;
		if (cur_float_is_finite(uq_safe) && cur_float_is_finite(theta) && uq_safe != 0.0f)
		{
			float scale = cur_loop_bus_voltage_scale(0.0f, uq_safe, vbus);
			uint8_t recovery_mask = 7u;
#if defined(PHASE_CURRENT_COMMON_WINDOW_EN) && PHASE_CURRENT_COMMON_WINDOW_EN
			recovery_mask = pc->next_pwm_phase_mask;
#endif
			m->foc.set_udq(&m->foc, 0.0f, uq_safe * scale);
			foc_inverse_park_at_angle(&m->foc, theta);
			scale *= current_sample_voltage_scale_per_phase(
				m->foc.u_alphaBeta.alpha, m->foc.u_alphaBeta.beta,
				vbus, pc->minimum_duty_phase, recovery_mask);
			uq_safe *= scale;
			if (cur_float_is_finite(uq_safe))
			{
				cl->diag_uq_bemf = uq_safe;
				cl->diag_uq = uq_safe;
				m->foc.set_udq(&m->foc, 0.0f, uq_safe / vbus);
				foc_inverse_park_at_angle(&m->foc, theta);
				m->foc.pfsvpwm(&m->foc);
				if (cur_float_is_finite(m->foc.svpwm.ta) &&
				    cur_float_is_finite(m->foc.svpwm.tb) &&
				    cur_float_is_finite(m->foc.svpwm.tc))
				{
					m->half_bridge.set_3pwm(&m->half_bridge,
						cur_pwm_compare(m->foc.svpwm.ta),
						cur_pwm_compare(m->foc.svpwm.tb),
						cur_pwm_compare(m->foc.svpwm.tc));
					return;
				}
			}
		}
	}

	m->half_bridge.set_3pwm(&m->half_bridge, (uint32_t)(0.5f * PWM_PERIOD),
		(uint32_t)(0.5f * PWM_PERIOD), (uint32_t)(0.5f * PWM_PERIOD));
}
#endif

/** @brief 清除已经失效的 PI/补偿电压诊断，不改变控制参数。 */
static void cur_loop_clear_diagnostics(cur_loop_t *cl)
{
	cl->diag_ud_pi = 0.0f;
	cl->diag_uq_pi = 0.0f;
	cl->diag_ud_cross = 0.0f;
	cl->diag_uq_bemf = 0.0f;
	cl->diag_ud = 0.0f;
	cl->diag_uq = 0.0f;
	cl->diag_omega_mech = 0.0f;
	cl->diag_vbus = 0.0f;
	cl->diag_config = 0.0f;
}

/** @brief 初始化电流环 */
void cur_loop_init(cur_loop_t *cl, dev_motor_t *motor, motor_param_t *param, float dt)
{
	cur_loop_clear_diagnostics(cl);
	cl->protection_fault = 0u;
	cl->protection_value = 0.0f;
	cl->current_excess_time = cl->overcurrent_time = cl->overspeed_time = 0.0f;
	cl->motor = motor;
	cl->param = param;
	cl->dt = dt;

	motor_pid_profile_init_state(&cl->pid_id);
	motor_pid_profile_init_state(&cl->pid_iq);

	cur_loop_set_decoupling_config(cl); /* 从 param 构建初始解耦配置 */
}

/** @brief 设置解耦运行时配置（由 motor_param 字段构建） */
void cur_loop_set_decoupling_config(cur_loop_t *cl)
{
	if (cl == NULL || cl->param == NULL)
		return;
	/* 将 motor_param 的 3 个字段映射为 foc_decoupling_config_t */
	cl->decoupling.algo = (foc_decouple_algo_e)cl->param->current_loop.decouple_algo;
	cl->decoupling.bemf_ff_enable = (cl->param->current_loop.bemf_ff_enable != 0);
	cl->decoupling.deadtime_comp_enable = (cl->param->current_loop.deadtime_comp_enable != 0);
}

/** @brief 复位电流环 PID 状态 */
void cur_loop_reset(cur_loop_t *cl)
{
	cl->protection_fault = 0u;
	cl->protection_value = 0.0f;
	cl->current_excess_time = cl->overcurrent_time = cl->overspeed_time = 0.0f;
	motor_pid_profile_reset_state(&cl->pid_id);
	motor_pid_profile_reset_state(&cl->pid_iq);
	cur_loop_clear_diagnostics(cl);
}

/** @brief 电流环失去跟踪或显著超速时锁存撤销输出，避免继续带电失控。 */
static uint8_t cur_loop_check_drive(cur_loop_t *cl, const cascade_out_t *out)
{
	float id = cl->motor->foc.i_dq.d, iq = cl->motor->foc.i_dq.q;
	float measured = id < 0.0f ? -id : id;
	float q_abs = iq < 0.0f ? -iq : iq;
	float requested = out->id_ref < 0.0f ? -out->id_ref : out->id_ref;
	float q_requested = out->iq_ref < 0.0f ? -out->iq_ref : out->iq_ref;
	float peak = cl->param->motor_base.peak_current;
	float over_current = cl->param->protection_param.protect_over_current;
	float current_sq = id * id + iq * iq;
	float margin = 0.25f * peak;
	float limit = cl->param->motor_base.max_speed;
	float speed = cl->motor->motor_param.slide_rad_s;
	float fast_speed = cl->motor->motor_param.raw_rad_s;
	uint8_t algo_enabled = FAULT_DET_EN_ALGO_DIVERGE != 0u &&
		cl->param->protection_param.protect_enable != 0u &&
		fault_mgr_is_enabled_idx(FAULT_IDX_ALGO_DIVERGE);
	if (q_abs > measured) measured = q_abs;
	if (q_requested > requested) requested = q_requested;
	if (margin < 1.0f) margin = 1.0f;
	if (!cur_float_is_finite(id) || !cur_float_is_finite(iq) ||
	    !cur_float_is_finite(speed) || !cur_float_is_finite(fast_speed))
	{
		/* 非法反馈不能进入 PI；屏蔽故障时只撤销本拍输出，不锁存或上报。 */
		cl->current_excess_time = cl->overcurrent_time = cl->overspeed_time = 0.0f;
		/* Park 滤波历史含 NaN 时，即使下一拍采样恢复也会持续传播 NaN。 */
		cl->motor->foc.calib_prev_id = cl->motor->foc.calib_prev_iq = 0.0f;
		if (algo_enabled)
		{
			cl->protection_fault = FAULT_ALGO_DIVERGE;
			cl->protection_value = 0.0f;
		}
		return 0u;
	}
	if ((fast_speed < 0.0f ? -fast_speed : fast_speed) > (speed < 0.0f ? -speed : speed))
		speed = fast_speed;
	if (algo_enabled && peak > 0.0f)
	{
		/* PID129 是过流阈值；peak_current 仅用于参考限幅及失控偏差判据。 */
		cl->current_excess_time = ((id < 0.0f ? -id : id) >
			(out->id_ref < 0.0f ? -out->id_ref : out->id_ref) + margin ||
			(measured > 0.25f * peak && measured > 2.0f * requested + margin))
			? cl->current_excess_time + cl->dt : 0.0f;
		if (cl->current_excess_time >= 0.003f)
			cl->protection_fault = FAULT_ALGO_DIVERGE;
	}
	else
	{
		/* 禁用期间不累计，重新启用后必须重新满足连续 3 ms。 */
		cl->current_excess_time = 0.0f;
	}
	/* 保留 0.3 ms 快速撤销输出，但与常规过流检测使用相同的矢量阈值。 */
	cl->overcurrent_time = over_current > 0.0f && current_sq > over_current * over_current
		? cl->overcurrent_time + cl->dt : 0.0f;
	if (cl->overcurrent_time >= 0.0003f)
		cl->protection_fault = FAULT_I_OVER_PEAK;
	if (cl->protection_fault != 0u)
	{
		cl->protection_value = sqrtf(current_sq);
	}
	/* 极端越界不等待上层 10 ms 超速消抖；一般限速由级联层闭环处理。 */
	margin = 0.1f * limit;
	if (margin < 5.0f) margin = 5.0f;
	cl->overspeed_time = limit > 0.0f && (speed > limit + margin || speed < -limit - margin)
		? cl->overspeed_time + cl->dt : 0.0f;
	if (cl->overspeed_time >= 0.001f && cl->protection_fault == 0u)
	{
		cl->protection_fault = FAULT_MOTOR_OVER_SPEED;
		cl->protection_value = speed;
	}
	return cl->protection_fault == 0u;
}

/** @brief 电流采样零位校准 */
void cur_loop_calibrate_offset(cur_loop_t *cl)
{
	/* 电机不通电、PWM 未启动时调用: 多次采样取均值标定 INA199B1 REF
	 * (约1.65V) 对应的 ADC 零位, 消除分压网络/运放 REF 容差导致的零点漂移。
	 * 须在 phase_current.start 之后调用(注入组已运行才有有效ADC值)。
	 * 256样本×150µs间隔(跨PWM周期保证独立转换), 阻塞约38ms。 */
	cl->motor->phase_current.calibrate_offset(&cl->motor->phase_current, 256);
}

/** @brief 运行一次电流环（在电流环中断中按基频调用） */
void cur_loop_run(cur_loop_t *cl, const motor_ref_t *ref, const cascade_out_t *out)
{
	dev_motor_t *m = cl->motor;
	float direct_scale = 1.0f;
#if MOTOR_LOOP_ENABLE_DEV_DRIVER && defined(PHASE_CURRENT_RECONSTRUCT_EN) && PHASE_CURRENT_RECONSTRUCT_EN
	/* The state machine may enter RUN after the IRQ's capture. Such a first
	 * sample has no validated window: reject it instead of bypassing reconstruction. */
	m->phase_current.reconstruction_active = ref->ctrl_type >= REF_CTRL_CURRENT;
#endif

	/* 直通模式没有 PI/补偿输出。清零诊断量，避免上位机把上一拍闭环
	 * 快照误认为当前有效值；模式编码保留在 diag_config 的低字节。 */
	cur_loop_clear_diagnostics(cl);
	cl->diag_omega_mech = m->motor_param.slide_rad_s;
	cl->diag_config = (float)ref->ctrl_type;
	if (cl->protection_fault != 0u)
	{
		m->half_bridge.set_3pwm(&m->half_bridge, 0, 0, 0);
		return;
	}
	if (ref->ctrl_type < REF_CTRL_CURRENT)
		cl->current_excess_time = cl->overcurrent_time = cl->overspeed_time = 0.0f;

	/* 电压/占空比直通不经过级联层，无法按电流方向判断制动。
	 * 按速度绝对值渐减电压/占空比，达到上限撤销全部 PWM，避免阈值处
	 * 反复全幅通断；取电机轴 PLL/角差速度绝对值较大者，不除减速比。 */
	if (ref->ctrl_type == REF_CTRL_VOLTAGE || ref->ctrl_type == REF_CTRL_DUTY)
	{
		float limit = motor_speed_limit_effective(cl->param->motor_base.max_speed, 0.0f);
		float speed = m->motor_param.slide_rad_s;
		float fast = m->motor_param.raw_rad_s;
		speed = speed < 0.0f ? -speed : speed;
		fast = fast < 0.0f ? -fast : fast;
		if (fast > speed) speed = fast;
		direct_scale = cur_float_is_finite(fast) ? motor_speed_limit_current(1.0f, speed, limit) : 0.0f;
		if (direct_scale <= 0.0f)
		{
			m->half_bridge.set_3pwm(&m->half_bridge, 0, 0, 0);
			return;
		}
	}

	/* ===== 直通模式：不经过 FOC 电流环 PI ===== */
	/* 注：编码器与角度解算已在 motor_loop_isr 开头统一刷新，所有模式均可获取角度 */

	/* 占空比直控：跳过 FOC 全链路，直接驱动 PWM */
	if (ref->ctrl_type == REF_CTRL_DUTY)
	{
		float duty = ref->duty;
		if (!cur_float_is_finite(duty))
		{
			m->half_bridge.set_3pwm(&m->half_bridge, 0, 0, 0);
			return;
		}
		if (duty < -1.0f)
			duty = -1.0f;
		if (duty > 1.0f)
			duty = 1.0f;
		duty *= direct_scale;
		uint32_t ccr = cur_pwm_compare(0.5f + 0.5f * duty);
		m->half_bridge.set_3pwm(&m->half_bridge, ccr, ccr, ccr);
		return;
	}
	/* IDLE：PWM 置零（安全失能输出）*/
	if (ref->ctrl_type == REF_CTRL_IDLE)
	{
		m->half_bridge.set_3pwm(&m->half_bridge, 0, 0, 0);
		return;
	}

	/* ===== 以下模式需要 FOC 链路 ===== */
	/* 编码器与电角度已在 ISR 开头刷新，此处直接采样电流并做 Clarke/Park */

	// step1: 三相电流采样
	DEV_DWT_MODULE_START(SYS_TIMER_RECORD_CUR_SAMPLE); /* 细分: 采样+Clarke+Park */
	DEV_DWT_PROFILE_START(SYS_TIMER_RECORD_CUR_PHASE_SAMPLE);
	m->phase_current.update(&m->phase_current);
	DEV_DWT_PROFILE_STOP(SYS_TIMER_RECORD_CUR_PHASE_SAMPLE);
#if MOTOR_LOOP_ENABLE_DEV_DRIVER && defined(PHASE_CURRENT_RECONSTRUCT_EN) && PHASE_CURRENT_RECONSTRUCT_EN
	if (m->phase_current.reconstruction_active && !m->phase_current.sample_usable)
	{
		/* 无效拍不推进PI，也不清除已建立的积分；静止时输出等占空零线电压，
		 * 高速时输出反电势匹配的滑行电压恢复可测窗口，避免短路制动脉冲。 */
		cur_loop_output_safe_recovery_pwm(cl);
		DEV_DWT_MODULE_STOP(SYS_TIMER_RECORD_CUR_SAMPLE);
		return;
	}
#endif

	// step2: Clarke 变换（三相 → αβ）
	DEV_DWT_PROFILE_START(SYS_TIMER_RECORD_CUR_CLARKE);
	m->foc.clarke(&m->foc);
	DEV_DWT_PROFILE_STOP(SYS_TIMER_RECORD_CUR_CLARKE);

	// step3: Park 变换（αβ → dq）
	DEV_DWT_PROFILE_START(SYS_TIMER_RECORD_CUR_PARK);
	m->foc.park(&m->foc);
	DEV_DWT_PROFILE_STOP(SYS_TIMER_RECORD_CUR_PARK);
	DEV_DWT_MODULE_STOP(SYS_TIMER_RECORD_CUR_SAMPLE);
	if (ref->ctrl_type >= REF_CTRL_CURRENT)
	{
		DEV_DWT_PROFILE_START(SYS_TIMER_RECORD_CUR_DRIVE_CHECK);
		uint8_t drive_ok = cur_loop_check_drive(cl, out);
		DEV_DWT_PROFILE_STOP(SYS_TIMER_RECORD_CUR_DRIVE_CHECK);
		if (!drive_ok)
		{
			m->half_bridge.set_3pwm(&m->half_bridge, 0, 0, 0);
			return;
		}
	}

	float ud, uq;

	if (ref->ctrl_type == REF_CTRL_VOLTAGE)
	{
		/* 开环电压：旁路 PI，直接用 ref->ud / ref->voltage 作为 dq 轴电压 */
		ud = ref->ud * direct_scale;
		uq = ref->voltage * direct_scale;
#if MOTOR_LOOP_ENABLE_DEV_DRIVER
		/* 真实电机 SVPWM 归一化：foc_core.c 的 SVPWM Ts=1.0（归一化周期），
		 * 输入 u_alpha/u_beta 须为占空比（0~1）而非电压值（伏特）。
		 * ud/uq 是真实电压，须除以 Vbus 转换为占空比，否则电压值（如 1.0V）
		 * 会被当作占空比触发过调制限幅，实际电压幅值失真且随角度非线性波动。
		 * 虚拟电机直接用 ud/uq 推进物理模型（不走 SVPWM），不归一化。
		 * Vbus 由 dev_power_monitor 在 task 层 100ms 周期更新。 */
		float vbus = dev_power_monitor.vbus;
		if (vbus < 1.0f)
			vbus = 1.0f; /* 保护：Vbus 未就绪时避免除零，标称 Vbus >= 12V */
		ud /= vbus;
		uq /= vbus;
#endif
	}
	else
	{
		/* 电流闭环 PI（CURRENT / TORQUE / VELOCITY / POSITION）*/
		DEV_DWT_MODULE_START(SYS_TIMER_RECORD_CUR_PI); /* 细分: PI+解耦 */
		/* 每拍从 param 同步解耦配置，确保 0xE1/0xE7 修改立即生效（3 字段赋值，开销可忽略）*/
		cur_loop_set_decoupling_config(cl);

		/* 提前取 Vbus：解耦死区补偿自动计算 + SVPWM 归一化共用，避免重复读取 */
#if MOTOR_LOOP_ENABLE_DEV_DRIVER
		float vbus = dev_power_monitor.vbus;
		if (!cur_float_is_finite(vbus))
		{
			m->half_bridge.set_3pwm(&m->half_bridge, 0, 0, 0);
			DEV_DWT_MODULE_STOP(SYS_TIMER_RECORD_CUR_PI);
			return;
		}
		if (vbus < 1.0f)
			vbus = 1.0f; /* 保护：Vbus 未就绪时避免除零 */
#else
		float vbus = 12.0f; /* 虚拟电机标称电压 */
#endif
		pid_state_t id_before = cl->pid_id;
		pid_state_t iq_before = cl->pid_iq;
		DEV_DWT_PROFILE_START(SYS_TIMER_RECORD_CUR_DQ_PI);
		ud = motor_pid_profile_calculate(&cl->pid_id, MOTOR_PID_PROFILE_CURRENT_D, out->id_ref, m->foc.i_dq.d, cl->dt);
		uq = motor_pid_profile_calculate(&cl->pid_iq, MOTOR_PID_PROFILE_CURRENT_Q, out->iq_ref, m->foc.i_dq.q, cl->dt);
		DEV_DWT_PROFILE_STOP(SYS_TIMER_RECORD_CUR_DQ_PI);

		/* === DQ 解耦补偿（V 域，PI 输出之后、Vbus 归一化之前）=== */
		DEV_DWT_PROFILE_START(SYS_TIMER_RECORD_CUR_DECOUPLE);
		foc_decoupling_in_t din = {
			.ud_pi = ud,
			.uq_pi = uq,
			.id = m->foc.i_dq.d,
			.iq = m->foc.i_dq.q,
			.id_ref = out->id_ref,
			.iq_ref = out->iq_ref,
			.omega_mech = m->motor_param.slide_rad_s, /* PLL 滤波后机械角速度 */
			.vbus = vbus,                             /* 死区补偿自动计算用 */
		};
		foc_decoupling_out_t dout;
		foc_decoupling_run(&din, &dout, &cl->decoupling, cl->param);
		DEV_DWT_PROFILE_STOP(SYS_TIMER_RECORD_CUR_DECOUPLE);
		DEV_DWT_PROFILE_START(SYS_TIMER_RECORD_CUR_VOLTAGE_LIMIT);
		float voltage_scale = cur_loop_voltage_scale(cl, dout.ud, dout.uq, vbus);
		if (voltage_scale < 1.0f)
		{
			/* 对合成后的矢量做条件积分，不能只判断 PI 自己的单轴限幅。
			 * 单独保持向外积分的轴；另一轴向内退积分仍然有效。 */
			float ud_hold = cur_loop_hold_outward_integral(&cl->pid_id, &id_before,
				MOTOR_PID_PROFILE_CURRENT_D, out->id_ref, m->foc.i_dq.d, cl->dt,
				dout.ud, din.ud_pi);
			float uq_hold = cur_loop_hold_outward_integral(&cl->pid_iq, &iq_before,
				MOTOR_PID_PROFILE_CURRENT_Q, out->iq_ref, m->foc.i_dq.q, cl->dt,
				dout.uq, din.uq_pi);
			dout.ud += ud_hold - din.ud_pi;
			dout.uq += uq_hold - din.uq_pi;
			din.ud_pi = ud_hold;
			din.uq_pi = uq_hold;
			/* 积分保持改变了本拍 PI 输出，必须用新的总矢量重新计算限幅。 */
			voltage_scale = cur_loop_voltage_scale(cl, dout.ud, dout.uq, vbus);
			dout.ud *= voltage_scale;
			dout.uq *= voltage_scale;
		}
		DEV_DWT_PROFILE_STOP(SYS_TIMER_RECORD_CUR_VOLTAGE_LIMIT);
		/* 保存 V 域量，必须在真实硬件除以 Vbus 之前记录。
		 * diag_ud/uq 为全部补偿及矢量限幅后的指令。 */
		cl->diag_ud_pi = din.ud_pi;
		cl->diag_uq_pi = din.uq_pi;
		cl->diag_ud_cross = dout.ud_cross;
		cl->diag_uq_bemf = dout.uq_bemf;
		cl->diag_ud = dout.ud;
		cl->diag_uq = dout.uq;
		cl->diag_omega_mech = din.omega_mech;
		cl->diag_vbus = din.vbus;
		/* bit0~1: algo, bit2: BEMF, bit3: deadtime, 高位: gain×1000。 */
		cl->diag_config = (float)((uint32_t)cl->decoupling.algo |
			((uint32_t)cl->decoupling.bemf_ff_enable << 2) |
			((uint32_t)cl->decoupling.deadtime_comp_enable << 3)) +
			cl->param->current_loop.decoupling_gain * 1000.0f;
		ud = dout.ud;
		uq = dout.uq;
		DEV_DWT_MODULE_STOP(SYS_TIMER_RECORD_CUR_PI); /* 细分: PI+解耦 结束 */
#if MOTOR_LOOP_ENABLE_DEV_DRIVER
		/* 真实电机 SVPWM 归一化：PI 输出为电压值（伏特），SVPWM 期望占空比（0~1），
		 * 须除以 Vbus 转换。与 OPEN_LOOP 分支、calib_hw.c 保持一致。
		 * Vbus 由 dev_power_monitor 在 task 层 100ms 周期更新。 */
		ud /= vbus;
		uq /= vbus;
#endif
	}

	// step6: 设置 dq 电压并反 Park（dq → αβ）
	DEV_DWT_MODULE_START(SYS_TIMER_RECORD_CUR_PWM); /* 细分: 反Park+SVPWM+PWM(VOLTAGE/闭环共用) */
	if (!cur_float_is_finite(ud) || !cur_float_is_finite(uq))
	{
		m->half_bridge.set_3pwm(&m->half_bridge, 0, 0, 0);
		DEV_DWT_MODULE_STOP(SYS_TIMER_RECORD_CUR_PWM);
		return;
	}
	DEV_DWT_PROFILE_START(SYS_TIMER_RECORD_CUR_INV_PARK);
	m->foc.set_udq(&m->foc, ud, uq);
#if MOTOR_LOOP_ENABLE_DEV_DRIVER
	/* Park 的 Theta 是采样角。PWM 管线延迟只补偿未来电压方向，不能同时
	 * 提前旋转当拍电流反馈，否则速度升高后 dq 电流和解耦模型失配。 */
	float voltage_theta = m->foc.Theta + m->motor_param.slide_rad_s *
		(float)cl->param->motor_base.pole_pairs * FOC_ELE_ANGLE_LEAD_CYCLES * cl->dt;
	foc_inverse_park_at_angle(&m->foc, voltage_theta);
#else
	m->foc.inverse_park(&m->foc);
#endif
	DEV_DWT_PROFILE_STOP(SYS_TIMER_RECORD_CUR_INV_PARK);

	// step7: SVPWM
	DEV_DWT_PROFILE_START(SYS_TIMER_RECORD_CUR_SVPWM);
	m->foc.pfsvpwm(&m->foc);
	DEV_DWT_PROFILE_STOP(SYS_TIMER_RECORD_CUR_SVPWM);

	// step8: PWM 输出
	DEV_DWT_PROFILE_START(SYS_TIMER_RECORD_CUR_PWM_WRITE);
	if (!cur_float_is_finite(m->foc.svpwm.ta) || !cur_float_is_finite(m->foc.svpwm.tb) || !cur_float_is_finite(m->foc.svpwm.tc))
	{
		m->half_bridge.set_3pwm(&m->half_bridge, 0, 0, 0);
		DEV_DWT_PROFILE_STOP(SYS_TIMER_RECORD_CUR_PWM_WRITE);
		DEV_DWT_MODULE_STOP(SYS_TIMER_RECORD_CUR_PWM);
		return;
	}
	m->half_bridge.set_3pwm(&m->half_bridge, cur_pwm_compare(m->foc.svpwm.ta), cur_pwm_compare(m->foc.svpwm.tb), cur_pwm_compare(m->foc.svpwm.tc));
	DEV_DWT_PROFILE_STOP(SYS_TIMER_RECORD_CUR_PWM_WRITE);
	DEV_DWT_MODULE_STOP(SYS_TIMER_RECORD_CUR_PWM); /* 细分: 反Park+SVPWM+PWM 结束 */
}
