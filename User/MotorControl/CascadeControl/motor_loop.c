/**
 * @file        motor_loop.c
 * @brief       电机三环控制集成/编排层实现
 *
 * @author      yangsl
 * @version     1.0
 * @date        2026-06-11
 *
 * @copyright   Copyright (c) 2026 RuidiculousTech.co, Ltd. All rights reserved.
 *
 * @note        本文件遵循《嵌入式C代码规范V1.0》开发
 */

#include "motor_loop.h"
#include "motor_pid_profile.h"
#include "motor_pid_load.h"
#include "runtime_param.h"
#include "motion_param.h"
#include "multiturn_counter.h"
#include "motor_param.h"        /* motor_param_init 加载默认电机参数 */
#include "motor_profile.h"      /* motor_profile_apply_param / sync_to_param */
#include "motor_info_storage.h" /* motor_info_storage_get：Flash 加载的标定参数 */
#include "cogging_comp.h"       /* cogging_comp_reload：齿槽补偿表上电加载 */
#include "dev_dwt_counter.h"    /* ISR 分段耗时打点(调试期) */
#include "fault_manager.h"      /* 仲裁结果同步到 usr.motor_state.fault */
#include "motor_mode.h"
#include "motor_observer.h"
#include "main.h" /* HAL_GetTick：周期同步超时与反馈节拍 */
#include <math.h>
/* 错峰调度假定: 故障检测分频周期==位置环超周期(消抖阈值换算依赖, 见 fault_manager.h);
 * FAULT_DET_FAST_DIV=1(每拍全量, 原始行为)除外 */
#if (FAULT_DET_FAST_DIV != 1u) && (FAULT_DET_FAST_DIV != MOTOR_LOOP_POS_DIV)
#error "FAULT_DET_FAST_DIV 必须为 1(每拍) 或等于 MOTOR_LOOP_POS_DIV(错峰超周期)"
#endif
#if (MOTOR_LOOP_ENABLE_DEV_DRIVER) && defined(USE_DEV_POWER_MONITOR)
#include "dev_power_monitor.h" /* 母线电流合成: 配置表检测 SYNTH 通道时 ISR 调用 */
#endif

/* 全局电机三环控制上下文 */
motor_loop_t s_motor_loop;

static void motor_loop_sync_state(motor_loop_t *m);

#if defined(USE_DEV_FLASH)
/** @brief 旧累计零位仅迁移 RAM，不在启动时反复固化；saved 报告迁移后未保存。 */
static void motor_loop_position_load(motor_loop_t *m, motor_info_t *info)
{
	motor_position_init_reference(&m->position, usr.motor_param[M1].gearbox_param.gear_ratio,
		info->blocks.device.device_zero, info->blocks.device.device_zero_reference,
		info->blocks.system.save_count != 0u);
	if (m->position.configured)
		info->blocks.device.device_zero = m->position.zero;
}
#endif

/** @brief 获取全局电机三环控制上下文 */
motor_loop_t *motor_loop_get(void)
{
	return &s_motor_loop;
}

/**
 * @brief FOC 三相电流回调：从相电流采样对象读取 ia/ib/ic
 * @note  真实模式来自 ADC 采样；虚拟模式来自 dq 物理模型反算的三相电流。
 */
static focCurrent_t motor_loop_current_cb(void)
{
	dev_phase_current_t *pc = &s_motor_loop.motor.phase_current;
	focCurrent_t c;
	c.ia = pc->current.a;
	c.ib = pc->current.b;
	c.ic = pc->current.c;
	return c;
}

/**
 * @brief FOC 电弧度回调：返回电流采样对应的电角度弧度。
 * @note PWM 生效超前角仅在 current_loop 的电压逆 Park 路径添加，不能旋转电流反馈。
 */
static float motor_loop_ele_radian_cb(void)
{
	motion_param_t *mp = &s_motor_loop.motor.motor_param;
	return mp->ele_radian;
}

/** @brief 初始化电机三环控制 */
void motor_loop_init(float current_freq_hz)
{
	motor_loop_t *m = &s_motor_loop;
	motor_param_t *param = &usr.motor_param[M1];

	/* 加载默认电机参数（R/L/kt/pole_pairs/PID/限幅等）
	 * usr.motor_param[M1] 为 BSS 段全局变量，启动时全零，
	 * 若不加载默认值会导致除零、控制环无响应等问题。*/
	motor_param_init(param);
	motor_profile_apply_param(param); /* 用 motor_profile.h 的 MOTOR_* 覆盖电气身份字段 */

									  /* Flash 标定参数同步到运行期 motor_param_t*/
#if defined(USE_DEV_FLASH)
	motor_profile_sync_to_param(param, motor_info_storage_get());

	/* 上电启动加载：Flash ControlParam 范围检查 → autotune 理论估计 → default 三级回退
	 * 三环各自独立判断，有效则用 Flash 值，无效则尝试 autotune，再无效用 motor_param.c 默认值 */
	motor_pid_load_boot(param, motor_info_storage_get());
	/* Flash 保存的 source 覆盖自动回退结果（用户曾显式选择的环）*/
	motor_pid_load_source_from_flash(motor_info_storage_get());
	motor_pid_load(param, motor_info_storage_get()); /* 按 source 重新加载 */

	/* 齿槽补偿表上电加载（独立 Flash 扇区, CRC 校验, 无效则补偿自动旁路）*/
	cogging_comp_reload();
	motor_profile_sync_cogging_diagnostics(param);
#else
	/* 未启用 Flash 存储: 用 motor_param 默认值 + motor_profile 覆盖, 不加载 Flash 标定参数 */
	motor_pid_load_boot(param, NULL);
	motor_pid_load(param, NULL);
#endif

	// 各环控制周期：电流环由中断频率决定，外环按分频系数派生
	float dt_current = 1.0f / current_freq_hz;
	float dt_velocity = dt_current * MOTOR_LOOP_VEL_DIV;
	float dt_position = dt_current * MOTOR_LOOP_POS_DIV;

	m->sched_cnt = 0;
	motor_cyclic_link_init(&m->cyclic_link);
	m->position_config_busy = false;

	// PID 参数管理器（位置/速度/电流环共用同一套 profile 体系）
	motor_pid_profile_init(param);

	// 底层电机设备（真实硬件 或 虚拟 dq 物理模型，由 select 头决定）
	dev_motor_init(&m->motor, DEV_MOTOR_1, motor_loop_current_cb, motor_loop_ele_radian_cb);
#if defined(USE_DEV_FLASH)
	motor_loop_position_load(m, motor_info_storage_get());
#else
	motor_position_init(&m->position, param->gearbox_param.gear_ratio, 0.0f, false);
#endif

	// 速度解算频率必须等于速度环真实节拍(电流环/VEL_DIV)，否则 d(angle)/dt 标定错比例；
	// dev_motor_init 内按默认 1kHz 初始化，这里用实际派生频率覆盖，并选用 PLL 观测器
	// (相比后向差分对编码器量化噪声更平滑、低滞后)。
	{
		motion_param_t *mp = &m->motor.motor_param;
		uint32_t vel_freq_hz = (uint32_t)(1.0f / dt_velocity + 0.5f);
		mp->set_update_freq(mp, vel_freq_hz);
		mp->set_vel_method(mp, VEL_METHOD_PLL);
	}

#if !(MOTOR_LOOP_ENABLE_DEV_DRIVER)
	// 虚拟电机：用实际电流环周期设置物理模型积分步长，保证仿真 dt 与控制 dt 一致
	virtual_motor_set_period(&m->motor, dt_current);
#endif

	// 上层状态机（模式管理 + 参考生成）
	system_state_init(&m->sys, &m->motor, param, dt_current);

#if defined(USE_DEV_FLASH)
	// 缓启动渐变配置: motor_info(EEPROM优先加载) → 运行时 smooth_cfg
	// (softstart_valid=0 时恢复 ref_smooth_cfg_init_defaults 编译期默认)
	transition_mgr_apply_softstart(&m->sys.trans_mgr, motor_info_storage_get());

	// 故障管理配置重新加载: 补偿 fault_mgr_init 在前执行时 cfg 被默认值覆盖
	// (user_interface.c 已调整顺序, 此处为双重保险, 确保持久化配置生效)
	motor_profile_sync_fault_cfg_reload(motor_info_storage_get());
#endif
	/* 将已有位置限位转换到保存零位下的关节坐标；不依赖断电圈数恢复。 */
	fault_mgr_get_cfg()->soft_limit_min_rad -= m->position.zero;
	fault_mgr_get_cfg()->soft_limit_max_rad -= m->position.zero;

	motor_loop_sync_state(m);

	// 级联外环（位置/速度）与电流环
	cascade_control_init(&m->cascade, param, dt_position, dt_velocity);
	cur_loop_init(&m->current, &m->motor, param, dt_current);

	// 注入组先使能(ADC 注入组 + JEOC/JEOS 完成中断), 具体事件由 EOCSelection 选择；
	// 转换由 TIM1_CC4 硬件触发,
	// 必须等 half_bridge.start 启动 TIM1 后才会有转换, JDR 才有有效值。
	m->motor.phase_current.start(&m->motor.phase_current);

	// 启动半桥: TIM1 计数器开始运行, CC4 触发 ADC 注入组转换。
	// 此时三相 PWM 默认 CCR=0(0%占空比, 下桥全导通, 三相绕组接GND, 无电位差, 电流=0),
	// 正是标定 INA199B1 零位(输出=REF)所需工况; 控制环 ISR 已开始跑(IDLE态安全)。
	m->motor.half_bridge.start(&m->motor.half_bridge);

	// 等待若干 PWM 周期, 确保 ADC 完成首次注入转换, JDR 寄存器已更新为真实采样值
	HAL_Delay(2);

	// 电流采样零位校准(此时 INA199B1 输出=REF, 标定的是真正的零位)
	cur_loop_calibrate_offset(&m->current);

	drv_tim_start_it(m->motor.fsm_tim); // 启动控制定时器
}

/**
 * @brief 解算运动反馈（速度/位置），并同步到状态机与级联反馈
 * @param m 上下文指针
 * @param fb 输出给级联控制的反馈
 * @param update_vel 是否解算速度（速度环节拍）
 * @param update_pos 是否解算位置（位置环节拍）
 * @note 编码器机械角度与电弧度、三相电流由 cur_loop_run 每拍刷新，
 *       本函数复用其结果，仅追加速度/位置等外环所需运动量解算，避免重复采样。
 */
static void motor_loop_update_feedback(motor_loop_t *m, cascade_fb_t *fb, bool update_vel, bool update_pos)
{
	motion_param_t *mp = &m->motor.motor_param;
	multiturn_t *mt = &m->motor.multiturn;
	const motor_state_t *st = &usr.motor_state[M1];

	// 基于已刷新的机械角度解算速度/位置（不重复触发编码器采样）
	// 虚拟模式下 update 指向物理模型实现，直接给出运动量
	// PLL 速度解算严格只发生在速度拍(0/VEL_DIV, 间隔均匀 500µs): vel_calc_pll
	// 按固定 dt 递推, 错峰位置拍(POS_BEAT=4)不得再触发速度解算(否则间隔变为
	// 4/1/5 拍交替 → PLL dt 失配纹波)。位置拍仅做多圈累计, fb->vel 用上一速度
	// 拍结果(≤500µs 旧, 位置环 5Hz 带宽下可忽略)。
	/* 未来绝对多圈适配器向 mt->update() 提交完整样本；此处不得用单路回退覆盖它。
	 * 能力依据实际有效样本，不能仅凭 cfg.mode 或软件 turns!=0 判断。 */
	if (update_pos && !mt->absolute_valid)
		mt->update_single(mt, mp->mechanical_angle); // 多圈位置解算（单编码器/软件累圈）
	if (update_vel)
		mp->update(mp, MOTION_TYPE_ELE_VEL_RADIAN, mp->mechanical_angle);

	// 组织级联反馈：位置来自多圈解算，速度来自运动解算，电流来自 FOC park 结果
	{
		bool settled = true;
#if (MOTOR_LOOP_ENABLE_DEV_DRIVER)
		uint16_t settle = mt->cfg.settle_ticks ? mt->cfg.settle_ticks : 1000u;
		settled = mt->absolute_valid || mt->pos_settle_ticks >= settle;
#endif
		motor_position_source_e source = mt->absolute_valid ?
			MOTOR_POSITION_SOURCE_ABSOLUTE : MOTOR_POSITION_SOURCE_SINGLE_TURN;
		bool source_changed = source != m->position.source;
		/* 反馈能力变化只能停机后重建；运行中先使坐标无效，由现有门控退出位置模式。
		 * NVM 事务期间也不切换坐标或清目标，避免破坏失败回滚语义。 */
		if (source_changed && (m->position_config_busy || m->sys.top_state == TOP_FSM_RUN ||
			m->sys.top_state == TOP_FSM_CALIB))
			settled = false;
		else
			motor_position_set_source(&m->position, source);
		motor_position_update(&m->position, mt->get_position(mt),
			mt->last_single_rad, /* 与累计角同拍，不能混入更晚刷新的一帧机械相位。 */
			mp->slide_rad_s, settled);
		if (source_changed && m->position.source == source && m->position.valid)
			motor_loop_position_resync();
	}
	/* PID 反馈仍使用电机侧 rad，与关节反馈使用同一设备零位。 */
	fb->pos = m->position.pos * m->position.gear_ratio;
	fb->vel = mp->slide_rad_s;
	fb->vel_fast = mp->raw_rad_s;
	fb->id = m->motor.foc.i_dq.d;
	fb->iq = m->motor.foc.i_dq.q;
	/* 机械单圈角(rad): 与 L5.1 齿槽标定分桶同源(编码器 mechanical_angle,
	 * step0 每拍已刷新), 角度周期性补偿查表用; 多圈累计位置零点是上电位姿,
	 * 不可用于齿槽查表(错相), 见 cascade_fb_t 注释 */
	fb->mech_single_rad = m->motor.encoder.mechanical_angle * (3.14159265358979f / 180.0f);

	// 同步到状态机反馈（供 IDLE 保持位置、MIT 等 handler 使用）
	m->sys.motor.fb.pos = m->position.pos;
	m->sys.motor.fb.vel = m->position.vel;
	m->sys.motor.fb.position_valid = m->position.valid;
	m->sys.motor.fb.id = fb->id;
	m->sys.motor.fb.iq = fb->iq;
	m->sys.motor.fb.torque = fb->iq * m->sys.motor.param->motor_base.kt *
		motor_mode_torque_ratio(m->sys.motor.param);
	m->sys.motor.fb.bus_voltage = st->power.v_bus;
	/* 编码器健康信息(故障检测数据源; 虚拟模式方法为 NULL 恒健康) */
	m->sys.motor.fb.mech_angle_deg = m->motor.encoder.mechanical_angle;
	{
		uint16_t err_cnt = (m->motor.encoder.get_err_cnt != NULL) ? m->motor.encoder.get_err_cnt(&m->motor.encoder) : 0u;
		uint8_t health = (m->motor.encoder.get_health != NULL) ? m->motor.encoder.get_health(&m->motor.encoder) : 0u;
		const uint8_t fault_window_start = (uint8_t)((MOTOR_SCHED_FAULT_BEAT + 1u) % MOTOR_LOOP_POS_DIV);
		/* 故障快检测按 POS_DIV(10拍/1kHz) 错峰执行: 窗口内保留连续错误峰值与健康异常位，
		 * 避免前 9 拍连续丢帧/磁场告警在 FAULT_BEAT 单拍恢复后被覆盖漏检。 */
		if (m->sched_cnt == fault_window_start)
		{
			m->sys.motor.fb.enc_err_cnt = err_cnt;
			m->sys.motor.fb.enc_health = health;
		}
		else
		{
			if (err_cnt > m->sys.motor.fb.enc_err_cnt)
				m->sys.motor.fb.enc_err_cnt = err_cnt;
			m->sys.motor.fb.enc_health |= health;
		}
	}
	/* 栅极驱动器硬件故障(nFAULT): 真实驱动每拍读引脚; 虚拟电机/未连接引脚的板型恒 0 */
#if (MOTOR_LOOP_ENABLE_DEV_DRIVER)
	m->sys.motor.fb.gate_driver_fault = dev_motor_gate_driver_fault();
#else
	m->sys.motor.fb.gate_driver_fault = 0u;
#endif
}

/** @brief 将控制器反馈和参考同步到系统状态机的兼容字段。 */
static void motor_loop_sync_state(motor_loop_t *m)
{
	motor_state_t *st = &usr.motor_state[M1];
	const system_state_t *sys = &m->sys;
	bool enabled = (sys->top_state == TOP_FSM_READY) || (sys->top_state == TOP_FSM_RUN);

	st->top_state = sys->top_state;
	st->run_state = sys->motor.run_state;
	st->ctrl_mode = sys->ctrl_mode;
	st->enable_motor = enabled;
	st->enable_pwm = (sys->top_state == TOP_FSM_RUN);
	st->fault.fault_mask = sys->fault_code;
	st->fault.fault_latched = sys->fault_latched;
	st->fault.error_count = sys->fault_count;
	st->fault.last_fault_code = sys->last_fault_code;
	/* fault_mgr 仲裁结果(0xAA/0xAB 查询与 LED 提示源) */
	st->fault.warn_mask = fault_mgr_get_warn_mask();
	st->fault.top_fault_code = fault_mgr_get_top_fault();
	st->fault.active_count = (uint8_t)fault_mgr_active_count();
	st->fault.derate_pct = (uint8_t)(fault_mgr_get_derate() * 100.0f + 0.5f);
	st->fault.level_active = fault_mgr_level_active();
}

/** @brief 三环控制中断入口（电流环基频） */
void motor_loop_isr(void)
{
	motor_ref_t motor_ref;
	motor_loop_t *m = &s_motor_loop;
	cascade_fb_t fb;
#if (MOTOR_LOOP_ENABLE_DEV_DRIVER) && defined(USE_DEV_POWER_MONITOR)
	/* ADC 是已施加 PWM 的响应；必须在 cur_loop_run 覆盖 CCR 之前取上一拍
	 * 实际提交值，包含限幅/急停结果。新 SVPWM 属于下一拍，不能与本拍电流相乘。 */
	bool synth_ibus = dev_power_monitor_has_channel(PM_CH_IBUS_SYNTH);
	float bus_da = 0.0f, bus_db = 0.0f, bus_dc = 0.0f;
	if (synth_ibus && m->motor.half_bridge.output_enable && m->motor.half_bridge.autoreload != 0u)
	{
		float inv_period = 1.0f / (float)m->motor.half_bridge.autoreload;
		const uint32_t *ccr = m->motor.half_bridge.ccr;
#if defined(PHASE_CURRENT_RECONSTRUCT_EN) && PHASE_CURRENT_RECONSTRUCT_EN
		/* 超过波峰提交时，half_bridge.ccr 已是谷底新向量；若已解算出采样前有效向量则优先使用。 */
		if (m->motor.phase_current.pwm_sample_known)
			ccr = m->motor.phase_current.sampled_ccr;
#endif
		bus_da = (float)ccr[0] * inv_period;
		bus_db = (float)ccr[1] * inv_period;
		bus_dc = (float)ccr[2] * inv_period;
	}
#endif

	/* 超周期错峰调度: POS_DIV 拍内 速度0/VEL_DIV、位置POS_BEAT(4)、
	 * 故障FAULT_BEAT(2)、遥测SYNC_BEAT(7), 特殊增量互不叠加(削峰);
	 * PLL 速度解算严格只发生在速度拍(间隔均匀 500µs), 见 config 注释 */
	if (++m->sched_cnt >= MOTOR_LOOP_POS_DIV)
		m->sched_cnt = 0;
	bool vel_tick = (m->sched_cnt == 0u) || (m->sched_cnt == MOTOR_LOOP_VEL_DIV);
	bool pos_tick = (m->sched_cnt == MOTOR_SCHED_POS_BEAT);
	bool fault_tick = (m->sched_cnt == MOTOR_SCHED_FAULT_BEAT);
	bool sync_tick = (m->sched_cnt == MOTOR_SCHED_SYNC_BEAT);

	// step0: 刷新编码器与电角度（所有模式统一执行，确保上位机随时可读角度）
	// 每拍必须无条件刷新: step1 的 ELE_VEL/ALL 解算传入的是 mp->mechanical_angle
	// (motion_param 内部缓存的上拍值), 依赖本拍此处写入最新编码器角度,
	// 跳过刷新会导致 vel/pos 拍电角度滞后一拍(高速时>25°电角度错位, FOC失控过流)
	DEV_DWT_MODULE_START(SYS_TIMER_RECORD_ENC_UPDATE); /* step0: 编码器+电角度 */
	m->motor.encoder.update(&m->motor.encoder);
	m->motor.motor_param.update(&m->motor.motor_param, MOTION_TYPE_ELE_RADIAN, m->motor.encoder.mechanical_angle);
	DEV_DWT_MODULE_STOP(SYS_TIMER_RECORD_ENC_UPDATE);

	// step1: 解算运动反馈（使用本拍刷新的角度）
	DEV_DWT_MODULE_START(SYS_TIMER_RECORD_FB_SOLVE); /* step1: 反馈解算 */
	motor_loop_update_feedback(m, &fb, vel_tick, pos_tick);
	DEV_DWT_MODULE_STOP(SYS_TIMER_RECORD_FB_SOLVE);

	// step2: 状态机生成参考输出 motor.ref（含模式管理与平滑过渡）
	// 故障检测错峰: NaN 发散每拍, 电气类全量检测仅 fault_tick 拍(1kHz)
	// 遥测同步降频: sync_state 仅 sync_tick 拍(1kHz), 指令路径仍即时同步
	DEV_DWT_MODULE_START(SYS_TIMER_RECORD_FSM_RUN); /* step2: 状态机 */
	// 周期同步邮箱取最新值与超时处理，再进入状态机参考生成
	motor_cyclic_step(&m->cyclic_link, &m->sys, HAL_GetTick());
	motor_control_loop(&m->sys, fault_tick);
	if (sync_tick)
		motor_loop_sync_state(m);
	DEV_DWT_MODULE_STOP(SYS_TIMER_RECORD_FSM_RUN);

#if (MOTOR_LOOP_ENABLE_DEV_DRIVER) && defined(USE_DEV_POWER_MONITOR)
	if (synth_ibus && m->sys.top_state != TOP_FSM_RUN && m->sys.top_state != TOP_FSM_CALIB)
		dev_power_monitor_reset_synth_ibus();
#endif
#if (MOTOR_LOOP_ENABLE_DEV_DRIVER) && defined(PHASE_CURRENT_RECONSTRUCT_EN) && PHASE_CURRENT_RECONSTRUCT_EN
	if (m->sys.top_state != TOP_FSM_RUN)
		fault_mgr_poll_phase_sum(0u, 0u, 0u, 0.0f);
#endif

	// CALIB 态：标定模块在 calib_mgr_poll() 中直接操作 FOC 链路施加电压，
	// 不走 cur_loop_run（避免被 IDLE 直通覆盖为零 PWM）
	// 但须刷新相电流采样, 供 R/Ld/Lq/flux 标定调用 foc.clarke/park 读取实时电流
	if (m->sys.top_state == TOP_FSM_CALIB)
	{
#if MOTOR_LOOP_ENABLE_DEV_DRIVER && defined(PHASE_CURRENT_RECONSTRUCT_EN) && PHASE_CURRENT_RECONSTRUCT_EN
		m->motor.phase_current.reconstruction_active = 0u;
#endif
		m->motor.phase_current.update(&m->motor.phase_current);
#if (MOTOR_LOOP_ENABLE_DEV_DRIVER) && defined(USE_DEV_POWER_MONITOR)
		if (synth_ibus)
		{
			const dev_phase_current_t *pc = &m->motor.phase_current;
			dev_power_monitor_synthesize_ibus(pc->current.a, pc->current.b, pc->current.c, bus_da, bus_db, bus_dc);
		}
#endif
		return;
	}

	// READY 态：采样三相电流 + FOC 变换(Clarke/Park)，但 PWM 输出零
	// 下管全导通(CCR=0)，三相绕组接GND，无电位差，电流为零，电机不转动
	if (m->sys.top_state == TOP_FSM_READY)
	{
		cascade_control_reset(&m->cascade);
		cur_loop_reset(&m->current);
		m->out.id_ref = 0.0f;
		m->out.iq_ref = 0.0f;

#if MOTOR_LOOP_ENABLE_DEV_DRIVER && defined(PHASE_CURRENT_RECONSTRUCT_EN) && PHASE_CURRENT_RECONSTRUCT_EN
		m->motor.phase_current.reconstruction_active = 0u;
#endif
		m->motor.phase_current.update(&m->motor.phase_current);
		m->motor.foc.clarke(&m->motor.foc);
		m->motor.foc.park(&m->motor.foc);
		m->motor.half_bridge.set_3pwm(&m->motor.half_bridge, 0, 0, 0);
		return;
	}

	// 其他非运行态（IDLE/FAULT/SAFETY）：外环复位，PWM 置零
	if (m->sys.top_state != TOP_FSM_RUN)
	{
		cascade_control_reset(&m->cascade);
		cur_loop_reset(&m->current);
		/* 清零 out，避免进入 RUN 态第一拍 vel_tick=false 时电流环用旧值 */
		m->out.id_ref = 0.0f;
		m->out.iq_ref = 0.0f;
		/* IDLE 直通：cur_loop_run 内部检测 ctrl_type==IDLE 后 PWM 置零 */
		DEV_DWT_MODULE_START(SYS_TIMER_RECORD_CUR_TOTAL);
		cur_loop_run(&m->current, &m->sys.motor.ref, &m->out);
		DEV_DWT_MODULE_STOP(SYS_TIMER_RECORD_CUR_TOTAL);
		return;
	}

	/* Position-based control cannot run before a manual/mechanical turn reference. */
	if (!m->position.valid && motor_loop_position_required(m->sys.ctrl_mode))
	{
		motor_loop_set_cmd(CONTROL_MODE_IDLE);
		cascade_control_reset(&m->cascade);
		cur_loop_reset(&m->current);
		m->out.id_ref = m->out.iq_ref = 0.0f;
		cur_loop_run(&m->current, &m->sys.motor.ref, &m->out);
#if (MOTOR_LOOP_ENABLE_DEV_DRIVER) && defined(USE_DEV_POWER_MONITOR)
		if (synth_ibus)
			dev_power_monitor_reset_synth_ibus();
#endif
#if (MOTOR_LOOP_ENABLE_DEV_DRIVER) && defined(PHASE_CURRENT_RECONSTRUCT_EN) && PHASE_CURRENT_RECONSTRUCT_EN
		fault_mgr_poll_phase_sum(0u, 0u, 0u, 0.0f);
#endif
		return;
	}
	/* Clamp mechanical boundaries in joint coordinates, then convert for unchanged PID. */
	motor_ref = m->sys.motor.ref;
	if (motor_ref.ctrl_type == REF_CTRL_POSITION)
		fault_mgr_clamp_pos(&motor_ref.pos);
	motor_ref.pos *= m->position.gear_ratio;
	motor_ref.vel *= m->position.gear_ratio;
	motor_ref.speed_lim *= m->position.gear_ratio;
	motor_ref.vel_ff *= m->position.gear_ratio;
	motor_ref.accel *= m->position.gear_ratio;
	motor_ref.torque /= motor_mode_torque_ratio(m->sys.motor.param);
	motor_ref.torque_ff /= motor_mode_torque_ratio(m->sys.motor.param);

	// step3: 位置环（分频）——仅 POSITION 模式需要
	if (pos_tick && m->sys.motor.ref.ctrl_type == REF_CTRL_POSITION)
	{
		DEV_DWT_MODULE_START(SYS_TIMER_RECORD_POS_LOOP); /* step3: 位置环 */
		cascade_control_run_position(&m->cascade, &motor_ref, &fb);
		DEV_DWT_MODULE_STOP(SYS_TIMER_RECORD_POS_LOOP);
	}

	// step4: 速度环 + 入环分发（分频）——跳过 VOLTAGE/DUTY/IDLE 直通模式
	if (vel_tick && m->sys.motor.ref.ctrl_type >= REF_CTRL_CURRENT)
	{
		DEV_DWT_MODULE_START(SYS_TIMER_RECORD_VEL_LOOP); /* step4: 速度环 */
		cascade_control_run(&m->cascade, &motor_ref, &fb, &m->out);
		DEV_DWT_MODULE_STOP(SYS_TIMER_RECORD_VEL_LOOP);
	}

	// step5: 电流环（基频）——传入完整 ref，内部按 ctrl_type 分流
	DEV_DWT_MODULE_START(SYS_TIMER_RECORD_CUR_TOTAL); /* step5: 电流环整体 */
	cur_loop_run(&m->current, &m->sys.motor.ref, &m->out);
	DEV_DWT_MODULE_STOP(SYS_TIMER_RECORD_CUR_TOTAL);
	if (m->current.protection_fault != 0u)
	{
		/* 本拍电流环已撤销 PWM；即使故障掩码关闭，也不能自动恢复失控驱动。 */
		float value = m->current.protection_value;
		fault_mgr_report_drive_stop(m->current.protection_fault, value);
		top_fsm_switch(&m->sys, TOP_FSM_FAULT);
		fault_mgr_sync_compat(&m->sys);
		m->out.id_ref = m->out.iq_ref = 0.0f;
		motor_loop_sync_state(m);
	}
#if (MOTOR_LOOP_ENABLE_DEV_DRIVER) && defined(PHASE_CURRENT_RECONSTRUCT_EN) && PHASE_CURRENT_RECONSTRUCT_EN
	if (m->sys.top_state == TOP_FSM_RUN)
	{
		const dev_phase_current_t *pc = &m->motor.phase_current;
		float phase_sum = pc->raw_current.a + pc->raw_current.b + pc->raw_current.c;
		fault_mgr_poll_phase_sum(pc->reconstruction_active, pc->valid_mask, pc->phase_sum_rejected, phase_sum);
		if (m->sys.top_state == TOP_FSM_FAULT)
		{
			m->motor.half_bridge.set_3pwm(&m->motor.half_bridge, 0u, 0u, 0u);
			fault_mgr_sync_compat(&m->sys);
			m->out.id_ref = m->out.iq_ref = 0.0f;
			motor_loop_sync_state(m);
		}
	}
#endif

#if (MOTOR_LOOP_ENABLE_DEV_DRIVER) && defined(USE_DEV_POWER_MONITOR)
	/* step6: 用本次电流采样和进入 ISR 时保存的占空比估算母线电流。 */
	if (synth_ibus)
	{
		DEV_DWT_MODULE_START(SYS_TIMER_RECORD_POWER_SYNTH); /* step6: 母线电流合成 */
		const dev_phase_current_t *pc = &m->motor.phase_current;
		if (m->sys.top_state != TOP_FSM_RUN || m->sys.motor.ref.ctrl_type == REF_CTRL_IDLE ||
			m->sys.motor.ref.ctrl_type == REF_CTRL_DUTY || !m->motor.half_bridge.output_enable)
		{
			dev_power_monitor_reset_synth_ibus();
		}
		else
		{
#if defined(PHASE_CURRENT_RECONSTRUCT_EN) && PHASE_CURRENT_RECONSTRUCT_EN
			/* 无效采样拍未刷新 pc->current，跳过合成以免用过期电流污染母线估算与保护。 */
			if (!pc->reconstruction_active || pc->sample_usable)
#endif
				dev_power_monitor_synthesize_ibus(pc->current.a, pc->current.b, pc->current.c, bus_da, bus_db, bus_dc);
		}
		DEV_DWT_MODULE_STOP(SYS_TIMER_RECORD_POWER_SYNTH);
	}
#endif
}

/** @brief 下发上层控制指令 */
void motor_loop_set_cmd(ctrl_mode_e cmd)
{
	if (s_motor_loop.position_config_busy && cmd != CONTROL_MODE_IDLE &&
		cmd != CONTROL_MODE_ESTOP && cmd != CONTROL_MODE_DISABLE && cmd != CONTROL_MODE_STOP)
		return;
	if (!s_motor_loop.position.valid && motor_loop_position_required(cmd))
		return;
	process_ctrl_cmd(&s_motor_loop.sys, cmd);
	motor_loop_sync_state(&s_motor_loop);
}

/**
 * @brief 汇总依赖位置的控制模式，保持协议入口和直接控制入口的检查一致。
 * @param cmd : 上层控制命令，见 ctrl_mode_e。
 * @return : true=模式依赖有效位置坐标；false=无此要求。
 */
bool motor_loop_position_required(ctrl_mode_e cmd)
{
	return cmd == CONTROL_MODE_HOLD || cmd == CONTROL_MODE_MIT ||
		(cmd >= CONTROL_MODE_POSITION && cmd <= CONTROL_MODE_POSITION_TORQUE) ||
		(cmd >= CONTROL_MODE_IMPEDANCE && cmd <= CONTROL_MODE_LANDING_BUFFER &&
		 cmd != CONTROL_MODE_ZERO_FORCE && cmd != CONTROL_MODE_COLLISION_DETECTION) ||
		(cmd >= CONTROL_MODE_PVT && cmd <= CONTROL_MODE_HOMING) ||
		cmd == CONTROL_MODE_ETHERCAT_CSP || cmd == CONTROL_MODE_PP ||
		cmd == CONTROL_MODE_ELECTRONIC_GEAR || cmd == CONTROL_MODE_ELECTRONIC_CAM ||
		cmd == CONTROL_MODE_STEP_DIR || cmd == CONTROL_MODE_ANALOG_INPUT ||
		cmd == CONTROL_MODE_PWM_INPUT || cmd == CONTROL_MODE_SAFE_TEACH ||
		(cmd == CONTROL_MODE_TEST_SWEEP_FREQ && s_motor_loop.sys.motor.sweep_test_mode == 5u);
}

/** @brief 坐标变化后清除旧位置目标、PP 轨迹和控制状态，防止使用旧坐标运动。 */
void motor_loop_position_resync(void)
{
	motor_loop_t *m = &s_motor_loop;
	motor_ctrl_t *ctrl = &m->sys.motor;
	ctrl->fb.pos = m->position.pos;
	ctrl->fb.vel = m->position.vel;
	ctrl->fb.position_valid = m->position.valid;
	ctrl->cmd.pos = m->position.pos;
	ctrl->cmd.vel = ctrl->cmd.vel_ff = 0.0f;
	ctrl->ref.pos = m->position.pos;
	ctrl->ref.vel = ctrl->ref.vel_ff = 0.0f;
	ctrl->pp.active = 0u;
	transition_mgr_on_top_fsm_change(&m->sys.trans_mgr, TOP_FSM_IDLE);
	cascade_control_reset(&m->cascade);
	usr.motor_state[M1].motion.position_rad = m->position.pos;
	usr.motor_state[M1].setpoint.pos_rad = m->position.pos;
	motor_observer_position_resync(m);
}

/** @brief 按实际坐标变化平移软限位；单圈零位差不包含被重建的整数圈。 */
static void motor_loop_position_shift_limits(float previous, float scale)
{
	motor_position_t *p = &s_motor_loop.position;
	if (isfinite(previous) && isfinite(p->pos))
	{
		fault_mgr_get_cfg()->soft_limit_min_rad =
			(fault_mgr_get_cfg()->soft_limit_min_rad - previous) * scale + p->pos;
		fault_mgr_get_cfg()->soft_limit_max_rad =
			(fault_mgr_get_cfg()->soft_limit_max_rad - previous) * scale + p->pos;
	}
}

/** @brief 配置热同步；参考类型不得由主机写入，来源由固件维护。 */
void motor_loop_position_reload(float ratio, float zero, uint32_t reference, bool saved)
{
	motor_position_t *p = &s_motor_loop.position;
	float previous = p->pos;
	float scale = p->gear_ratio / ratio;
	p->vel = s_motor_loop.motor.motor_param.slide_rad_s / ratio;
	motor_position_reconfigure(p, ratio, zero, reference, saved);
	motor_loop_position_shift_limits(previous, scale);
	motor_loop_position_resync();
}

/** @brief 存储成功后用同一采样快照提交零位，保留 IO 期间位移。 */
void motor_loop_position_commit_zero(const motor_position_zero_plan_t *plan)
{
	float previous = s_motor_loop.position.pos;
	motor_position_commit_zero(&s_motor_loop.position, plan);
	motor_loop_position_shift_limits(previous, 1.0f);
	motor_loop_position_resync();
}

/** @brief 几何参数变化后暂停旧坐标，下一次稳定采样自动重建，保留配置零位。 */
void motor_loop_position_invalidate(bool reanchor)
{
	motor_loop_t *m = &s_motor_loop;
	uint32_t primask = __get_PRIMASK();
	__disable_irq();
	/* 几何参数变化后重新采样建立原点，保留配置零位；稳定后自动恢复计算坐标。 */
	m->position.valid = false;
	if (reanchor)
		m->position.ready = false;
	motor_loop_position_resync();
	__set_PRIMASK(primask);
}
