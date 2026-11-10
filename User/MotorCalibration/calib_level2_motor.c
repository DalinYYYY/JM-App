/**
 * @file calib_level2_motor.c
 * @brief L2 电机电气身份辨识（相序/极对数/R/Ld/Lq/flux）
 * @note CALIB_CFG_L2_RL_USE_PROFILE=1 时，R/Ld/Lq 临时采用 motor_profile 默认值，
 *       不执行实测辨识；设为 0 恢复 DC 差分/高频幅值/低阻交流注入法。
 *       其他子模式保留实测流程。硬件访问通过 calib_hw 共享层，参数由
 *       calib_config.h 集中管理，结果写入 motor_param 与 motor_info_calib 提交接口，
 *       相序识别结果写入 encoder_param.enc_direction（开环旋转平均法）。
 */
#include <math.h>
#include <string.h>
#include "arm_math.h"
#include "calib_types.h"
#include "calib_config.h"
#include "calib_config_runtime.h" /* 运行期派生参数（替代 calib_config.h 的编译期派生宏）*/
#include "calib_mgr.h"
#include "calib_hw.h"
#include "dev_motor.h"
#include "motor_param.h"
#include "calib_step.h"
#include "calib_validate.h"
#include "motor_info_calib.h"
#if CALIB_CFG_L2_RL_USE_PROFILE
#include "motor_profile.h" /* 临时 R/L 假标定直接取编译期默认值，不取 Flash 旧值 */
#else
#include "calib_ac_injection.h" /* 交流注入法（低阻电机 R/Ld 辨识）*/
#endif
#if defined(USE_DEV_FLASH)
#include "motor_info_storage.h"
#endif

/* ===================== 模块私有状态（合并为单一结构体）===================== */
static struct
{
	uint8_t submode;
	calib_step_t step;          /* 统一状态机骨架（cur/tick/sample_cnt/sample_sum）*/
	calib_hw_session_t session; /* 标定电压会话（替换电角度回调 + 施加电压）*/
#if !CALIB_CFG_L2_RL_USE_PROFILE
	bool inductance_normal;     /* 启动时冻结分支，避免会话中途切换辨识方法 */
	struct
	{
		calib_motor_ident_t ident;
		bool active;
		calib_state_e terminal;
		float dt, saved_lpf_alpha, bias_v, ac_v, current_limit;
		float min_h, max_h;
		float last_angle, start_angle;
		uint32_t elapsed, stable_ticks, phase_tick, samples;
		float block_is, block_ic, block_us, block_uc;
		float sum_is, sum_ic, sum_us, sum_uc, sum_id, sum_iq, sum_i2;
		float block_l[CALIB_CFG_L2_L_BLOCK_COUNT];
		/* 最后一次质量指标保留供调试器查看；失败时不提交电机参数。 */
		volatile float result, ac_current, noise_ratio, block_spread;
	} inductance;
#endif
	float scan_ele_rad;         /* 开环扫描：当前命令电角度累加值(rad，不折返)，相序/极对数共用*/
	float accum_mech_deg;       /* 开环扫描：连续累加的机械角(deg，跨 360° 不 wrap)，相序/极对数共用*/
	float prev_mech_deg;        /* 开环扫描：上一 tick 角度读数(deg，用于差分)，相序/极对数共用*/
#if !CALIB_CFG_L2_RL_USE_PROFILE
	float test_voltage;         /* 本次 R/Ld/Lq 施加的测试电压 */
	float r_id_low;             /* R 两点差分法：低电压档稳态 id 均值（高档采样时暂存）*/
	/* 交流注入法上下文（低阻电机 R/Ld 辨识专用）*/
	calib_ac_injection_t ac_ctx;
#endif
	/* flux 会话：所有跨 poll 的保存值必须放在上下文，不能使用自动局部变量。 */
	calib_motor_ident_t flux_ident;
	float flux_dt;
	uint32_t flux_elapsed;
	uint32_t flux_stable_ticks;
	float flux_speed_ref;
	float flux_ele_travel;
	float flux_sum_sq;
	float flux_sum_we;
	float flux_sum_ed;
	float flux_sum_eq;
	float flux_id_start;
	float flux_iq_start;
	uint8_t flux_dt_comp_saved;
	bool flux_active;
	bool flux_vector_mode; /* 磁阻差异足够小时用反电势幅值，避免仅取 q 投影 */
	calib_state_e flux_terminal;
	calib_detail_e flux_last_issue;
	/* 独立于正常运行 PID 的本地速度/双轴电流 PI，不以旧磁链作电压前馈。 */
	float flux_target_speed;
	float flux_ramp_speed;
	float flux_current_limit;
	float flux_speed_kp, flux_speed_ki, flux_speed_integ;
	float flux_cur_kp_d, flux_cur_kp_q, flux_cur_ki;
	float flux_cur_integ_d, flux_cur_integ_q, flux_iq_ref;
	bool flux_drive_limited;
	/* 冻结最后一次采样/结果，供调试器区分电压、转速与零位问题。单位 V/A/rad/s/Wb。 */
	volatile struct
	{
		float ud, uq, id, iq, omega_e, ed, eq, result, std_ratio;
	} flux_diag;
} s_l2;

#if CALIB_CFG_L2_RL_USE_PROFILE
/**
 * @brief 临时 R/L 假标定：撤销激励，成功提交默认值后更新对应运行字段。
 * @note 不使用旧 motor_info 派生的相对校验范围，避免错误旧值阻止默认值回填。
 *       持久化层仍执行字段范围校验；提交失败时保留运行值并报告失败。
 */
static calib_state_e poll_profile_rl(uint8_t submode)
{
	const calib_io_t *io = calib_mgr_get_io();
	float value;
	float *target;
	int (*submit)(float);

	if (io == NULL || io->motor == NULL || io->param == NULL)
	{
		calib_mgr_set_fail_reason(CALIB_FAIL_SAMPLE_ABNORMAL);
		return CALIB_STATE_FAILED;
	}
	calib_hw_apply_zero(io->motor);
	calib_mgr_set_step(0u);
	switch (submode)
	{
		case CALIB_L2_RESISTANCE:
			value = MOTOR_R;
			target = &io->param->motor_base.r;
			submit = motor_info_calib_submit_r;
			break;
		case CALIB_L2_INDUCTANCE_D:
			value = MOTOR_LD;
			target = &io->param->motor_base.ld;
			submit = motor_info_calib_submit_ld;
			break;
		case CALIB_L2_INDUCTANCE_Q:
			value = MOTOR_LQ;
			target = &io->param->motor_base.lq;
			submit = motor_info_calib_submit_lq;
			break;
		default:
			return CALIB_STATE_FAILED;
	}
	if (!isfinite(value) || value <= 0.0f)
	{
		calib_mgr_set_fail_reason(CALIB_FAIL_OUT_OF_RANGE);
		return CALIB_STATE_FAILED;
	}
	if (submit(value) != 0)
	{
		calib_mgr_set_fail_reason(CALIB_FAIL_FLASH_WRITE);
		return CALIB_STATE_FAILED;
	}
	*target = value;
	calib_mgr_mark_done(CALIB_LEVEL2_MOTOR, submode);
	calib_step_reset(&s_l2.step);
	return CALIB_STATE_DONE;
}
#else
/* ===================== R 辨识 =====================
 * 正常阻值电机(R ≥ 0.5Ω)：两点差分法 R = ΔV/Δid
 *   单点 R=V/id 把命令电压当实际相压，会被死区/MOSFET-Rds/体二极管的恒定压降
 *   V_loss 系统性抬高（低测试电压下占比大）。本法在两个电流点各测稳态，相减
 *   抵消 V_loss：R = (V2 - V1) / (id2 - id1)。
 *
 *   STEP 0: 进入会话，施加低档电压 V1（theta=0 锁定 d 轴）
 *   STEP 1: 等待 V1 稳态
 *   STEP 2: 低档多次采样 id 取均值 → 暂存 r_id_low，切到高档 V2
 *   STEP 3: 等待 V2 稳态
 *   STEP 4: 高档多次采样 id 取均值 id2，R=(V2-V1)/(id2-r_id_low)，校验写入
 *
 * 低阻电机(R < 0.5Ω)：交流注入法（相敏检测分离 R/Ld）
 *   两点差分法对低阻电机失效：v_hi=test_current*r 过小（如 0.18V），
 *   v_lo 被死区估计 1.0V 抬高，导致 v_lo > v_hi 违反差分法前提。
 *   交流注入法在 d 轴施加 ud=U_dc+U_ac·sin(ωt)，通过相敏检测分离 R 和 Ld，
 *   同时输出 R 和 Ld，低阻电机标定 R 时顺便完成 Ld。
 *
 *   STEP 0: 进入会话 + 初始化交流注入上下文
 *   STEP 1: poll 交流注入（预热 + 采样 total_ticks 拍）
 *   STEP 2: 计算结果 R/Ld，校验写入，完成
 * ========================================================================= */
/** @brief 按电机阻值选择两点差分或交流注入法，辨识相电阻。 */
static calib_state_e poll_resistance(void)
{
	const calib_io_t *io = calib_mgr_get_io();
	dev_motor_t *m = io->motor;

	/* ---------- 低阻电机分支：交流注入法 ---------- */
	if (calib_is_low_r())
	{
		switch (s_l2.step.cur)
		{
			case 0: /* 进入会话 + 初始化交流注入上下文 */
				calib_hw_enter(&s_l2.session, m);
				calib_ac_injection_init(&s_l2.ac_ctx, &s_l2.session);
				calib_mgr_set_step(0);
				calib_step_next(&s_l2.step, 1);
				calib_mgr_set_step(1);
				return CALIB_STATE_RUNNING;

			case 1: /* poll 交流注入直到 total_ticks */
				calib_ac_injection_poll(&s_l2.ac_ctx);
				calib_mgr_set_progress_ratio(s_l2.ac_ctx.tick, s_l2.ac_ctx.total_ticks);
				if (s_l2.ac_ctx.tick < s_l2.ac_ctx.total_ticks)
					return CALIB_STATE_RUNNING;
				calib_step_next(&s_l2.step, 2);
				calib_mgr_set_step(2);
				return CALIB_STATE_RUNNING;

			case 2: /* 计算结果 R/Ld，校验写入 */
			{
				float R = 0.0f, Ld = 0.0f;
				calib_ac_injection_result(&s_l2.ac_ctx, &R, &Ld);
				/* 电流方向修正: R 物理上必须为正, 若 R<0 说明电流采样极性反向
				 * (IB/IC 通道 ADC 极性或 Clarke 公式符号约定与硬件不一致)。
				 * 交流注入法中 R 和 Ld 都依赖电流方向, 会同步变号,
				 * 故 R<0 时同时反转 R 和 Ld 即可修正。
				 * 注: 这是症状修复, 根因应排查板级电流传感器方向或 ADC 通道极性。*/
				if (isfinite(R) && R < 0.0f)
				{
					R = -R;
					Ld = -Ld;
				}
				if (!isfinite(R) || R <= 0.0f)
				{
					calib_mgr_set_fail_reason(CALIB_FAIL_SAMPLE_ABNORMAL);
					calib_hw_exit(&s_l2.session);
					return CALIB_STATE_FAILED;
				}
				if (!calib_validate_r(R))
				{
					calib_mgr_set_fail_reason(CALIB_FAIL_OUT_OF_RANGE);
					calib_hw_exit(&s_l2.session);
					return CALIB_STATE_FAILED;
				}
				(io->param)->motor_base.r = R;
				(void)motor_info_calib_submit_r(R);
				/* 交流注入法同时输出 Ld，校验通过则顺便写入并标记 Ld 完成 */
				if (isfinite(Ld) && Ld > 0.0f && calib_validate_ld(Ld))
				{
					(io->param)->motor_base.ld = Ld;
					(void)motor_info_calib_submit_ld(Ld);
					calib_mgr_mark_done(CALIB_LEVEL2_MOTOR, CALIB_L2_INDUCTANCE_D);
				}
				calib_hw_exit(&s_l2.session);
				calib_mgr_mark_done(CALIB_LEVEL2_MOTOR, CALIB_L2_RESISTANCE);
				calib_step_reset(&s_l2.step);
				return CALIB_STATE_DONE;
			}

			default:
				calib_mgr_set_fail_reason(CALIB_FAIL_TIMEOUT);
				calib_hw_exit(&s_l2.session);
				return CALIB_STATE_FAILED;
		}
	}

	/* ---------- 正常阻值电机分支：两点差分法 ---------- */
	uint32_t wait_ticks = calib_cfg_l2_r_test_ticks();
	uint32_t sample_count = calib_cfg_l2_r_sample_count();
	float point_ticks = (float)wait_ticks + (float)sample_count;
	switch (s_l2.step.cur)
	{
		case 0: /* 进入会话，施加低档电压 V1 */
			calib_hw_enter(&s_l2.session, m);
			s_l2.test_voltage = calib_cfg_l2_r_test_voltage_lo_v();
			calib_hw_apply_voltage(&s_l2.session, s_l2.test_voltage, 0.0f, 0.0f);
			calib_mgr_set_step(0);
			calib_step_next(&s_l2.step, 1);
			calib_mgr_set_step(1);
			return CALIB_STATE_RUNNING;

		case 1: /* 等待 V1 稳态 */
			calib_hw_apply_voltage(&s_l2.session, s_l2.test_voltage, 0.0f, 0.0f);
			calib_mgr_set_progress_ratio(s_l2.step.tick + 1u, 2.0f * point_ticks);
			if (calib_step_wait(&s_l2.step, calib_cfg_l2_r_test_ticks()))
				return CALIB_STATE_RUNNING;
			calib_step_next(&s_l2.step, 2);
			calib_mgr_set_step(2);
			return CALIB_STATE_RUNNING;

		case 2: /* 低档采样 id → 均值暂存，切高档 V2 */
		{
			calib_hw_apply_voltage(&s_l2.session, s_l2.test_voltage, 0.0f, 0.0f);
			m->foc.clarke(&m->foc); /* 刷新 i_alphaBeta（内部调 current_callback）*/
			m->foc.park(&m->foc);   /* 刷新 i_dq */
			float id = m->foc.i_dq.d;
			/* 用绝对值检查: 电流方向可能因板级(DRV8301 vs INA199B1)或 ADC 通道
			 * 极性不同而反转, 只要 |id| 足够大即说明电机有响应 */
			if (!isfinite(id) || fabsf(id) < 0.001f)
			{
				calib_mgr_set_fail_reason(CALIB_FAIL_SAMPLE_ABNORMAL);
				calib_hw_exit(&s_l2.session);
				return CALIB_STATE_FAILED;
			}
			calib_step_accumulate(&s_l2.step, id);
			calib_mgr_set_progress_ratio((float)wait_ticks + s_l2.step.sample_cnt, 2.0f * point_ticks);
			if (s_l2.step.sample_cnt < calib_cfg_l2_r_sample_count())
				return CALIB_STATE_RUNNING;
			s_l2.r_id_low = calib_step_average(&s_l2.step);      /* 暂存 V1 档 id 均值 */
			s_l2.step.sample_cnt = 0;                            /* 复位累加器供高档复用 */
			s_l2.step.sample_sum = 0.0f;
			s_l2.test_voltage = calib_cfg_l2_r_test_voltage_v(); /* 切到高档 V2 */
			calib_hw_apply_voltage(&s_l2.session, s_l2.test_voltage, 0.0f, 0.0f);
			calib_step_next(&s_l2.step, 3);
			calib_mgr_set_step(3);
			return CALIB_STATE_RUNNING;
		}

		case 3: /* 等待 V2 稳态 */
			calib_hw_apply_voltage(&s_l2.session, s_l2.test_voltage, 0.0f, 0.0f);
			calib_mgr_set_progress_ratio(point_ticks + s_l2.step.tick + 1u, 2.0f * point_ticks);
			if (calib_step_wait(&s_l2.step, calib_cfg_l2_r_test_ticks()))
				return CALIB_STATE_RUNNING;
			calib_step_next(&s_l2.step, 4);
			calib_mgr_set_step(4);
			return CALIB_STATE_RUNNING;

		case 4: /* 高档采样 id2，两点差分算 R，校验写入 */
		{
			calib_hw_apply_voltage(&s_l2.session, s_l2.test_voltage, 0.0f, 0.0f);
			m->foc.clarke(&m->foc);
			m->foc.park(&m->foc);
			float id = m->foc.i_dq.d;
			if (!isfinite(id) || fabsf(id) < 0.001f)
			{
				calib_mgr_set_fail_reason(CALIB_FAIL_SAMPLE_ABNORMAL);
				calib_hw_exit(&s_l2.session);
				return CALIB_STATE_FAILED;
			}
			calib_step_accumulate(&s_l2.step, id);
			calib_mgr_set_progress_ratio(point_ticks + wait_ticks + s_l2.step.sample_cnt, 2.0f * point_ticks);
			if (s_l2.step.sample_cnt < calib_cfg_l2_r_sample_count())
				return CALIB_STATE_RUNNING;

			float id_high = calib_step_average(&s_l2.step);
			float d_id = id_high - s_l2.r_id_low;
			float d_v = calib_cfg_l2_r_test_voltage_v() - calib_cfg_l2_r_test_voltage_lo_v();
			/* Δid 过小则差分放大噪声，判为异常 */
			if (!isfinite(d_id) || fabsf(d_id) < 0.001f)
			{
				calib_mgr_set_fail_reason(CALIB_FAIL_SAMPLE_ABNORMAL);
				calib_hw_exit(&s_l2.session);
				return CALIB_STATE_FAILED;
			}
			float R = d_v / d_id;
			if (!calib_validate_r(R))
			{
				calib_mgr_set_fail_reason(CALIB_FAIL_OUT_OF_RANGE);
				calib_hw_exit(&s_l2.session);
				return CALIB_STATE_FAILED;
			}
			(io->param)->motor_base.r = R;
			(void)motor_info_calib_submit_r(R);
			calib_hw_exit(&s_l2.session);
			calib_mgr_mark_done(CALIB_LEVEL2_MOTOR, CALIB_L2_RESISTANCE);
			calib_step_reset(&s_l2.step);
			return CALIB_STATE_DONE;
		}

		default:
			calib_mgr_set_fail_reason(CALIB_FAIL_TIMEOUT);
			calib_hw_exit(&s_l2.session);
			return CALIB_STATE_FAILED;
	}
}

/** @brief 电感会话退出时恢复相电流滤波，成功/失败/中止走同一清理路径。 */
static void inductance_cleanup(void)
{
	if (!s_l2.inductance.active)
		return;
	dev_motor_t *m = s_l2.session.motor;
	calib_hw_exit(&s_l2.session);
	m->phase_current.lpf_alpha = s_l2.inductance.saved_lpf_alpha;
	s_l2.session.motor = NULL;
	s_l2.inductance.active = false;
}

static calib_state_e inductance_finish(calib_state_e state, calib_fail_reason_e reason)
{
	inductance_cleanup();
	s_l2.inductance.terminal = state;
	s_l2.step.cur = 3u;
	if (state == CALIB_STATE_FAILED)
		calib_mgr_set_fail_reason(reason);
	return state;
}

/** @brief 原始编码器差值，处理 0/360 度跨界。 */
static float inductance_angle_delta(float current, float previous)
{
	float delta = current - previous;
	if (delta > 180.0f) delta -= 360.0f;
	if (delta < -180.0f) delta += 360.0f;
	return delta;
}

/**
 * @brief 由整周期电压/电流基波幅值辨识 L，不依赖未知的整拍相位延迟。
 * 离散 RL: i[k+1]=a*i[k]+(1-a)*u[k]/R, a=exp(-R*dt/L)。
 * g=(R*I/U)^2=(1-a)^2/((1-a)^2+2*a*(1-cos(w)))。
 * 保留 PWM 零阶保持的幅值关系，避免在较高注入频率下直接套连续阻抗公式。
 * d 轴偏置保持三相电流符号，固定的死区压降/ADC 零偏不进入交流基波。
 */
static bool inductance_from_amplitude(float is, float ic, float us, float uc,
                                     uint32_t samples, float *result)
{
	float i2 = is * is + ic * ic;
	float u2 = us * us + uc * uc;
	float r = s_l2.inductance.ident.r;
	if (samples == 0u || !isfinite(i2) || !isfinite(u2) || i2 <= 0.0f || u2 <= 0.0f)
		return false;
	float g = r * r * i2 / u2;
	/* 阻性占优时 L 对幅值误差过于敏感；无有效响应时也拒绝结果。 */
	if (!isfinite(g) || g <= 0.0f || g >= 0.9f)
		return false;
	float w = 6.283185307f / (float)CALIB_CFG_L2_L_PERIOD_TICKS;
	float h = g * (1.0f - cosf(w)) / (1.0f - g);
	float inv_a = 1.0f + h + sqrtf(h * (h + 2.0f));
	*result = r * s_l2.inductance.dt / logf(inv_a);
	return isfinite(*result) && *result > 0.0f;
}

/**
 * @brief 普通阻值电机共用 Ld/Lq 辨识：对齐、短周期正负激励、整窗质量校验。
 * q 轴使用零均值交流，d 轴直流偏置维持对齐；不再持续单向加 q 轴转矩。
 * 这是小信号、高频工作点的电感，仍须实机核对采样时刻、逆变器压降和磁饱和。
 */
static calib_state_e poll_inductance_normal(bool q_axis)
{
	const calib_io_t *io = calib_mgr_get_io();
	dev_motor_t *m = io->motor;
	const uint32_t period = CALIB_CFG_L2_L_PERIOD_TICKS;
	const uint32_t block_ticks = period * CALIB_CFG_L2_L_BLOCK_CYCLES;
	const uint32_t sample_ticks = CALIB_CFG_L2_LD_SAMPLE_COUNT;
	const uint32_t warmup_ticks = period * CALIB_CFG_L2_L_WARMUP_CYCLES;
	float dt = io->dt;

	if (s_l2.step.cur == 3u)
		return s_l2.inductance.terminal;
	if (s_l2.step.cur == 0u)
	{
		s_l2.inductance.ident = *calib_motor_ident_get();
		s_l2.inductance.dt = dt;
		s_l2.inductance.min_h = q_axis ? calib_cfg_lq_min_h() : calib_cfg_ld_min_h();
		s_l2.inductance.max_h = q_axis ? calib_cfg_lq_max_h() : calib_cfg_ld_max_h();
		float r = s_l2.inductance.ident.r;
		float peak = s_l2.inductance.ident.peak_current;
		float bias = 0.75f * calib_cfg_l2_r_test_voltage_v();
		float ac = q_axis ? calib_cfg_l2_lq_test_voltage_v() : calib_cfg_l2_ld_test_voltage_v();
		if (!isfinite(dt) || dt < 0.00005f || dt > 0.00015f ||
		    !isfinite(r) || r < CALIB_LOW_R_THRESHOLD || !isfinite(peak) || peak <= 0.0f ||
		    s_l2.inductance.ident.pole_pairs == 0u ||
		    !isfinite(bias) || bias <= 0.0f || !isfinite(ac) || ac <= 0.0f ||
		    !isfinite(s_l2.inductance.min_h) || !isfinite(s_l2.inductance.max_h) ||
		    s_l2.inductance.min_h <= 0.0f || s_l2.inductance.max_h <= s_l2.inductance.min_h)
			return inductance_finish(CALIB_STATE_FAILED, CALIB_FAIL_OUT_OF_RANGE);
		float vmax = CALIB_CFG_MAX_VOLTAGE_MAG_V;
		if (bias > 0.45f * vmax) bias = 0.45f * vmax;
		float ac_max = q_axis ? sqrtf(vmax * vmax - bias * bias) : vmax - bias;
		if (ac > ac_max) ac = ac_max;
		s_l2.inductance.bias_v = bias;
		s_l2.inductance.ac_v = ac;
		s_l2.inductance.current_limit = fminf(0.8f * peak, CALIB_CFG_MAX_TEST_CURRENT_A);
		calib_hw_enter(&s_l2.session, m);
		s_l2.inductance.saved_lpf_alpha = m->phase_current.lpf_alpha;
		/* 每拍读取本拍 ADC；旁路 abc LPF，避免未知滤波增益污染幅值。 */
		m->phase_current.lpf_alpha = 1.0f;
		s_l2.inductance.active = true;
		calib_hw_apply_voltage(&s_l2.session, 0.0f, 0.0f, 0.0f);
		s_l2.inductance.last_angle = calib_hw_get_encoder_raw_deg(m);
		calib_step_next(&s_l2.step, 1u);
		calib_mgr_set_step(1u);
		return CALIB_STATE_RUNNING;
	}

	m->phase_current.update(&m->phase_current);
	m->foc.clarke(&m->foc);
	m->foc.park(&m->foc);
	float id = m->foc.i_dq.d;
	float iq = m->foc.i_dq.q;
	float angle = calib_hw_get_encoder_raw_deg(m);
	if (!isfinite(id) || !isfinite(iq) || !isfinite(angle))
		return inductance_finish(CALIB_STATE_FAILED, CALIB_FAIL_SAMPLE_ABNORMAL);
	float current = sqrtf(id * id + iq * iq);
	if (current > s_l2.inductance.current_limit)
		return inductance_finish(CALIB_STATE_FAILED, CALIB_FAIL_OVER_CURRENT);

	if (s_l2.step.cur == 1u)
	{
		s_l2.inductance.elapsed++;
		uint32_t ramp_ticks = (uint32_t)(CALIB_CFG_L2_L_RAMP_S / dt);
		uint32_t min_ticks = (uint32_t)(CALIB_CFG_L2_L_ALIGN_MIN_S / dt);
		uint32_t motion_ticks = (uint32_t)(CALIB_CFG_L2_L_MOTION_WINDOW_S / dt);
		float ramp = fminf((float)s_l2.inductance.elapsed / (float)ramp_ticks, 1.0f);
		calib_hw_apply_voltage(&s_l2.session, s_l2.inductance.bias_v * ramp, 0.0f, 0.0f);
		if (s_l2.inductance.elapsed % motion_ticks == 0u)
		{
			float travel = inductance_angle_delta(angle, s_l2.inductance.last_angle);
			s_l2.inductance.last_angle = angle;
			if (fabsf(travel) <= CALIB_CFG_L2_L_STILL_DEG && s_l2.inductance.elapsed >= ramp_ticks)
				s_l2.inductance.stable_ticks += motion_ticks;
			else
				s_l2.inductance.stable_ticks = 0u;
		}
		calib_mgr_set_progress_ratio(40u * (s_l2.inductance.elapsed < min_ticks ?
		                             s_l2.inductance.elapsed : min_ticks), 100u * min_ticks);
		if (s_l2.inductance.elapsed >= min_ticks &&
		    s_l2.inductance.stable_ticks >= (uint32_t)(CALIB_CFG_L2_L_STILL_S / dt))
		{
			s_l2.inductance.start_angle = angle;
			calib_step_next(&s_l2.step, 2u);
			calib_mgr_set_step(2u);
		}
		else if (s_l2.inductance.elapsed >= (uint32_t)(CALIB_CFG_L2_L_ALIGN_MAX_S / dt))
			return inductance_finish(CALIB_STATE_FAILED, CALIB_FAIL_OVER_SPEED);
		return CALIB_STATE_RUNNING;
	}
	if (s_l2.step.cur != 2u)
		return inductance_finish(CALIB_STATE_FAILED, CALIB_FAIL_TIMEOUT);

	float travel = inductance_angle_delta(angle, s_l2.inductance.start_angle);
	float ele_travel = fabsf(travel) * (0.01745329252f * (float)s_l2.inductance.ident.pole_pairs);
	if (ele_travel > CALIB_CFG_L2_L_MAX_TRAVEL_ELE_RAD)
		return inductance_finish(CALIB_STATE_FAILED, CALIB_FAIL_OVER_SPEED);
	uint32_t tick = s_l2.inductance.phase_tick;
	float phase = 6.283185307f * (float)(tick % period) / (float)period;
	float sn = arm_sin_f32(phase), cs = arm_cos_f32(phase);
	float ac = s_l2.inductance.ac_v * sn;
	calib_hw_apply_voltage(&s_l2.session, s_l2.inductance.bias_v + (q_axis ? 0.0f : ac),
	                       q_axis ? ac : 0.0f, 0.0f);
	float ud, uq;
	if (!calib_hw_get_voltage_dq(m, 0.0f, &ud, &uq) || !isfinite(ud) || !isfinite(uq))
		return inductance_finish(CALIB_STATE_FAILED, CALIB_FAIL_SAMPLE_ABNORMAL);
	s_l2.inductance.phase_tick++;
	if (tick < warmup_ticks)
		return CALIB_STATE_RUNNING;
	float i = q_axis ? iq : id;
	float u = q_axis ? uq : ud;
	s_l2.inductance.block_is += i * sn;
	s_l2.inductance.block_ic += i * cs;
	s_l2.inductance.block_us += u * sn;
	s_l2.inductance.block_uc += u * cs;
	s_l2.inductance.sum_is += i * sn;
	s_l2.inductance.sum_ic += i * cs;
	s_l2.inductance.sum_us += u * sn;
	s_l2.inductance.sum_uc += u * cs;
	s_l2.inductance.sum_id += id;
	s_l2.inductance.sum_iq += iq;
	s_l2.inductance.sum_i2 += i * i;
	s_l2.inductance.samples++;
	uint32_t count = s_l2.inductance.samples;
	calib_mgr_set_progress_ratio(40u * sample_ticks + 59u * count, 100u * sample_ticks);
	if (count % block_ticks == 0u)
	{
		if (!inductance_from_amplitude(s_l2.inductance.block_is, s_l2.inductance.block_ic,
		                               s_l2.inductance.block_us, s_l2.inductance.block_uc,
		                               block_ticks, &s_l2.inductance.block_l[count / block_ticks - 1u]))
			return inductance_finish(CALIB_STATE_FAILED, CALIB_FAIL_SAMPLE_ABNORMAL);
		s_l2.inductance.block_is = s_l2.inductance.block_ic = 0.0f;
		s_l2.inductance.block_us = s_l2.inductance.block_uc = 0.0f;
	}
	if (count < sample_ticks)
		return CALIB_STATE_RUNNING;

	float result;
	if (!inductance_from_amplitude(s_l2.inductance.sum_is, s_l2.inductance.sum_ic,
	                               s_l2.inductance.sum_us, s_l2.inductance.sum_uc, count, &result))
		return inductance_finish(CALIB_STATE_FAILED, CALIB_FAIL_SAMPLE_ABNORMAL);
	float n = (float)count;
	float i_amp = 2.0f * sqrtf(s_l2.inductance.sum_is * s_l2.inductance.sum_is +
	                          s_l2.inductance.sum_ic * s_l2.inductance.sum_ic) / n;
	float mean_id = s_l2.inductance.sum_id / n, mean_iq = s_l2.inductance.sum_iq / n;
	float mean_i = q_axis ? mean_iq : mean_id;
	float residual = fmaxf(0.0f, s_l2.inductance.sum_i2 / n - mean_i * mean_i - 0.5f * i_amp * i_amp);
	s_l2.inductance.result = result;
	s_l2.inductance.ac_current = i_amp;
	s_l2.inductance.noise_ratio = sqrtf(2.0f * residual / n) / i_amp;
	for (uint32_t b = 0u; b < CALIB_CFG_L2_L_BLOCK_COUNT; b++)
	{
		float spread = fabsf(s_l2.inductance.block_l[b] - result) / result;
		if (spread > s_l2.inductance.block_spread) s_l2.inductance.block_spread = spread;
	}
	/* 偏置电流须足以保持各相符号，避免换向死区非线性进入交流基波。 */
	float bias_required = 2.0f * i_amp + (q_axis ? 2.0f * fabsf(mean_iq) : 0.0f);
	if (i_amp < CALIB_CFG_L2_L_MIN_AC_CURRENT_A || mean_id < bias_required ||
	    !isfinite(s_l2.inductance.noise_ratio) ||
	    s_l2.inductance.noise_ratio > CALIB_CFG_L2_L_NOISE_RATIO_MAX ||
	    s_l2.inductance.block_spread > CALIB_CFG_L2_L_BLOCK_SPREAD_MAX)
		return inductance_finish(CALIB_STATE_FAILED, CALIB_FAIL_SAMPLE_ABNORMAL);
	if (result < s_l2.inductance.min_h || result > s_l2.inductance.max_h)
		return inductance_finish(CALIB_STATE_FAILED, CALIB_FAIL_OUT_OF_RANGE);
	inductance_cleanup(); /* 先撤销激励，再向参数服务提交结果。 */
	int submitted = q_axis ? motor_info_calib_submit_lq(result) : motor_info_calib_submit_ld(result);
	if (submitted != 0)
		return inductance_finish(CALIB_STATE_FAILED, CALIB_FAIL_FLASH_WRITE);
	if (q_axis) io->param->motor_base.lq = result;
	else io->param->motor_base.ld = result;
	calib_mgr_mark_done(CALIB_LEVEL2_MOTOR, q_axis ? CALIB_L2_INDUCTANCE_Q : CALIB_L2_INDUCTANCE_D);
	return inductance_finish(CALIB_STATE_DONE, CALIB_FAIL_NONE);
}

/* ===================== Ld 辨识 =====================
 * 正常阻值电机(R ≥ 0.5Ω)：使用共用高频幅值辨识流程。
 *
 * 低阻电机(R < 0.5Ω)：交流注入法辨识 + 失败回退 motor_info 默认值
 *   阶跃响应法对低阻电机失效：ud=0.234V < 死区 0.5V，did_dt 被死区非线性扭曲。
 *   交流注入法在 d 轴注入 ud=U_dc+U_ac·sin(ωt)，相敏检测分离 R 和 Ld。
 *   若交流注入法结果校验失败（低阻电机 I_ac 小、φ 小，Ld 噪声大），
 *   回退使用 motor_info 中的 Ld 默认值（上位机预设或手册值），标记完成。
 *   这是低阻电机工程实践：Ld 标定难度高，常用手册值或离线辨识。
 *
 *   STEP 0: 进入会话 + 初始化交流注入上下文
 *   STEP 1: poll 交流注入直到 total_ticks
 *   STEP 2: 计算结果，校验 Ld：
 *           - 通过 → 写入实测值
 *           - 失败 → 回退 motor_info 默认 Ld，仍标记完成
 * ============================================================ */
/** @brief 按电机阻值选择高频幅值或低阻交流注入法，辨识 d 轴电感。 */
static calib_state_e poll_inductance_d(void)
{
	const calib_io_t *io = calib_mgr_get_io();
	dev_motor_t *m = io->motor;

	/* ---------- 低阻电机分支：交流注入法 + 失败回退 ---------- */
	if (!s_l2.inductance_normal)
	{
		switch (s_l2.step.cur)
		{
			case 0: /* 进入会话 + 初始化交流注入上下文 */
				calib_hw_enter(&s_l2.session, m);
				calib_ac_injection_init(&s_l2.ac_ctx, &s_l2.session);
				calib_mgr_set_step(0);
				calib_step_next(&s_l2.step, 1);
				calib_mgr_set_step(1);
				return CALIB_STATE_RUNNING;

			case 1: /* poll 交流注入直到 total_ticks */
				calib_ac_injection_poll(&s_l2.ac_ctx);
				calib_mgr_set_progress_ratio(s_l2.ac_ctx.tick, s_l2.ac_ctx.total_ticks);
				if (s_l2.ac_ctx.tick < s_l2.ac_ctx.total_ticks)
					return CALIB_STATE_RUNNING;
				calib_step_next(&s_l2.step, 2);
				calib_mgr_set_step(2);
				return CALIB_STATE_RUNNING;

			case 2: /* 计算结果，校验 Ld，失败则回退默认值 */
			{
				float R = 0.0f, Ld = 0.0f;
				calib_ac_injection_result(&s_l2.ac_ctx, &R, &Ld);
				/* 电流方向修正（与 R 标定同逻辑）*/
				if (isfinite(R) && R < 0.0f)
				{
					R = -R;
					Ld = -Ld;
				}

				int ld_ok = isfinite(Ld) && Ld > 0.0f && calib_validate_ld(Ld);
				if (ld_ok)
				{
					/* 交流注入法结果可信，写入实测值 */
					(io->param)->motor_base.ld = Ld;
					(void)motor_info_calib_submit_ld(Ld);
					/* 顺便刷新 R（如果 R 校验通过）*/
					if (isfinite(R) && R > 0.0f && calib_validate_r(R))
					{
						(io->param)->motor_base.r = R;
						(void)motor_info_calib_submit_r(R);
					}
				}
				else
				{
					/* 交流注入法失败（低阻电机 Ld 噪声大），
					 * 回退使用 motor_info 默认 Ld（上位机预设或手册值），
					 * 不写入新值，仅标记标定完成。
					 * 注: 用户可通过上位机 0xE7 手动写入精确 Ld。*/
					float default_ld = calib_motor_ident_get()->ld;
					if (!isfinite(default_ld) || default_ld <= 0.0f || !calib_validate_ld(default_ld))
					{
						/* 默认值也非法，无法回退 */
						calib_mgr_set_fail_reason(CALIB_FAIL_OUT_OF_RANGE);
						calib_hw_exit(&s_l2.session);
						return CALIB_STATE_FAILED;
					}
					(io->param)->motor_base.ld = default_ld;
					/* 不调 motor_info_calib_submit_ld，保留 motor_info 中的原值 */
				}
				calib_hw_exit(&s_l2.session);
				calib_mgr_mark_done(CALIB_LEVEL2_MOTOR, CALIB_L2_INDUCTANCE_D);
				calib_step_reset(&s_l2.step);
				return CALIB_STATE_DONE;
			}

			default:
				calib_mgr_set_fail_reason(CALIB_FAIL_TIMEOUT);
				calib_hw_exit(&s_l2.session);
				return CALIB_STATE_FAILED;
		}
	}

	return poll_inductance_normal(false);
}

/* ===================== Lq 辨识 =====================
 * 正常阻值电机(R ≥ 0.5Ω)：使用共用高频幅值辨识流程。
 *
 * 低阻电机(R < 0.5Ω)：SPMSM 假设 Lq = Ld
 *   低阻电机多为表贴式(SPMSM)，交直轴电感近似相等 Lq ≈ Ld。
 *   阶跃响应法对低阻电机失效（与 Ld 同理：测试电压 < 死区），
 *   交流注入法在 q 轴注入会产生力矩导致电机转动，无法稳定采样。
 *   故低阻电机直接复用 Ld 值作为 Lq，这是 SPMSM 的工程合理假设。
 *   依赖：Ld 必须已标定（R 标定时通过交流注入法顺便完成，或独立 Ld 标定）。
 * ============================================================ */
/** @brief 普通阻值电机用高频幅值辨识 Lq；低阻电机按 SPMSM 假设复用 Ld。 */
static calib_state_e poll_inductance_q(void)
{
	const calib_io_t *io = calib_mgr_get_io();

	/* ---------- 低阻电机分支：SPMSM 假设 Lq = Ld ---------- */
	if (!s_l2.inductance_normal)
	{
		float Ld = calib_motor_ident_get()->ld;
		if (!isfinite(Ld) || Ld <= 0.0f)
		{
			/* Ld 未标定，无法复用 */
			calib_mgr_set_fail_reason(CALIB_FAIL_DEP_NOT_MET);
			return CALIB_STATE_FAILED;
		}
		if (!calib_validate_lq(Ld))
		{
			calib_mgr_set_fail_reason(CALIB_FAIL_OUT_OF_RANGE);
			return CALIB_STATE_FAILED;
		}
		(io->param)->motor_base.lq = Ld;
		(void)motor_info_calib_submit_lq(Ld);
		calib_mgr_mark_done(CALIB_LEVEL2_MOTOR, CALIB_L2_INDUCTANCE_Q);
		return CALIB_STATE_DONE;
	}

	return poll_inductance_normal(true);
}
#endif /* CALIB_CFG_L2_RL_USE_PROFILE */

/**
 * @brief 磁链：使用已提交的 PWM 电压、稳速窗口和完整 dq 方程。
 * e_q = u_q - R*i_q - we*Ld*i_d - Lq*di_q/dt = we*flux。
 * e_d = u_d - R*i_d + we*Lq*i_q - Ld*di_d/dt 应接近零；
 * Ld≈Lq 时取完整反电势幅值；显著凸极电机仍要求坐标对齐。
 */
static void flux_cleanup(void)
{
	const calib_io_t *io = calib_mgr_get_io();
	if (io != NULL && io->motor != NULL)
		calib_hw_apply_zero(io->motor);
	if (s_l2.flux_active && io != NULL && io->param != NULL)
		io->param->current_loop.deadtime_comp_enable = s_l2.flux_dt_comp_saved;
	s_l2.flux_active = false;
}

/**
 * @brief 结束磁链辨识，恢复硬件和控制状态并记录结果状态及失败原因。
 * @param state : 标定结束状态。
 * @param reason : 失败原因；成功时使用 CALIB_FAIL_NONE。
 * @return : 传入的结束状态。
 */
static calib_state_e flux_finish(calib_state_e state, calib_fail_reason_e reason)
{
	flux_cleanup();
	s_l2.flux_terminal = state;
	if (state == CALIB_STATE_FAILED)
		calib_mgr_set_fail_reason(reason);
	return state;
}

/**
 * @brief 记录磁链失败细节后执行统一退出清理。
 * @param reason : 失败原因。
 * @param detail : 磁链失败分支细节码。
 * @return : CALIB_STATE_FAILED。
 */
static calib_state_e flux_fail(calib_fail_reason_e reason, calib_detail_e detail)
{
	calib_mgr_set_detail(detail);
	return flux_finish(CALIB_STATE_FAILED, reason);
}

/**
 * @brief 一次瞬时扰动不代表整个标定失败，但须丢弃整个窗口，不能只挑正样本。
 * 保留总运行时间和原配置，重新等稳速；持续扰动仍由 8s 时限中止。
 */
static calib_state_e flux_restart_window(calib_detail_e detail)
{
	calib_step_reset(&s_l2.step);
	calib_step_next(&s_l2.step, 1);
	s_l2.flux_stable_ticks = 0u;
	s_l2.flux_ele_travel = 0.0f;
	s_l2.flux_sum_sq = 0.0f;
	s_l2.flux_sum_we = 0.0f;
	s_l2.flux_sum_ed = 0.0f;
	s_l2.flux_sum_eq = 0.0f;
	s_l2.flux_last_issue = detail;
	calib_mgr_set_step(1);
	calib_mgr_set_detail(detail);
	return CALIB_STATE_RUNNING;
}

/** @brief 先刷新 ADC/Park，再读取此前已提交的 PWM 电压。 */
static calib_fail_reason_e flux_read_sample(dev_motor_t *m)
{
	m->phase_current.update(&m->phase_current);
	m->foc.clarke(&m->foc);
	m->foc.park(&m->foc);
	float id = m->foc.i_dq.d, iq = m->foc.i_dq.q;
	float omega_m = m->motor_param.slide_rad_s, ud, uq;
	if (!isfinite(id) || !isfinite(iq) || !isfinite(omega_m))
	{
		calib_mgr_set_detail(CALIB_DETAIL_FLUX_NONFINITE);
		return CALIB_FAIL_SAMPLE_ABNORMAL;
	}
	if (!calib_hw_get_voltage_dq(m, calib_deadtime_voltage_v(), &ud, &uq))
	{
		calib_mgr_set_detail(CALIB_DETAIL_FLUX_VOLTAGE_INVALID);
		return CALIB_FAIL_SAMPLE_ABNORMAL;
	}
	if (id * id + iq * iq > s_l2.flux_ident.peak_current * s_l2.flux_ident.peak_current)
	{
		calib_mgr_set_detail(CALIB_DETAIL_NONE);
		return CALIB_FAIL_OVER_CURRENT;
	}
	if (fabsf(omega_m) > s_l2.flux_ident.max_speed)
	{
		calib_mgr_set_detail(CALIB_DETAIL_NONE);
		return CALIB_FAIL_OVER_SPEED;
	}
	s_l2.flux_diag.ud = ud;
	s_l2.flux_diag.uq = uq;
	s_l2.flux_diag.id = id;
	s_l2.flux_diag.iq = iq;
	s_l2.flux_diag.omega_e = omega_m * (float)s_l2.flux_ident.pole_pairs;
	return CALIB_FAIL_NONE;
}

/** @brief 将标定控制量对称限制在正负 limit 内。 */
static float flux_clamp(float x, float limit)
{
	return x > limit ? limit : x < -limit ? -limit : x;
}

/**
 * @brief 校验磁链运行条件并初始化本地限流速度环和电流环。
 * @param io : 有效硬件会话接口，须包含电机、参数和正控制周期。
 * @return : true=本地闭环初始化成功；false=运行条件或电气参数非法。
 */
static bool flux_drive_init(const calib_io_t *io)
{
	float j = io->param->motor_base.inertia;
	float kt = io->param->motor_base.kt;
	float limit = calib_test_current_actual_a();
#if defined(USE_DEV_FLASH)
	const motor_info_t *info = motor_info_storage_get();
	if (info != NULL)
	{
		j = info->blocks.motor_calib.rotor_inertia;
		kt = info->blocks.motor_calib.torque_constant;
		float configured = info->blocks.motor_calib.calibration_current;
		if (isfinite(configured) && configured > 0.0f && configured < limit)
			limit = configured;
	}
#endif
	/* J/Kt 仅用于调速增益；不参与磁链结果方程，也不使用反电势前馈。 */
	if (!isfinite(kt) || kt <= 0.0f)
		kt = 1.5f * (float)s_l2.flux_ident.pole_pairs * s_l2.flux_ident.flux;
	if (!isfinite(j) || j <= 0.0f || !isfinite(kt) || kt <= 0.0f || !isfinite(limit) || limit <= 0.0f)
		return false;
	if (limit > 0.5f * s_l2.flux_ident.peak_current)
		limit = 0.5f * s_l2.flux_ident.peak_current;
	s_l2.flux_current_limit = limit;
	s_l2.flux_target_speed = calib_cfg_l2_flux_target_speed_clamped_rad_s();
	if (!isfinite(s_l2.flux_target_speed) || s_l2.flux_target_speed <= 0.0f || s_l2.flux_target_speed >= s_l2.flux_ident.max_speed)
		return false;
	float wc = 6.283185307f * CALIB_CFG_L2_FLUX_SPEEDLOOP_BW_HZ;
	s_l2.flux_speed_kp = fminf(j * wc / kt, 0.5f);
	s_l2.flux_speed_ki = fminf(j * wc * wc / (4.0f * kt), 10.0f);
	wc = 6.283185307f * fminf(CALIB_CFG_L2_FLUX_CURLOOP_BW_HZ, 0.05f / s_l2.flux_dt);
	s_l2.flux_cur_kp_d = wc * s_l2.flux_ident.ld;
	s_l2.flux_cur_kp_q = wc * s_l2.flux_ident.lq;
	s_l2.flux_cur_ki = wc * s_l2.flux_ident.r;
	if (!isfinite(s_l2.flux_speed_kp) || !isfinite(s_l2.flux_speed_ki) || !isfinite(s_l2.flux_cur_kp_d) || !isfinite(s_l2.flux_cur_kp_q) || !isfinite(s_l2.flux_cur_ki))
		return false;
	s_l2.flux_ramp_speed = s_l2.flux_speed_integ = s_l2.flux_iq_ref = 0.0f;
	s_l2.flux_cur_integ_d = s_l2.flux_cur_integ_q = 0.0f;
	s_l2.flux_drive_limited = false;
	return true;
}

/**
 * @brief id=0，速度 PI 给出受限 iq。电压限幅后回算积分，避免持续饱和。
 * 只用 R/L 解耦；旧 flux/Kt 不会作为已知反电势代入采样。
 */
static bool flux_drive(dev_motor_t *m)
{
	float dt = s_l2.flux_dt, limit = s_l2.flux_current_limit;
	s_l2.flux_ramp_speed = fminf(s_l2.flux_target_speed, s_l2.flux_ramp_speed + s_l2.flux_target_speed * dt / CALIB_CFG_L2_FLUX_SPEED_RAMP_S);
	float err = s_l2.flux_ramp_speed - m->motor_param.slide_rad_s;
	float integ = flux_clamp(s_l2.flux_speed_integ + s_l2.flux_speed_ki * err * dt, limit);
	float raw_iq = s_l2.flux_speed_kp * err + integ;
	float iq_cmd = flux_clamp(raw_iq, limit);
	if (fabsf(raw_iq) <= limit || err * raw_iq < 0.0f)
		s_l2.flux_speed_integ = integ;
	float slew = limit * dt / CALIB_CFG_L2_FLUX_CURRENT_RAMP_S;
	s_l2.flux_iq_ref += flux_clamp(iq_cmd - s_l2.flux_iq_ref, slew);
	float id = s_l2.flux_diag.id, iq = s_l2.flux_diag.iq, we = s_l2.flux_diag.omega_e;
	float err_d = -id, err_q = s_l2.flux_iq_ref - iq;
	float vd_ff = -we * s_l2.flux_ident.lq * iq;
	float vq_ff = we * s_l2.flux_ident.ld * id;
	float ud = s_l2.flux_cur_kp_d * err_d + s_l2.flux_cur_integ_d + s_l2.flux_cur_ki * err_d * dt + vd_ff;
	float uq = s_l2.flux_cur_kp_q * err_q + s_l2.flux_cur_integ_q + s_l2.flux_cur_ki * err_q * dt + vq_ff;
	float mag = sqrtf(ud * ud + uq * uq);
	if (!isfinite(ud) || !isfinite(uq) || !isfinite(mag) || !isfinite(raw_iq))
		return false;
	if (mag > CALIB_CFG_MAX_VOLTAGE_MAG_V)
	{
		float scale = CALIB_CFG_MAX_VOLTAGE_MAG_V / mag;
		ud *= scale;
		uq *= scale;
	}
	s_l2.flux_cur_integ_d = flux_clamp(ud - vd_ff - s_l2.flux_cur_kp_d * err_d, CALIB_CFG_MAX_VOLTAGE_MAG_V);
	s_l2.flux_cur_integ_q = flux_clamp(uq - vq_ff - s_l2.flux_cur_kp_q * err_q, CALIB_CFG_MAX_VOLTAGE_MAG_V);
	s_l2.flux_drive_limited = fabsf(raw_iq) >= limit || mag >= CALIB_CFG_MAX_VOLTAGE_MAG_V;
	calib_hw_apply_voltage(&s_l2.session, ud, uq, m->motor_param.ele_radian);
	return true;
}

/**
 * @brief 预热至少 2s、连续稳速 100ms，再覆盖至少 0.5s 和 2 个电周期。
 * 用窗口端点积分扣除 L*di/dt，检查方差及 d 轴一致性。
 * 所有失败/中止保留旧磁链并恢复配置，无默认值假成功回退。
 */
static calib_state_e poll_flux_linkage(void)
{
	const calib_io_t *io = calib_mgr_get_io();
	if (s_l2.flux_terminal != CALIB_STATE_RUNNING)
		return s_l2.flux_terminal;
	if (io == NULL || io->motor == NULL || io->param == NULL)
		return flux_fail(CALIB_FAIL_DEP_NOT_MET, CALIB_DETAIL_FLUX_PARAM_INVALID);
	dev_motor_t *m = io->motor;
	if (s_l2.step.cur != 0 && ++s_l2.flux_elapsed * s_l2.flux_dt > CALIB_CFG_L2_FLUX_MAX_TIME_S)
	{
		if (s_l2.flux_drive_limited)
			return flux_fail(CALIB_FAIL_TIMEOUT, CALIB_DETAIL_FLUX_DRIVE_LIMIT);
		if (s_l2.flux_last_issue != CALIB_DETAIL_NONE)
			return flux_fail(CALIB_FAIL_TIMEOUT, s_l2.flux_last_issue);
		return flux_fail(fabsf(s_l2.flux_diag.omega_e) < CALIB_CFG_L2_FLUX_OMEGA_E_MIN_RAD_S ? CALIB_FAIL_MOTOR_STUCK : CALIB_FAIL_TIMEOUT, CALIB_DETAIL_FLUX_NOT_STABLE);
	}
	switch (s_l2.step.cur)
	{
		case 0:
		{
			s_l2.flux_ident = *calib_motor_ident_get();
			const calib_motor_ident_t *p = &s_l2.flux_ident;
			if (!isfinite(s_l2.flux_dt) || s_l2.flux_dt <= 0.0f || !isfinite(p->r) || p->r <= 0.0f || !isfinite(p->ld) || p->ld <= 0.0f || !isfinite(p->lq) || p->lq <= 0.0f || !isfinite(p->flux)
			    || p->flux <= 0.0f || !isfinite(p->peak_current) || p->peak_current <= 0.0f || !isfinite(p->max_speed) || p->max_speed <= 0.0f || p->pole_pairs == 0u || p->pole_pairs > 128u)
				return flux_fail(CALIB_FAIL_DEP_NOT_MET, CALIB_DETAIL_FLUX_PARAM_INVALID);
			if (m->motor_param.poles != p->pole_pairs)
				return flux_fail(CALIB_FAIL_DEP_NOT_MET, CALIB_DETAIL_FLUX_POLE_PAIRS_MISMATCH);
			s_l2.flux_vector_mode = fabsf(p->ld - p->lq) * p->peak_current <= CALIB_CFG_L2_FLUX_SALIENCY_ERR_MAX * p->flux;
			s_l2.session.motor = m;
			s_l2.session.orig_ele_cb = NULL; /* 保留实时电角度回调 */
			s_l2.session.forced_ele_angle = 0.0f;
			if (!flux_drive_init(io))
				return flux_fail(CALIB_FAIL_OUT_OF_RANGE, CALIB_DETAIL_FLUX_PARAM_INVALID);
			s_l2.flux_dt_comp_saved = io->param->current_loop.deadtime_comp_enable;
			s_l2.flux_active = true;
			io->param->current_loop.deadtime_comp_enable = 0u;
			s_l2.flux_stable_ticks = 0u;
			s_l2.flux_ele_travel = s_l2.flux_sum_sq = s_l2.flux_sum_we = 0.0f;
			s_l2.flux_sum_ed = s_l2.flux_sum_eq = 0.0f;
			s_l2.flux_diag.result = s_l2.flux_diag.std_ratio = 0.0f;
			calib_step_next(&s_l2.step, 1);
			calib_mgr_set_step(1);
			return CALIB_STATE_RUNNING;
		}
		case 1:
		case 2:
		{
			calib_fail_reason_e reason = flux_read_sample(m);
			if (reason != CALIB_FAIL_NONE)
				return flux_finish(CALIB_STATE_FAILED, reason);
			float we = s_l2.flux_diag.omega_e;
			float spin_ticks = CALIB_CFG_L2_FLUX_SPIN_TIME_S / s_l2.flux_dt;
			float sample_ticks = fmaxf((float)calib_cfg_l2_flux_sample_count(),
				CALIB_CFG_L2_FLUX_MIN_ELE_CYCLES * 6.283185307f /
				(s_l2.flux_target_speed * (float)s_l2.flux_ident.pole_pairs * s_l2.flux_dt));
			/* 读回已施加电压后再提交下一拍；CCR 读回包含软件/调制/半桥限幅。 */
			if (!flux_drive(m))
				return flux_fail(CALIB_FAIL_SAMPLE_ABNORMAL, CALIB_DETAIL_FLUX_NONFINITE);
			if (s_l2.step.cur == 1)
			{
				float target_we = s_l2.flux_target_speed * (float)s_l2.flux_ident.pole_pairs;
				if (we < CALIB_CFG_L2_FLUX_OMEGA_E_MIN_RAD_S || fabsf(we - target_we) > CALIB_CFG_L2_FLUX_SPEED_STABLE_RATIO * target_we)
					s_l2.flux_stable_ticks = 0u;
				else if (s_l2.flux_stable_ticks == 0u || fabsf(we - s_l2.flux_speed_ref) > CALIB_CFG_L2_FLUX_SPEED_STABLE_RATIO * s_l2.flux_speed_ref)
				{
					s_l2.flux_speed_ref = we;
					s_l2.flux_stable_ticks = 1u;
				}
				else if (s_l2.flux_stable_ticks < CALIB_CFG_L2_FLUX_SPEED_STABLE_WINDOW)
					++s_l2.flux_stable_ticks;
				calib_mgr_set_progress_ratio(fminf((float)s_l2.flux_elapsed, spin_ticks), spin_ticks + sample_ticks);
				if (s_l2.flux_elapsed * s_l2.flux_dt < CALIB_CFG_L2_FLUX_SPIN_TIME_S || s_l2.flux_stable_ticks < CALIB_CFG_L2_FLUX_SPEED_STABLE_WINDOW)
					return CALIB_STATE_RUNNING;
				s_l2.flux_id_start = s_l2.flux_diag.id;
				s_l2.flux_iq_start = s_l2.flux_diag.iq;
				/* 闭环围绕目标速度摆动，窗口基准固定在目标，避免把一侧
				 * 波峰/波谷锁成中心而误拒绝另一侧正常的 ±5% 波动。 */
				s_l2.flux_speed_ref = target_we;
				calib_mgr_set_detail(CALIB_DETAIL_NONE);
				calib_step_next(&s_l2.step, 2);
				calib_mgr_set_step(2);
				return CALIB_STATE_RUNNING;
			}
			if (we < CALIB_CFG_L2_FLUX_OMEGA_E_MIN_RAD_S)
				return flux_restart_window(CALIB_DETAIL_FLUX_SPEED_LOW);
			if (fabsf(we - s_l2.flux_speed_ref) > CALIB_CFG_L2_FLUX_SPEED_STABLE_RATIO * s_l2.flux_speed_ref)
				return flux_restart_window(CALIB_DETAIL_FLUX_SPEED_UNSTABLE);
			float id = s_l2.flux_diag.id, iq = s_l2.flux_diag.iq;
			float ed = s_l2.flux_diag.ud - s_l2.flux_ident.r * id + we * s_l2.flux_ident.lq * iq;
			float eq = s_l2.flux_diag.uq - s_l2.flux_ident.r * iq - we * s_l2.flux_ident.ld * id;
			float flux_k = (s_l2.flux_vector_mode ? sqrtf(ed * ed + eq * eq) : eq) / we;
			if (!isfinite(flux_k) || !isfinite(ed))
				return flux_fail(CALIB_FAIL_SAMPLE_ABNORMAL, CALIB_DETAIL_FLUX_NONFINITE);
			if (flux_k <= 0.0f)
				return flux_restart_window(CALIB_DETAIL_FLUX_EMF_NONPOSITIVE);
			calib_step_accumulate(&s_l2.step, flux_k);
			s_l2.flux_sum_sq += flux_k * flux_k;
			s_l2.flux_sum_we += we;
			s_l2.flux_sum_ed += ed;
			s_l2.flux_sum_eq += eq;
			s_l2.flux_ele_travel += we * s_l2.flux_dt;
			/* 采样数和电周期必须同时满足，按完成较少的一项计量。 */
			float fraction = fminf((float)s_l2.step.sample_cnt / (float)calib_cfg_l2_flux_sample_count(),
				s_l2.flux_ele_travel / (CALIB_CFG_L2_FLUX_MIN_ELE_CYCLES * 6.283185307f));
			calib_mgr_set_progress_ratio(spin_ticks + fminf(fraction, 1.0f) * sample_ticks, spin_ticks + sample_ticks);
			if (s_l2.step.sample_cnt < calib_cfg_l2_flux_sample_count() || s_l2.flux_ele_travel < CALIB_CFG_L2_FLUX_MIN_ELE_CYCLES * 6.283185307f)
				return CALIB_STATE_RUNNING;
			calib_step_next(&s_l2.step, 3);
			calib_mgr_set_step(3);
			return CALIB_STATE_RUNNING;
		}
		case 3:
		{
			float n = (float)s_l2.step.sample_cnt;
			float sum_eq = s_l2.flux_sum_eq - s_l2.flux_ident.lq * (s_l2.flux_diag.iq - s_l2.flux_iq_start) / s_l2.flux_dt;
			float sum_ed = s_l2.flux_sum_ed - s_l2.flux_ident.ld * (s_l2.flux_diag.id - s_l2.flux_id_start) / s_l2.flux_dt;
			float flux = (s_l2.flux_vector_mode ? sqrtf(sum_ed * sum_ed + sum_eq * sum_eq) : sum_eq) / s_l2.flux_sum_we;
			float mean = calib_step_average(&s_l2.step);
			float variance = s_l2.flux_sum_sq / n - mean * mean;
			if (variance < 0.0f)
				variance = 0.0f;
			s_l2.flux_diag.ed = sum_ed / n;
			s_l2.flux_diag.eq = sum_eq / n;
			s_l2.flux_diag.result = flux; /* 候选值，质量失败时不提交 */
			s_l2.flux_diag.std_ratio = sqrtf(variance) / mean;
			if (!isfinite(flux) || !isfinite(s_l2.flux_diag.std_ratio))
				return flux_fail(CALIB_FAIL_SAMPLE_ABNORMAL, CALIB_DETAIL_FLUX_NONFINITE);
			if (s_l2.flux_diag.std_ratio > CALIB_CFG_L2_FLUX_STD_RATIO_MAX)
				return flux_fail(CALIB_FAIL_SAMPLE_ABNORMAL, CALIB_DETAIL_FLUX_VARIANCE_HIGH);
			/* 对实际候选磁链再次验证误差界，避免旧配置偏大而误启矢量模式。 */
			if (s_l2.flux_vector_mode && fabsf(s_l2.flux_ident.ld - s_l2.flux_ident.lq) * s_l2.flux_ident.peak_current > CALIB_CFG_L2_FLUX_SALIENCY_ERR_MAX * flux)
				return flux_fail(CALIB_FAIL_DEP_NOT_MET, CALIB_DETAIL_FLUX_PARAM_INVALID);
			if (!s_l2.flux_vector_mode && fabsf(sum_ed) > CALIB_CFG_L2_FLUX_D_AXIS_RATIO_MAX * fabsf(sum_eq))
				return flux_fail(CALIB_FAIL_SAMPLE_ABNORMAL, CALIB_DETAIL_FLUX_D_AXIS_MISMATCH);
			if (!calib_validate_flux(flux))
				return flux_fail(CALIB_FAIL_OUT_OF_RANGE, CALIB_DETAIL_FLUX_RESULT_INVALID);
			int rc = motor_info_calib_submit_flux(flux);
			if (rc != 0)
				return flux_fail(rc == MOTOR_INFO_DISPATCH_E_BOUNDS ? CALIB_FAIL_OUT_OF_RANGE : CALIB_FAIL_FLASH_WRITE, CALIB_DETAIL_FLUX_SUBMIT_FAILED);
			io->param->motor_base.flux = flux;
			return flux_finish(CALIB_STATE_DONE, CALIB_FAIL_NONE);
		}
		default: return flux_fail(CALIB_FAIL_SAMPLE_ABNORMAL, CALIB_DETAIL_FLUX_RESULT_INVALID);
	}
}

/* ===================== 相序识别（开环旋转平均法）=====================
 * 原理：开环正向扫描强制电角度 N 个整电周期（扫描速度复用极对数辨识的
 *   2 电周期/秒），转子的 d 轴被锁定跟随。累计编码器"原始角"（不含
 *   offset/dir 补偿，对二者免疫，避免用补偿后角度判定造成自证）：
 *     累计原始角 > 0 → 编码器计数方向与正向电角度一致 → enc_direction=+1
 *     累计原始角 < 0 → 相序接反/计数方向相反 → enc_direction=-1
 *   整电周期平均天然消除齿槽转矩与摩擦偏置；固件无法区分"UVW 接反"与
 *   "编码器计数反向"（观测等价），统一用 enc_direction 收敛修正，
 *   与 ODrive/VESC encoder detect 同思路。
 *
 *   STEP 0: 进入会话，施加 ud（theta=0）对齐 d 轴
 *   STEP 1: 等待对齐稳定
 *   STEP 2: 记录起始原始角，初始化连续累加器
 *   STEP 3: 每 tick 递增强制电角度（开环扫描），原始角差分去 ±360° 跳变
 *           后累加；命令电角度达到 N·2π 结束
 *   STEP 4: 幅度校验（|累计角| ≥ 理论值 360·N/pole_pairs 的一半，否则
 *           判堵转），符号判定 enc_direction，写回运行时 + motor_param +
 *           motor_info，完成
 *
 * @note enc_offset 保存原始编码器零位，方向翻转不改变零位语义。
 *       换电机/换安装后仍需重标零位（L7 流程在相序识别之后执行零位标定）。
 * ================================================== */
/** @brief 扫描强制电角度并累计原始编码器角，辨识相序和编码器方向。 */
static calib_state_e poll_phase_seq(void)
{
	const calib_io_t *io = calib_mgr_get_io();
	dev_motor_t *m = io->motor;
	float align_ticks = (float)calib_cfg_l2_phase_seq_align_ticks();
	float scan_ticks = calib_cfg_l2_phase_seq_scan_target_rad() / calib_cfg_l2_pole_pairs_dtheta_rad();

	switch (s_l2.step.cur)
	{
		case 0: /* 对齐 d 轴 */
			calib_hw_enter(&s_l2.session, m);
			/* 原始角不含方向补偿；标定期间统一运行方向为正向。
			 * case 4 会写入判定出的正确方向。*/
			m->encoder.set_dir(&m->encoder, 1);
			calib_hw_apply_voltage(&s_l2.session, calib_cfg_l2_phase_seq_voltage_v(), 0.0f, 0.0f);
			calib_mgr_set_step(0);
			calib_step_next(&s_l2.step, 1);
			calib_mgr_set_step(1);
			return CALIB_STATE_RUNNING;

		case 1: /* 等待对齐 */
			calib_hw_apply_voltage(&s_l2.session, calib_cfg_l2_phase_seq_voltage_v(), 0.0f, 0.0f);
			calib_mgr_set_progress_ratio(s_l2.step.tick + 1u, align_ticks + scan_ticks);
			if (calib_step_wait(&s_l2.step, calib_cfg_l2_phase_seq_align_ticks()))
				return CALIB_STATE_RUNNING;
			calib_step_next(&s_l2.step, 2);
			calib_mgr_set_step(2);
			return CALIB_STATE_RUNNING;

		case 2: /* 记录起始原始角，初始化累加器 */
			s_l2.scan_ele_rad = 0.0f;
			s_l2.prev_mech_deg = calib_hw_get_encoder_raw_deg(m);
			s_l2.accum_mech_deg = 0.0f;
			calib_step_next(&s_l2.step, 3);
			calib_mgr_set_step(3);
			return CALIB_STATE_RUNNING;

		case 3: /* 开环正向扫描：递增强制电角度 + 原始角连续累加（unwrap）*/
		{
			s_l2.scan_ele_rad += calib_cfg_l2_pole_pairs_dtheta_rad();
			calib_hw_apply_voltage(&s_l2.session, calib_cfg_l2_phase_seq_voltage_v(), 0.0f, s_l2.scan_ele_rad);

			float raw_deg = calib_hw_get_encoder_raw_deg(m);
			float dmech = raw_deg - s_l2.prev_mech_deg;
			if (dmech > 180.0f)
				dmech -= 360.0f;
			else if (dmech < -180.0f)
				dmech += 360.0f;
			s_l2.accum_mech_deg += dmech;
			s_l2.prev_mech_deg = raw_deg;

			calib_mgr_set_progress_ratio(align_ticks + s_l2.scan_ele_rad / calib_cfg_l2_pole_pairs_dtheta_rad(),
				align_ticks + scan_ticks);
			if (s_l2.scan_ele_rad < calib_cfg_l2_phase_seq_scan_target_rad())
				return CALIB_STATE_RUNNING;
			calib_step_next(&s_l2.step, 4);
			calib_mgr_set_step(4);
			return CALIB_STATE_RUNNING;
		}

		case 4: /* 幅度校验 + 符号判定，写回 enc_direction */
		{
			calib_hw_exit(&s_l2.session);

			/* 理论机械转角 = 360°×N/pole_pairs；不足一半判堵转/失步 */
			uint32_t pp = calib_motor_ident_get()->pole_pairs;
			if (pp == 0)
				pp = 1; /* 防零除（极对数未标定时兜底）*/
			float expect_deg = 360.0f * (float)CALIB_CFG_L2_PHASE_SEQ_SCAN_ELE_CYCLES / (float)pp;
			if (fabsf(s_l2.accum_mech_deg) < expect_deg * 0.5f)
			{
				calib_mgr_set_fail_reason(CALIB_FAIL_MOTOR_STUCK); /* 转子未跟随转动 */
				return CALIB_STATE_FAILED;
			}

			int8_t enc_dir = (s_l2.accum_mech_deg > 0.0f) ? 1 : -1;
			if (!calib_validate_enc_direction(enc_dir))
			{
				calib_mgr_set_fail_reason(CALIB_FAIL_OUT_OF_RANGE);
				return CALIB_STATE_FAILED;
			}
			/* 写回运行时编码器方向（统一 -1/1 约定）*/
			m->encoder.set_dir(&m->encoder, enc_dir);
			/* 写入 motor_param（0xE0 读回 index 26）*/
			(io->param)->encoder_param.enc_direction = enc_dir;
			(void)motor_info_calib_submit_enc_direction(enc_dir);
			/* 写入 motor_info.direction（0xE6 读回 index 19，0=正向 1=反向，
			 * 上位机 L2.1 标定结果区显示的就是此字段）*/
			(void)motor_info_calib_submit_direction((enc_dir < 0) ? 1u : 0u);
			calib_mgr_mark_done(CALIB_LEVEL2_MOTOR, CALIB_L2_PHASE_SEQ);
			calib_step_reset(&s_l2.step);
			return CALIB_STATE_DONE;
		}

		default:
			calib_mgr_set_fail_reason(CALIB_FAIL_TIMEOUT);
			calib_hw_exit(&s_l2.session);
			return CALIB_STATE_FAILED;
	}
}

/* ===================== 极对数辨识（开环强制电角度扫描法）=====================
 * STEP 0: 进入会话接管电角度，施加 ud 锁定转子到强制电角度 0（对齐 d 轴）
 * STEP 1: 等待对齐稳定
 * STEP 2: 记录起始机械角，初始化连续累加器
 * STEP 3: 每 tick 递增强制电角度（开环扫描），同时对机械角做连续累加（unwrap），
 *         命令电角度累加到 N·2π 即结束
 * STEP 4: pole_pairs = 命令电角度总量(N·2π) / |累计机械弧度|，四舍五入校验写入
 *
 * 原理：转子的 d 轴始终锁在我方"强制施加"的电角度上。强制电角度扫过 N 个
 *   完整电周期（= N·2π，精确已知），转子机械角实际转过 N/pole_pairs 圈。
 *     pole_pairs = 命令电角度总量 / 实测机械角总量
 *   分子由我方开环命令决定（独立精确），分母由编码器实测——两者独立，可真辨识。

 * =========================================================================== */
/** @brief 比较连续机械角与强制电角度扫描量，辨识极对数。 */
static calib_state_e poll_pole_pairs(void)
{
	const calib_io_t *io = calib_mgr_get_io();
	dev_motor_t *m = io->motor;
	float align_ticks = (float)calib_cfg_l2_pole_pairs_align_ticks();
	float scan_ticks = calib_cfg_l2_pole_pairs_target_rad() / calib_cfg_l2_pole_pairs_dtheta_rad();

	switch (s_l2.step.cur)
	{
		case 0: /* 接管电角度，锁定转子到强制电角度 0 */
			calib_hw_enter(&s_l2.session, m);
			s_l2.scan_ele_rad = 0.0f;
			calib_hw_apply_voltage(&s_l2.session, calib_cfg_l2_pole_pairs_voltage_v(), 0.0f, s_l2.scan_ele_rad);
			calib_mgr_set_step(0);
			calib_step_next(&s_l2.step, 1);
			calib_mgr_set_step(1);
			return CALIB_STATE_RUNNING;

		case 1: /* 等待转子对齐到 d 轴 */
			calib_hw_apply_voltage(&s_l2.session, calib_cfg_l2_pole_pairs_voltage_v(), 0.0f, s_l2.scan_ele_rad);
			calib_mgr_set_progress_ratio(s_l2.step.tick + 1u, align_ticks + scan_ticks);
			if (calib_step_wait(&s_l2.step, calib_cfg_l2_pole_pairs_align_ticks()))
				return CALIB_STATE_RUNNING;
			calib_step_next(&s_l2.step, 2);
			calib_mgr_set_step(2);
			return CALIB_STATE_RUNNING;

		case 2: /* 记录起始机械角，初始化连续累加器 */
			s_l2.prev_mech_deg = calib_hw_get_encoder_mech_angle(m);
			s_l2.accum_mech_deg = 0.0f;
			calib_step_next(&s_l2.step, 3);
			calib_mgr_set_step(3);
			return CALIB_STATE_RUNNING;

		case 3: /* 开环扫描：递增强制电角度 + 机械角连续累加（unwrap）*/
		{
			/* 递增命令电角度（不折返，作为精确分子）*/
			s_l2.scan_ele_rad += calib_cfg_l2_pole_pairs_dtheta_rad();
			calib_hw_apply_voltage(&s_l2.session, calib_cfg_l2_pole_pairs_voltage_v(), 0.0f, s_l2.scan_ele_rad);

			/* 机械角差分并去 ±360° 跳变，累加成连续量 */
			float mech_deg = calib_hw_get_encoder_mech_angle(m);
			float dmech = mech_deg - s_l2.prev_mech_deg;
			if (dmech > 180.0f)
				dmech -= 360.0f;
			else if (dmech < -180.0f)
				dmech += 360.0f;
			s_l2.accum_mech_deg += dmech;
			s_l2.prev_mech_deg = mech_deg;

			calib_mgr_set_progress_ratio(align_ticks + s_l2.scan_ele_rad / calib_cfg_l2_pole_pairs_dtheta_rad(),
				align_ticks + scan_ticks);
			if (s_l2.scan_ele_rad < calib_cfg_l2_pole_pairs_target_rad())
				return CALIB_STATE_RUNNING;
			calib_step_next(&s_l2.step, 4);
			calib_mgr_set_step(4);
			return CALIB_STATE_RUNNING;
		}

		case 4:                           /* 计算极对数 */
		{
			calib_hw_exit(&s_l2.session); /* 撤销电压并恢复电角度回调 */

			float dmech_rad = fabsf(s_l2.accum_mech_deg) * (3.14159265F / 180.0F);
			if (dmech_rad < 0.1f)
			{
				calib_mgr_set_fail_reason(CALIB_FAIL_MOTOR_STUCK); /* 转子未跟随转动 */
				return CALIB_STATE_FAILED;
			}

			/* pole_pairs = 命令电角度总量 / 实测机械角总量 */
			float pp_f = calib_cfg_l2_pole_pairs_target_rad() / dmech_rad;
			uint8_t pp = (uint8_t)(pp_f + 0.5f); /* 四舍五入 */

			if (!calib_validate_pole_pairs(pp))
			{
				calib_mgr_set_fail_reason(CALIB_FAIL_OUT_OF_RANGE);
				return CALIB_STATE_FAILED;
			}
			(io->param)->motor_base.pole_pairs = pp;
			(void)motor_info_calib_submit_pole_pairs(pp);
			calib_mgr_mark_done(CALIB_LEVEL2_MOTOR, CALIB_L2_POLE_PAIRS);
			calib_step_reset(&s_l2.step);
			return CALIB_STATE_DONE;
		}

		default:
			calib_mgr_set_fail_reason(CALIB_FAIL_TIMEOUT);
			calib_hw_exit(&s_l2.session);
			return CALIB_STATE_FAILED;
	}
}

/* ===================== ops 接口 ===================== */
/**
 * @brief 校验 L2 电气身份子模式，并初始化本次标定状态。
 * @param submode : L2 子模式，枚举定义见 calib_types.h。
 * @param param : 本次标定关联的运行参数。
 * @param dt : 标定控制周期，单位 s。
 * @return : true=子模式已接受；false=子模式或启动条件无效。
 */
static bool calib_level2_start(uint8_t submode, motor_param_t *param, float dt)
{
	(void)param;

	s_l2.submode = submode;
#if !CALIB_CFG_L2_RL_USE_PROFILE
	memset(&s_l2.inductance, 0, sizeof(s_l2.inductance));
	s_l2.inductance_normal = !calib_is_low_r();
#endif
	s_l2.flux_dt = dt;
	s_l2.flux_elapsed = 0u;
	s_l2.flux_active = false;
	s_l2.flux_terminal = CALIB_STATE_RUNNING;
	s_l2.flux_last_issue = CALIB_DETAIL_NONE;
	calib_step_reset(&s_l2.step);
	s_l2.session.motor = NULL;
	s_l2.session.orig_ele_cb = NULL;
	s_l2.session.forced_ele_angle = 0.0f;

	switch (submode)
	{
		case CALIB_L2_PHASE_SEQ:
		case CALIB_L2_POLE_PAIRS:
		case CALIB_L2_RESISTANCE:
		case CALIB_L2_INDUCTANCE_D:
		case CALIB_L2_INDUCTANCE_Q:
		case CALIB_L2_FLUX_LINKAGE: return true;
		default: return false;
	}
}

/**
 * @brief 按控制节拍推进当前 L2 电气身份子模式。
 * @return : RUNNING=继续推进；DONE=成功；FAILED=失败；其他值表示未运行。
 */
static calib_state_e calib_level2_poll(void)
{
	switch (s_l2.submode)
	{
		case CALIB_L2_PHASE_SEQ: return poll_phase_seq();
		case CALIB_L2_POLE_PAIRS: return poll_pole_pairs();
#if CALIB_CFG_L2_RL_USE_PROFILE
		case CALIB_L2_RESISTANCE:
		case CALIB_L2_INDUCTANCE_D:
		case CALIB_L2_INDUCTANCE_Q: return poll_profile_rl(s_l2.submode);
#else
		case CALIB_L2_RESISTANCE: return poll_resistance();
		case CALIB_L2_INDUCTANCE_D: return poll_inductance_d();
		case CALIB_L2_INDUCTANCE_Q: return poll_inductance_q();
#endif
		case CALIB_L2_FLUX_LINKAGE: return poll_flux_linkage();
		default: return CALIB_STATE_FAILED;
	}
}

/** @brief 中止 L2 电气身份标定并复位该级运行状态。 */
static void calib_level2_abort(void)
{
	if (s_l2.submode == CALIB_L2_FLUX_LINKAGE)
	{
		flux_cleanup();
		s_l2.flux_terminal = CALIB_STATE_IDLE;
		calib_step_reset(&s_l2.step);
		return;
	}
#if !CALIB_CFG_L2_RL_USE_PROFILE
	inductance_cleanup();
#endif
	const calib_io_t *io = calib_mgr_get_io();
	if (io != NULL && io->motor != NULL)
	{
		calib_hw_exit(&s_l2.session);
		calib_hw_apply_zero(io->motor);
	}
	calib_step_reset(&s_l2.step);
}

const calib_level_ops_t calib_level2_ops = {
	.start = calib_level2_start,
	.poll = calib_level2_poll,
	.abort = calib_level2_abort,
};
