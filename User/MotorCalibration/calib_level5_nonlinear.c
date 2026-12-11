/**
 * @file calib_level5_nonlinear.c
 * @brief L5 非线性补偿（齿槽/摩擦/死区补偿/磁饱和）
 * @note L5.3 死区补偿标定已实现（三点最小二乘拟合 R 和 V_dt）。
 *       L5.1 齿槽标定支持位置爬行、静态逐点、速度闭环，表存独立 Flash 区。
 *       L5.2/4 仍为桩实现。
 */
#include <math.h>
#include <stddef.h>
#include <string.h>
#include "calib_types.h"
#include "calib_config.h"
#include "calib_config_runtime.h" /* 运行期派生参数 */
#include "calib_mgr.h"
#include "calib_hw.h"
#include "dev_motor.h"
#include "motor_param.h"
#include "calib_step.h"
#include "calib_validate.h"
#include "motor_info_calib.h"
#include "cogging_comp.h"
#include "motor_pid_profile.h"
#if defined(USE_DEV_FLASH)
#include "motor_info.h"
#include "motor_info_storage.h"
#endif

/* ===================== 模块私有状态 ===================== */
static struct
{
	uint8_t submode;
	calib_step_t step;
	calib_hw_session_t session;
	/* 三点拟合：3 个 (id, ud) 数据点 */
	float id_samples[3];
	float ud_samples[3];
	uint8_t point_idx;
	float test_voltage;
	float sum_id;
	uint32_t sample_cnt; /* 采样计数须 uint32：目标 500 超 uint8 上限，回绕将致采样死循环 */

#if defined(USE_DEV_FLASH)
	/* ---- L5.1 齿槽扫描（COGGING_TABLE_N 点/方向独立累加, ~14KB ZI）---- */
	float cog_acc_f[COGGING_TABLE_N];    /* 正转 bin 电流累加 */
	float cog_acc_r[COGGING_TABLE_N];    /* 反转 bin 电流累加 */
	uint16_t cog_cnt_f[COGGING_TABLE_N]; /* 正转 bin 样本数 */
	union
	{
		uint16_t reverse_count[COGGING_TABLE_N];
		int16_t table_ma[COGGING_TABLE_N];
	} cog_work; /* 合成表复用已结算的反转计数。 */
	pid_param_t cog_pid[4];               /* 本地 PI/外环副本，不改动运行期参数 */
	pid_state_t cog_ps[4];               /* 独立状态，不改运行期三环 */
	float cog_mech_prev, cog_pos, cog_target;
	float cog_travel, cog_window_start, cog_vref, cog_iq_ref, cog_current_lim;
	float cog_speed_filt;              /* 仅用于稳速/卡转/收尾判据 */
	float cog_local_speed;             /* 同帧角增量测速，供两种动态法的速度 PI 使用 */
	uint32_t cog_over_speed_ticks;     /* 动态扫描速度超速去抖 */
	uint32_t cog_angle_jump_ticks;     /* 编码器角度跳变持续时间 */
	int32_t cog_turns;                   /* 单圈角+圈数，避免微小位移累加丢精度 */
	uint32_t cog_outer_div, cog_outer_tick;
	uint32_t cog_stable_ticks, cog_stuck_ticks, cog_limit_ticks, cog_over_ticks;
#if CALIB_CFG_L5_COG_STATIC_ENABLE
	uint16_t cog_index, cog_points;
#endif
	uint8_t cog_method, cog_active, cog_dt_saved, cog_en_saved;
	float cog_gain_saved;
#endif
} s_l5;

/* ===================== L5.3 死区补偿标定（三点拟合）======================
 * 原理：ud = R×id + V_dt（V_dt 为死区等效压降，含体二极管/MOSFET-Rds/开关延迟）
 * 施加 3 个不同 ud 档位，稳态后测 id，最小二乘拟合斜率=R，截距=V_dt。
 *
 * STEP 0: 进入会话，施加低档电压 V1
 * STEP 1: 等待稳态
 * STEP 2: 采样 id 均值，切中档 V2
 * STEP 3: 等待稳态
 * STEP 4: 采样 id 均值，切高档 V3
 * STEP 5: 等待稳态
 * STEP 6: 采样 id 均值，三点拟合 R 和 V_dt，校验写入
 * ===================================================================== */
/** @brief 在三个稳态电压/电流点上拟合等效死区压降。 */
static calib_state_e poll_deadtime_comp(void)
{
	const calib_io_t *io = calib_mgr_get_io();
	dev_motor_t *m = io->motor;
	uint32_t wait_ticks = calib_cfg_l2_r_test_ticks();
	float point_ticks = (float)wait_ticks + (float)calib_cfg_l2_r_sample_count();

	/* 三档测试电压：低/中/高，均产生正向 id */
	const float v_table[3] = {
		calib_cfg_l2_r_test_voltage_lo_v(),
		calib_cfg_l2_r_test_voltage_v() * 0.7f,
		calib_cfg_l2_r_test_voltage_v(),
	};

	switch (s_l5.step.cur)
	{
		case 0: /* 施加 V1 */
			calib_hw_enter(&s_l5.session, m);
			s_l5.point_idx = 0;
			s_l5.test_voltage = v_table[0];
			calib_hw_apply_voltage(&s_l5.session, s_l5.test_voltage, 0.0f, 0.0f);
			s_l5.sum_id = 0.0f;
			s_l5.sample_cnt = 0;
			calib_mgr_set_step(0);
			calib_step_next(&s_l5.step, 1);
			calib_mgr_set_step(1);
			return CALIB_STATE_RUNNING;

		case 1: /* 等待稳态 */
		case 3: /* 等待稳态 */
		case 5: /* 等待稳态 */
			calib_hw_apply_voltage(&s_l5.session, s_l5.test_voltage, 0.0f, 0.0f);
			calib_mgr_set_progress_ratio(s_l5.point_idx * point_ticks + s_l5.step.tick + 1u, 3.0f * point_ticks);
			if (calib_step_wait(&s_l5.step, calib_cfg_l2_r_test_ticks()))
				return CALIB_STATE_RUNNING;
			/* 进入采样步 */
			s_l5.sum_id = 0.0f;
			s_l5.sample_cnt = 0;
			calib_step_next(&s_l5.step, s_l5.step.cur + 1);
			calib_mgr_set_step(s_l5.step.cur);
			return CALIB_STATE_RUNNING;

		case 2: /* 采样点 0 */
		case 4: /* 采样点 1 */
		case 6: /* 采样点 2 */
		{
			calib_hw_apply_voltage(&s_l5.session, s_l5.test_voltage, 0.0f, 0.0f);
			m->foc.clarke(&m->foc);
			m->foc.park(&m->foc);
			float id = m->foc.i_dq.d;
			if (!isfinite(id) || fabsf(id) < 0.001f)
			{
				calib_mgr_set_fail_reason(CALIB_FAIL_SAMPLE_ABNORMAL);
				calib_hw_exit(&s_l5.session);
				return CALIB_STATE_FAILED;
			}
			s_l5.sum_id += id;
			s_l5.sample_cnt++;
			calib_mgr_set_progress_ratio(s_l5.point_idx * point_ticks + wait_ticks + s_l5.sample_cnt, 3.0f * point_ticks);
			if (s_l5.sample_cnt < calib_cfg_l2_r_sample_count())
				return CALIB_STATE_RUNNING;

			/* 记录 (id, ud) 数据点 */
			uint8_t idx = (uint8_t)((s_l5.step.cur - 2) / 2); /* case 2→0, 4→1, 6→2 */
			s_l5.id_samples[idx] = s_l5.sum_id / (float)s_l5.sample_cnt;
			s_l5.ud_samples[idx] = s_l5.test_voltage;

			/* 切下一档或进入拟合 */
			if (idx < 2)
			{
				s_l5.point_idx = (uint8_t)(idx + 1);
				s_l5.test_voltage = v_table[s_l5.point_idx];
				calib_hw_apply_voltage(&s_l5.session, s_l5.test_voltage, 0.0f, 0.0f);
				calib_step_next(&s_l5.step, s_l5.step.cur + 1);
				calib_mgr_set_step(s_l5.step.cur);
				return CALIB_STATE_RUNNING;
			}
			/* 三点采完，进入拟合 */
			calib_step_next(&s_l5.step, 7);
			calib_mgr_set_step(7);
			return CALIB_STATE_RUNNING;
		}

		case 7: /* 三点最小二乘拟合 */
		{
			calib_hw_exit(&s_l5.session);
			/* 最小二乘: ud = R*id + V_dt
			 * R = (N×Σ(id×ud) - Σid×Σud) / (N×Σ(id²) - (Σid)²)
			 * V_dt = (Σud - R×Σid) / N */
			float s_id = 0, s_ud = 0, s_id2 = 0, s_id_ud = 0;
			for (int i = 0; i < 3; i++)
			{
				s_id += s_l5.id_samples[i];
				s_ud += s_l5.ud_samples[i];
				s_id2 += s_l5.id_samples[i] * s_l5.id_samples[i];
				s_id_ud += s_l5.id_samples[i] * s_l5.ud_samples[i];
			}
			float denom = 3.0f * s_id2 - s_id * s_id;
			if (fabsf(denom) < 1e-9f)
			{
				calib_mgr_set_fail_reason(CALIB_FAIL_SAMPLE_ABNORMAL);
				return CALIB_STATE_FAILED;
			}
			float R_fit = (3.0f * s_id_ud - s_id * s_ud) / denom;
			float V_dt = (s_ud - R_fit * s_id) / 3.0f;

			if (!calib_validate_r(R_fit) || !isfinite(V_dt) || V_dt < 0.0f || V_dt > 2.0f)
			{
				calib_mgr_set_fail_reason(CALIB_FAIL_OUT_OF_RANGE);
				return CALIB_STATE_FAILED;
			}
			/* V_dt 写入 motor_param，供 foc_decoupling 运行时使用 */
			(io->param)->current_loop.deadtime_comp_v = V_dt;
			(io->param)->current_loop.deadtime_comp_enable = 1;
#if !CALIB_CFG_L2_RL_USE_PROFILE
			/* 实测辨识模式下回写拟合 R；临时 R/L 假标定时保留已配置的 R。 */
			(io->param)->motor_base.r = R_fit;
			(void)motor_info_calib_submit_r(R_fit);
#endif
			/* V_dt/enable 回写 motor_info(ID 70/88)，随 0xEA 固化持久化 */
			(void)motor_info_calib_submit_deadtime_comp(V_dt, 1u);
			calib_mgr_mark_done(CALIB_LEVEL5_NONLINEAR, CALIB_L5_DEADTIME_COMP);
			calib_step_reset(&s_l5.step);
			return CALIB_STATE_DONE;
		}

		default:
			calib_mgr_set_fail_reason(CALIB_FAIL_TIMEOUT);
			calib_hw_exit(&s_l5.session);
			return CALIB_STATE_FAILED;
	}
}

/* ===================== L5.1 三种齿槽标定 =====================
 * method=1: 独立理论电流/速度 PI + 位置 P，0.25rad/s 正反爬行。
 * method=2: 当前三环参数，正反依次保持 1008 个 bin 中心，稳定后平均实测 iq。
 * method=3: R/L/J/Kt 理论参数的本地 dq 电流环+速度 PI，0.5rad/s 正反扫描。
 * 全部在真实转子坐标闭环；关闭补偿，正反平均、去直流、环形平滑。
 * 静态点也对应 bin 中心，三种表和运行时半格插值具有同一空间相位。
 */
#if defined(USE_DEV_FLASH)
#define COG_TAU 6.283185307179586f
#define COG_RAD_PER_DEG 0.017453292519943295f
#if CALIB_CFG_L5_COG_STATIC_ENABLE
#define COG_BIN_RAD (COG_TAU / (float)COGGING_TABLE_N)
#endif

static uint32_t cog_ticks(float seconds)
{ return (uint32_t)(seconds / calib_mgr_get_io()->dt + 0.5f); }

static float cog_mech_angle(dev_motor_t *m)
{
	/* motor_loop_isr() 已刷新本拍编码器；复用缓存保证分桶、位置环与
	 * 电角度使用同一帧，也避免标定路径增加一次 SPI/SSI 访问。 */
	float a = m->encoder.mechanical_angle;
	if (a < 0.0f || a >= 360.0f)
	{
		a = fmodf(a, 360.0f);
		if (a < 0.0f) a += 360.0f;
	}
	return a;
}

static void cog_restore(const calib_io_t *io)
{
	calib_hw_exit(&s_l5.session);
	if (s_l5.cog_active)
	{
		io->motor->target.current_target = 0.0f;
		io->motor->target.velocity_target = 0.0f;
		io->param->current_loop.deadtime_comp_enable = s_l5.cog_dt_saved;
		io->param->position_loop.cogging_comp_enable = s_l5.cog_en_saved;
		io->param->position_loop.cogging_comp_gain = s_l5.cog_gain_saved;
		s_l5.cog_active = 0u;
	}
}

static calib_state_e cog_fail(calib_fail_reason_e reason, calib_detail_e detail)
{
	cog_restore(calib_mgr_get_io());
	(void)cogging_comp_review_prepare(0u);
	calib_mgr_set_fail_reason(reason);
	calib_mgr_set_detail(detail);
	return CALIB_STATE_FAILED;
}

/* 电流限幅同时服从电机峰值、设备 current_lim 与标定总上限。 */
static bool cog_init_loops(const calib_io_t *io)
{
	const motor_param_t *p = io->param;
	float cap = p->motor_base.peak_current;
	float vcap = CALIB_CFG_MAX_VOLTAGE_MAG_V * 0.70710678f;
	motor_info_t *info = motor_info_storage_get();
	if (!isfinite(cap) || cap <= 0.0f || !isfinite(p->motor_base.max_speed) ||
	    p->motor_base.max_speed < CALIB_CFG_L5_COG_SPEED_RAD_S) return false;
	if (cap > CALIB_CFG_MAX_TEST_CURRENT_A) cap = CALIB_CFG_MAX_TEST_CURRENT_A;
	if (info != NULL && isfinite(info->blocks.motor_calib.current_lim) &&
	    info->blocks.motor_calib.current_lim > 0.0f && info->blocks.motor_calib.current_lim < cap)
		cap = info->blocks.motor_calib.current_lim;
	s_l5.cog_current_lim = cap;
	for (uint8_t i = 0u; i < 4u; i++)
	{
		s_l5.cog_pid[i] = *motor_pid_profile_get((motor_pid_profile_id_e)i);
		pid_core_reset(&s_l5.cog_ps[i]);
	}
	if (s_l5.cog_method == CALIB_COG_VELOCITY ||
	    s_l5.cog_method == CALIB_COG_POSITION_CRAWL)
	{
		float r = p->motor_base.r, ld = p->motor_base.ld, lq = p->motor_base.lq;
		float j = p->motor_base.inertia, kt = p->motor_base.kt;
		float wc = COG_TAU * CALIB_CFG_L5_COG_CURRENT_BW_HZ;
		float wv = COG_TAU * (s_l5.cog_method == CALIB_COG_POSITION_CRAWL
			? CALIB_CFG_L5_COG_CRAWL_VELOCITY_BW_HZ : CALIB_CFG_L5_COG_VELOCITY_BW_HZ);
		if (!isfinite(r) || !isfinite(ld) || !isfinite(j) || !isfinite(kt) ||
		    r <= 0.0f || ld <= 0.0f || j <= 0.0f || kt <= 0.0f) return false;
		if (!isfinite(lq) || lq <= 0.0f) lq = ld;
		/* 动态法所有环均使用独立、成套计算的参数。分别 min(运行值,
		 * 理论值) 会得到低 Kp/高 Ki 的组合，破坏速度环原有的阻尼关系。
		 * 标定不依赖正常模式的 PID 选择、微分或输出滤波。 */
		for (uint8_t i = 0u; i < 4u; i++)
		{
			s_l5.cog_pid[i] = (pid_param_t){0};
			s_l5.cog_pid[i].flags = PID_FLAG_ANTI_WINDUP;
			s_l5.cog_pid[i].output_filter_alpha = 1.0f;
		}
		s_l5.cog_pid[0].kp = wc * ld;
		s_l5.cog_pid[1].kp = wc * lq;
		s_l5.cog_pid[0].ki = s_l5.cog_pid[1].ki = wc * r;
		s_l5.cog_pid[0].output_limit = s_l5.cog_pid[1].output_limit = vcap;
		s_l5.cog_pid[0].integral_limit = s_l5.cog_pid[1].integral_limit = vcap;
		s_l5.cog_pid[2].kp = j * wv / kt;
		s_l5.cog_pid[2].ki = j * wv * wv / (4.0f * kt);
		s_l5.cog_pid[2].output_limit = s_l5.cog_pid[2].integral_limit = cap;
		/* 爬行使用位置 P；匀速法的未用位置环也填入有效限幅，统一校验。 */
		s_l5.cog_pid[3].kp = s_l5.cog_method == CALIB_COG_POSITION_CRAWL
			? COG_TAU * CALIB_CFG_L5_COG_CRAWL_POSITION_BW_HZ : 1.0f;
		s_l5.cog_pid[3].output_limit = s_l5.cog_method == CALIB_COG_POSITION_CRAWL
			? 2.0f * CALIB_CFG_L5_COG_CRAWL_RAD_S : 1.5f;
	}
	for (uint8_t i = 0u; i < 4u; i++)
	{
		pid_param_t *pid = &s_l5.cog_pid[i];
		if (motor_pid_profile_validate(pid, 0.0f) != 0 || pid->kp <= 0.0f ||
		    (i < 3u && pid->ki <= 0.0f) || (pid->flags & PID_FLAG_INCREMENTAL)) return false;
		float limit = i < 2u ? vcap : i == 2u ? cap : 1.5f;
		if (pid->output_limit > limit) pid->output_limit = limit;
		if (pid->integral_limit > pid->output_limit) pid->integral_limit = pid->output_limit;
		pid->flags |= PID_FLAG_ANTI_WINDUP;
	}
	s_l5.cog_outer_div = (uint32_t)(CALIB_CFG_L5_COG_OUTER_DT_S / io->dt + 0.5f);
	if (s_l5.cog_outer_div == 0u) s_l5.cog_outer_div = 1u;
	s_l5.cog_outer_tick = s_l5.cog_outer_div - 1u;
	return true;
}

/* 10kHz 电流环，2kHz 外环。所有状态局部化，不触碰正常模式的积分器。 */
static bool cog_drive(const calib_io_t *io, float id, float iq, int dir)
{
	dev_motor_t *m = io->motor;
	float scan = s_l5.cog_method == CALIB_COG_POSITION_CRAWL
		? CALIB_CFG_L5_COG_CRAWL_RAD_S : CALIB_CFG_L5_COG_SPEED_RAD_S;
	float ud, uq;
	if (++s_l5.cog_outer_tick >= s_l5.cog_outer_div)
	{
		float dt = io->dt * (float)s_l5.cog_outer_div;
		float goal = (float)dir * scan;
		float dv = CALIB_CFG_L5_COG_ACCEL_RAD_S2 * dt;
		float vcmd;
		s_l5.cog_outer_tick = 0u;
#if CALIB_CFG_L5_COG_STATIC_ENABLE
		if (s_l5.cog_method == CALIB_COG_STATIC_POINT) goal = 0.0f;
#endif
		if (s_l5.cog_vref < goal) s_l5.cog_vref = fminf(s_l5.cog_vref + dv, goal);
		else if (s_l5.cog_vref > goal) s_l5.cog_vref = fmaxf(s_l5.cog_vref - dv, goal);
		vcmd = s_l5.cog_vref;
		if (s_l5.cog_method != CALIB_COG_VELOCITY)
		{
#if CALIB_CFG_L5_COG_STATIC_ENABLE
			if (s_l5.cog_method == CALIB_COG_POSITION_CRAWL)
#endif
				s_l5.cog_target += s_l5.cog_vref * dt;
			vcmd = pid_core_calculate_with_ff(&s_l5.cog_ps[3], &s_l5.cog_pid[3],
				s_l5.cog_target, s_l5.cog_pos, s_l5.cog_vref, dt);
		}
		/* 两种动态法均用本地角增量测速，避免运行期 PLL 的延迟/纹波
		 * 经临时速度 PI 放大成电流扰动；20 ms 低通只用于状态判据。 */
		float velocity_fb = (s_l5.cog_method == CALIB_COG_POSITION_CRAWL ||
			s_l5.cog_method == CALIB_COG_VELOCITY)
			? s_l5.cog_local_speed : m->motor_param.slide_rad_s;
		s_l5.cog_iq_ref = pid_core_calculate(&s_l5.cog_ps[2], &s_l5.cog_pid[2],
			vcmd, velocity_fb, dt);
		m->target.current_target = s_l5.cog_iq_ref;
		m->target.velocity_target = vcmd;
	}
	ud = pid_core_calculate(&s_l5.cog_ps[0], &s_l5.cog_pid[0], 0.0f, id, io->dt);
	uq = pid_core_calculate(&s_l5.cog_ps[1], &s_l5.cog_pid[1], s_l5.cog_iq_ref, iq, io->dt);
	if (!isfinite(ud) || !isfinite(uq)) return false;
	calib_hw_apply_voltage(&s_l5.session, ud, uq, s_l5.session.orig_ele_cb());
	return true;
}

static void cog_next(uint8_t step)
{
	calib_step_next(&s_l5.step, step);
	s_l5.cog_stable_ticks = s_l5.cog_stuck_ticks = 0u;
	s_l5.cog_travel = 0.0f;
	s_l5.cog_window_start = s_l5.cog_pos;
	calib_mgr_set_step(step);
}

static calib_state_e cog_finish(const calib_io_t *io)
{
	float mean = 0.0f, diff = 0.0f;
	for (uint16_t i = 0u; i < COGGING_TABLE_N; i++)
	{
		uint16_t reverse_count = s_l5.cog_work.reverse_count[i];
		if (s_l5.cog_cnt_f[i] == 0u || reverse_count == 0u)
			return cog_fail(CALIB_FAIL_SAMPLE_ABNORMAL, CALIB_DETAIL_COG_BIN_MISSING);
		float f = s_l5.cog_acc_f[i] / (float)s_l5.cog_cnt_f[i];
		float r = s_l5.cog_acc_r[i] / (float)reverse_count;
		s_l5.cog_acc_f[i] = 0.5f * (f + r);
		mean += s_l5.cog_acc_f[i];
		diff += 0.5f * (f - r);
	}
	mean /= (float)COGGING_TABLE_N;
	diff = fabsf(diff) * (1000.0f / (float)COGGING_TABLE_N);
	for (uint16_t i = 0u; i < COGGING_TABLE_N; i++)
	{
		uint16_t prev = i == 0u ? COGGING_TABLE_N - 1u : i - 1u;
		uint16_t next = i + 1u == COGGING_TABLE_N ? 0u : i + 1u;
		float ma = (0.25f * s_l5.cog_acc_f[prev] + 0.5f * s_l5.cog_acc_f[i] +
			0.25f * s_l5.cog_acc_f[next] - mean) * 1000.0f;
		if (!isfinite(ma) || fabsf(ma) > CALIB_CFG_L5_COG_TABLE_MA_MAX || !isfinite(diff))
			return cog_fail(CALIB_FAIL_OUT_OF_RANGE, CALIB_DETAIL_NONE);
		s_l5.cog_work.table_ma[i] = (int16_t)(ma >= 0.0f ? ma + 0.5f : ma - 0.5f);
	}
	cog_restore(io);
	cogging_comp_request_write_ex(s_l5.cog_work.table_ma, s_l5.cog_method,
		(uint16_t)(fminf(diff, 65535.0f) + 0.5f));
	/* Review clients keep the previous table and settings until explicit acceptance. */
	if (!cogging_comp_review_pending())
	{
		io->param->position_loop.cogging_comp_enable = 1u;
		io->param->position_loop.cogging_comp_gain = 1.0f;
		motor_info_t *info = motor_info_storage_get();
		if (info != NULL)
		{
			info->blocks.advanced.cogging_comp_enable = 1u;
			info->blocks.advanced.cogging_comp_gain = 1.0f;
		}
	}
	calib_mgr_mark_done(CALIB_LEVEL5_NONLINEAR, CALIB_L5_COGGING);
	return CALIB_STATE_DONE;
}

static calib_state_e poll_cogging(void)
{
	const calib_io_t *io = calib_mgr_get_io();
	dev_motor_t *m = io->motor;
	float mech, id, iq, d, speed, speed_gate;
	int turn_step = 0;
	int dir = s_l5.step.cur <= 2u ? 1 : -1;
	if (s_l5.step.cur == 0u)
	{
		s_l5.cog_method = io->method ? io->method : CALIB_COG_VELOCITY;
		s_l5.cog_active = 0u;
		if (!isfinite(io->dt) || io->dt <= 0.0f || m->ele_radian_callback == NULL ||
		    s_l5.cog_method > CALIB_COG_VELOCITY || !cog_init_loops(io))
			return cog_fail(CALIB_FAIL_DEP_NOT_MET, CALIB_DETAIL_COG_PARAM_INVALID);
		mech = cog_mech_angle(m);
		if (!isfinite(mech)) return cog_fail(CALIB_FAIL_SAMPLE_ABNORMAL, CALIB_DETAIL_NONE);
		s_l5.cog_dt_saved = io->param->current_loop.deadtime_comp_enable;
		s_l5.cog_en_saved = io->param->position_loop.cogging_comp_enable;
		s_l5.cog_gain_saved = io->param->position_loop.cogging_comp_gain;
		s_l5.cog_active = 1u;
		io->param->current_loop.deadtime_comp_enable = 0u;
		io->param->position_loop.cogging_comp_enable = 0u;
		io->param->position_loop.cogging_comp_gain = 0.0f;
		memset(s_l5.cog_acc_f, 0, sizeof(s_l5.cog_acc_f));
		memset(s_l5.cog_acc_r, 0, sizeof(s_l5.cog_acc_r));
		memset(s_l5.cog_cnt_f, 0, sizeof(s_l5.cog_cnt_f));
		memset(s_l5.cog_work.reverse_count, 0, sizeof(s_l5.cog_work.reverse_count));
		s_l5.cog_pos = mech * COG_RAD_PER_DEG;
		s_l5.cog_target = s_l5.cog_pos;
		s_l5.cog_mech_prev = mech;
		s_l5.cog_turns = 0;
		s_l5.cog_vref = s_l5.cog_iq_ref = 0.0f;
		m->target.current_target = m->target.velocity_target = 0.0f;
		/* 匀速法从本次角度差分建立测速，不能继承待排除的 PLL 初值。 */
		s_l5.cog_local_speed = s_l5.cog_method == CALIB_COG_VELOCITY ? 0.0f : m->motor_param.slide_rad_s;
		s_l5.cog_speed_filt = s_l5.cog_method == CALIB_COG_VELOCITY ? 0.0f : m->motor_param.slide_rad_s;
		s_l5.cog_over_speed_ticks = s_l5.cog_angle_jump_ticks = 0u;
#if CALIB_CFG_L5_COG_STATIC_ENABLE
		s_l5.cog_points = 0u;
#endif
		s_l5.cog_limit_ticks = s_l5.cog_over_ticks = 0u;
		calib_hw_enter_rotor(&s_l5.session, m);
		cog_next(1u);
#if CALIB_CFG_L5_COG_STATIC_ENABLE
		if (s_l5.cog_method == CALIB_COG_STATIC_POINT)
		{
			s_l5.cog_index = (uint16_t)(s_l5.cog_pos / COG_BIN_RAD) + 1u;
			if (s_l5.cog_index >= COGGING_TABLE_N) s_l5.cog_index = 0u;
			float target = ((float)s_l5.cog_index + 0.5f) * COG_BIN_RAD;
			if (target < s_l5.cog_pos) target += COG_TAU;
			s_l5.cog_target = target;
			cog_next(2u);
		}
#endif
		return CALIB_STATE_RUNNING;
	}
	mech = cog_mech_angle(m);
	speed = m->motor_param.slide_rad_s;
	if (!isfinite(mech) || !isfinite(speed) ||
	    !calib_hw_read_rotor_current(&s_l5.session, &id, &iq))
		return cog_fail(CALIB_FAIL_SAMPLE_ABNORMAL, CALIB_DETAIL_NONE);
	d = mech - s_l5.cog_mech_prev;
	if (d < -180.0f) { turn_step = 1; d += 360.0f; }
	else if (d > 180.0f) { turn_step = -1; d -= 360.0f; }
	/* 在当前标定的速度/加速度约束下，单个控制拍不可能跨越很大的
	 * 机械角。单拍异常先保持上一个有效位置，避免位置环把坏帧放大成
	 * 大电流；若跳变持续，仍以采样异常结束标定而不是继续运行。 */
	{
		float speed_limit = fminf(io->param->motor_base.max_speed, 4.0f);
		/* 0.02 rad 容差覆盖编码器量化和短时丢帧恢复；多弧度跳变被拒绝。 */
		float max_step_rad = speed_limit * io->dt * 4.0f + 0.02f;
		if (!isfinite(max_step_rad) || max_step_rad < 0.02f)
			max_step_rad = 0.02f;
		if (fabsf(d) * COG_RAD_PER_DEG > max_step_rad)
		{
			if (++s_l5.cog_angle_jump_ticks >= cog_ticks(0.02f))
				return cog_fail(CALIB_FAIL_SAMPLE_ABNORMAL, CALIB_DETAIL_COG_ENCODER_JUMP);
			d = 0.0f;
			mech = s_l5.cog_mech_prev;
			turn_step = 0;
		}
		else
		{
			s_l5.cog_angle_jump_ticks = 0u;
			s_l5.cog_turns += turn_step;
		}
	}
	s_l5.cog_mech_prev = mech;
	/* 角度已做环绕和坏帧检查；先在 10 kHz 同帧差分，再做 5 ms 一阶
	 * 滤波以抑制量化噪声，供动态标定使用，不改变运行期 PLL。 */
	s_l5.cog_local_speed += io->dt / (CALIB_CFG_L5_COG_LOCAL_VEL_TAU_S + io->dt) *
		(d * COG_RAD_PER_DEG / io->dt - s_l5.cog_local_speed);
	/* 匀速法的稳速/卡转/收尾与其速度 PI 使用同一本地测速；爬行保留
	 * 原有状态判据来源。20 ms 低通只用于判据，不能串入速度 PI。
	 * 原 PLL 的 speed 仍独立执行下方连续超速保护。 */
	{
		float tau = CALIB_CFG_L5_COG_SPEED_FILTER_TAU_S;
		float alpha = (tau > 0.0f) ? (io->dt / (tau + io->dt)) : 1.0f;
		float gate_source = s_l5.cog_method == CALIB_COG_VELOCITY ? s_l5.cog_local_speed : speed;
		if (alpha < 0.0f) alpha = 0.0f;
		if (alpha > 1.0f) alpha = 1.0f;
		s_l5.cog_speed_filt += alpha * (gate_source - s_l5.cog_speed_filt);
	}
	speed_gate = (s_l5.cog_method == CALIB_COG_VELOCITY ||
		s_l5.cog_method == CALIB_COG_POSITION_CRAWL) ? s_l5.cog_speed_filt : speed;
	s_l5.cog_pos = (float)s_l5.cog_turns * COG_TAU + mech * COG_RAD_PER_DEG;
	s_l5.cog_travel = (s_l5.cog_pos - s_l5.cog_window_start) * (float)dir;
	{
		float speed_limit = fminf(io->param->motor_base.max_speed, 4.0f);
		bool dynamic = s_l5.cog_method == CALIB_COG_VELOCITY ||
			s_l5.cog_method == CALIB_COG_POSITION_CRAWL;
		if (dynamic)
		{
			/* 原 PLL 速度连续超限 10 ms 则停机，无起步保护豁免。 */
			if (fabsf(speed) > speed_limit)
			{
				if (++s_l5.cog_over_speed_ticks >= cog_ticks(0.01f))
					return cog_fail(CALIB_FAIL_OVER_SPEED, CALIB_DETAIL_COG_SPEED_LIMIT);
			}
			else s_l5.cog_over_speed_ticks = 0u;
		}
		else if (fabsf(speed) > speed_limit)
			return cog_fail(CALIB_FAIL_OVER_SPEED, CALIB_DETAIL_NONE);
	}
	if (id * id + iq * iq > 1.5625f * s_l5.cog_current_lim * s_l5.cog_current_lim)
	{
		if (++s_l5.cog_over_ticks >= cog_ticks(0.005f))
			return cog_fail(CALIB_FAIL_OVER_CURRENT, CALIB_DETAIL_NONE);
	}
	else s_l5.cog_over_ticks = 0u;
	if (s_l5.step.cur == 5u) dir = 0;
	if (!cog_drive(io, id, iq, dir))
		return cog_fail(CALIB_FAIL_SAMPLE_ABNORMAL, CALIB_DETAIL_NONE);
	s_l5.step.tick++;
	if (fabsf(s_l5.cog_iq_ref) >= 0.98f * s_l5.cog_pid[2].output_limit)
	{
		if (++s_l5.cog_limit_ticks >= cog_ticks(0.75f))
			return cog_fail(CALIB_FAIL_MOTOR_STUCK, CALIB_DETAIL_COG_DRIVE_LIMIT);
	}
	else s_l5.cog_limit_ticks = 0u;

	if (s_l5.step.cur == 5u) /* 采完后受控减速，再撤 PWM/提交待写表 */
	{
		float stop_limit = s_l5.cog_method == CALIB_COG_VELOCITY
			? CALIB_CFG_L5_COG_COAST_SPEED_RAD_S
			: s_l5.cog_method == CALIB_COG_POSITION_CRAWL
			? CALIB_CFG_L5_COG_CRAWL_COAST_SPEED_RAD_S
			: CALIB_CFG_L5_COG_POINT_SPEED_RAD_S;
		float stop_speed = (s_l5.cog_method == CALIB_COG_VELOCITY ||
			s_l5.cog_method == CALIB_COG_POSITION_CRAWL) ? speed_gate : speed;
		if (s_l5.cog_vref == 0.0f && fabsf(stop_speed) < stop_limit)
		{
			if (++s_l5.cog_stable_ticks >= cog_ticks(CALIB_CFG_L5_COG_STABLE_S))
				return cog_finish(io);
		}
		else s_l5.cog_stable_ticks = 0u;
		if (s_l5.step.tick > cog_ticks(3.0f))
			return cog_fail(CALIB_FAIL_TIMEOUT, CALIB_DETAIL_COG_NOT_STABLE);
		return CALIB_STATE_RUNNING;
	}

#if CALIB_CFG_L5_COG_STATIC_ENABLE
	if (s_l5.cog_method == CALIB_COG_STATIC_POINT)
	{
		uint16_t i = s_l5.cog_index;
		float *acc = dir > 0 ? s_l5.cog_acc_f : s_l5.cog_acc_r;
		uint16_t *cnt = dir > 0 ? s_l5.cog_cnt_f : s_l5.cog_work.reverse_count;
		if (fabsf(s_l5.cog_target - s_l5.cog_pos) < CALIB_CFG_L5_COG_POINT_ERR_BINS * COG_BIN_RAD &&
		    fabsf(speed) < CALIB_CFG_L5_COG_POINT_SPEED_RAD_S)
		{
			if (++s_l5.cog_stable_ticks > cog_ticks(CALIB_CFG_L5_COG_POINT_SETTLE_S))
			{ acc[i] += iq; cnt[i]++; }
		}
		else { s_l5.cog_stable_ticks = 0u; acc[i] = 0.0f; cnt[i] = 0u; }
		if (cnt[i] >= cog_ticks(CALIB_CFG_L5_COG_POINT_SAMPLE_S))
		{
			s_l5.cog_points++;
			calib_mgr_set_progress_ratio((dir > 0 ? 0u : COGGING_TABLE_N) + s_l5.cog_points,
				2u * COGGING_TABLE_N);
			if (s_l5.cog_points == COGGING_TABLE_N)
			{
				s_l5.cog_points = 0u;
				if (dir < 0) { cog_next(5u); return CALIB_STATE_RUNNING; }
				cog_next(4u); dir = -1;
			}
			s_l5.cog_index = (uint16_t)((i + COGGING_TABLE_N + dir) % COGGING_TABLE_N);
			s_l5.cog_target += (float)dir * COG_BIN_RAD;
			s_l5.cog_stable_ticks = 0u;
			s_l5.step.tick = 0u;
		}
		else if (s_l5.step.tick >= cog_ticks(CALIB_CFG_L5_COG_POINT_TIMEOUT_S))
			return cog_fail(CALIB_FAIL_TIMEOUT, CALIB_DETAIL_COG_POINT_TIMEOUT);
		return CALIB_STATE_RUNNING;
	}
#endif

	/* 动态扫描：启动/换向过渡后才采集，正反均按 ROUND_SCAN 完整采集。 */
	float scan = s_l5.cog_method == CALIB_COG_POSITION_CRAWL
		? CALIB_CFG_L5_COG_CRAWL_RAD_S : CALIB_CFG_L5_COG_SPEED_RAD_S;
	if (fabsf(s_l5.cog_vref) >= 0.8f * scan &&
	    (float)dir * speed_gate < 0.2f * scan)
	{
		if (++s_l5.cog_stuck_ticks >= cog_ticks(0.75f))
			return cog_fail(CALIB_FAIL_MOTOR_STUCK, CALIB_DETAIL_NONE);
	}
	else s_l5.cog_stuck_ticks = 0u;
	if (s_l5.step.cur == 1u || s_l5.step.cur == 3u)
	{
		{
			float start_timeout = s_l5.cog_method == CALIB_COG_VELOCITY
				? CALIB_CFG_L5_COG_START_TIMEOUT_S
				: s_l5.cog_method == CALIB_COG_POSITION_CRAWL
				? CALIB_CFG_L5_COG_CRAWL_START_TIMEOUT_S : 0.0f;
			if (start_timeout > 0.0f && s_l5.step.tick >= cog_ticks(start_timeout))
				return cog_fail(CALIB_FAIL_TIMEOUT, CALIB_DETAIL_COG_NOT_STABLE);
		}
		calib_mgr_set_progress_ratio((dir > 0 ? 0.0f : CALIB_CFG_L5_COG_ROUND_SKIP + CALIB_CFG_L5_COG_ROUND_SCAN) +
			fminf(fmaxf(s_l5.cog_travel / COG_TAU, 0.0f), CALIB_CFG_L5_COG_ROUND_SKIP),
			2.0f * (CALIB_CFG_L5_COG_ROUND_SKIP + CALIB_CFG_L5_COG_ROUND_SCAN));
		{
			float stable_ratio = s_l5.cog_method == CALIB_COG_POSITION_CRAWL
				? CALIB_CFG_L5_COG_CRAWL_STABLE_RATIO
				: CALIB_CFG_L5_COG_STABLE_RATIO;
			if (fabsf(speed_gate - (float)dir * scan) < scan * stable_ratio)
				s_l5.cog_stable_ticks++;
			else s_l5.cog_stable_ticks = 0u;
		}
		if (s_l5.cog_travel >= CALIB_CFG_L5_COG_ROUND_SKIP * COG_TAU &&
		    s_l5.cog_stable_ticks >= cog_ticks(CALIB_CFG_L5_COG_STABLE_S))
			cog_next(dir > 0 ? 2u : 4u);
		return CALIB_STATE_RUNNING;
	}
	float sample_speed = s_l5.cog_method == CALIB_COG_VELOCITY ? s_l5.cog_local_speed : speed;
	if ((float)dir * sample_speed > 0.0f)
	{
		float sample_iq = iq;
		if (s_l5.cog_method == CALIB_COG_VELOCITY)
		{
			float accel = m->motor_param.acceleration;
			if (!isfinite(accel)) return cog_fail(CALIB_FAIL_SAMPLE_ABNORMAL, CALIB_DETAIL_NONE);
			/* 扭矩平衡：Kt*iq = Tcog + Tfriction + J*accel。
			 * 正反平均消除奇对称摩擦，但不能消除与位置相关的惯性项。 */
			sample_iq -= io->param->motor_base.inertia / io->param->motor_base.kt * accel;
		}
		uint16_t i = (uint16_t)(mech * ((float)COGGING_TABLE_N / 360.0f));
		if (i >= COGGING_TABLE_N) i = 0u;
		if (dir > 0) { s_l5.cog_acc_f[i] += sample_iq; s_l5.cog_cnt_f[i]++; }
		else { s_l5.cog_acc_r[i] += sample_iq; s_l5.cog_work.reverse_count[i]++; }
	}
	calib_mgr_set_progress_ratio((dir > 0 ? 0.0f : CALIB_CFG_L5_COG_ROUND_SKIP + CALIB_CFG_L5_COG_ROUND_SCAN) +
		CALIB_CFG_L5_COG_ROUND_SKIP + fminf(fmaxf(s_l5.cog_travel / COG_TAU, 0.0f), CALIB_CFG_L5_COG_ROUND_SCAN),
		2.0f * (CALIB_CFG_L5_COG_ROUND_SKIP + CALIB_CFG_L5_COG_ROUND_SCAN));
	if (s_l5.cog_travel >= CALIB_CFG_L5_COG_ROUND_SCAN * COG_TAU)
		cog_next(dir > 0 ? 3u : 5u);
	return CALIB_STATE_RUNNING;
}

#else /* 无 Flash 存储: 保留桩 */

/** @brief 推进齿槽转矩采样和补偿表提交；裁剪该功能时直接报告不支持。 */
static calib_state_e poll_cogging(void)
{
	return CALIB_STATE_DONE;
}

#endif /* USE_DEV_FLASH */

/**
 * @brief 校验 L5 非线性补偿子模式，并初始化本次标定状态。
 * @param submode : L5 子模式，枚举定义见 calib_types.h。
 * @param param : 本次标定关联的运行参数。
 * @param dt : 标定控制周期，单位 s。
 * @return : true=子模式已接受；false=子模式或启动条件无效。
 */
static bool calib_level5_start(uint8_t submode, motor_param_t *param, float dt)
{
	(void)param;
	(void)dt;
#if !CALIB_CFG_L5_COG_STATIC_ENABLE
	if (submode == CALIB_L5_COGGING && calib_mgr_get_io()->method == CALIB_COG_STATIC_POINT)
		return false;
#endif
	s_l5.submode = submode;
	calib_step_reset(&s_l5.step);
	s_l5.session.motor = NULL;
	s_l5.session.orig_ele_cb = NULL;
	s_l5.session.forced_ele_angle = 0.0f;

	switch (submode)
	{
		case CALIB_L5_COGGING:
		case CALIB_L5_FRICTION:
		case CALIB_L5_DEADTIME_COMP:
		case CALIB_L5_SATURATION: return true;
		default: return false;
	}
}

/**
 * @brief 按控制节拍推进当前 L5 非线性补偿子模式。
 * @return : RUNNING=继续推进；DONE=成功；FAILED=失败；其他值表示未运行。
 */
static calib_state_e calib_level5_poll(void)
{
	switch (s_l5.submode)
	{
		case CALIB_L5_COGGING: return poll_cogging();
		case CALIB_L5_FRICTION:
		case CALIB_L5_SATURATION:
			return CALIB_STATE_DONE; /* 保留未实现子项的既有应答 */
		case CALIB_L5_DEADTIME_COMP: return poll_deadtime_comp();
		default: return CALIB_STATE_FAILED;
	}
}

/** @brief 中止 L5 非线性补偿标定并复位该级运行状态。 */
static void calib_level5_abort(void)
{
	const calib_io_t *io = calib_mgr_get_io();
	if (io != NULL && io->motor != NULL)
		calib_hw_exit(&s_l5.session);
#if defined(USE_DEV_FLASH)
	if (io != NULL && io->param != NULL) cog_restore(io);
	(void)cogging_comp_review_prepare(0u);
#endif
	calib_step_reset(&s_l5.step);
}

const calib_level_ops_t calib_level5_ops = {
	.start = calib_level5_start,
	.poll = calib_level5_poll,
	.abort = calib_level5_abort,
};
