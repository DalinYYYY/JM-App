/**
 * @file calib_level3_encoder.c
 * @brief 编码器零位与方向标定。两项都使用不含 offset/dir 的原始机械角。
 */
#include "calib_types.h"
#include "calib_config.h"
#include "calib_config_runtime.h"
#include "calib_mgr.h"
#include "calib_hw.h"
#include "dev_motor.h"
#include "motor_param.h"
#include "calib_step.h"
#include "calib_validate.h"
#include "motor_info_calib.h"

enum { ALIGN_D, ALIGN_POS_Q, RETURN_D, ALIGN_NEG_Q };

static struct
{
	uint8_t submode;
	calib_step_t step;
	calib_hw_session_t session;
	uint32_t elapsed;
	float anchor_deg;
	float position_deg[4];
} s_l3;

static calib_state_e encoder_fail(calib_fail_reason_e reason, calib_detail_e detail)
{
	calib_mgr_set_fail_reason(reason);
	calib_mgr_set_detail(detail);
	calib_hw_exit(&s_l3.session);
	return CALIB_STATE_FAILED;
}

/* 以首个稳定读数为基准展开，再归一化均值。359.9°、0.1° 属于同一簇。 */
static bool sample_position(float raw, float expected_travel)
{
	if (!(raw >= 0.0f && raw < 360.0f)) return false;
	if (s_l3.step.sample_cnt == 0u) s_l3.anchor_deg = raw;
	float delta = calib_angle_delta_deg(raw, s_l3.anchor_deg);
	if (fabsf(delta) > expected_travel * 0.25f) return false;
	calib_step_accumulate(&s_l3.step, delta);
	return true;
}

static calib_state_e poll_alignment(void)
{
	const calib_io_t *io = calib_mgr_get_io();
	dev_motor_t *m = io->motor;
	bool zero_only = s_l3.submode == CALIB_L3_ZERO_OFFSET;
	const uint8_t stage = s_l3.step.cur;
	const uint32_t align_ticks = calib_cfg_l3_align_ticks();
	const uint32_t dir_ticks = calib_cfg_l3_dir_ticks();
	const uint32_t samples = calib_cfg_l3_sample_count();
	const uint32_t hold_ticks = stage == ALIGN_D ? align_ticks : dir_ticks;
	const calib_motor_ident_t *ident = calib_motor_ident_get();
	if (ident->pole_pairs == 0u || ident->pole_pairs > CALIB_CFG_POLE_PAIRS_MAX || samples == 0u)
		return encoder_fail(CALIB_FAIL_OUT_OF_RANGE, CALIB_DETAIL_NONE);
	const float expected = 90.0f / (float)ident->pole_pairs;

	if (s_l3.elapsed == 0u)
	{
		calib_hw_enter(&s_l3.session, m);
		if (zero_only) calib_mgr_set_step(1u);
	}
	float ud = 0.0f, uq = 0.0f;
	if (stage == ALIGN_D || stage == RETURN_D)
	{
		ud = calib_cfg_l3_align_voltage_v();
		if (zero_only && calib_is_low_r())
			ud += fminf(CALIB_CFG_L3_ZERO_CURRENT_BOOST_A, ident->peak_current * 0.05f) * ident->r;
	}
	else
		uq = (stage == ALIGN_POS_Q ? 1.0f : -1.0f) * calib_cfg_l3_dir_voltage_v();
	calib_hw_apply_voltage(&s_l3.session, ud, uq, 0.0f);
	calib_mgr_set_progress_ratio(++s_l3.elapsed, align_ticks + samples +
		(zero_only ? 0u : 3u * (dir_ticks + samples)));
	if (s_l3.step.tick < hold_ticks)
	{
		++s_l3.step.tick;
		return CALIB_STATE_RUNNING;
	}
	if (zero_only && s_l3.step.sample_cnt == 0u) calib_mgr_set_step(2u);
	if (!sample_position(calib_hw_get_encoder_raw_deg(m), expected))
		return encoder_fail(CALIB_FAIL_SAMPLE_ABNORMAL, CALIB_DETAIL_ENCODER_SAMPLE);
	if (s_l3.step.sample_cnt < samples) return CALIB_STATE_RUNNING;

	float pos = s_l3.anchor_deg + calib_step_average(&s_l3.step);
	if (pos < 0.0f) pos += 360.0f;
	if (pos >= 360.0f) pos -= 360.0f;
	s_l3.position_deg[stage] = pos;

	if (zero_only)
	{
		calib_mgr_set_step(3u);
		if (motor_info_calib_submit_enc_zero(pos) != 0)
			return encoder_fail(CALIB_FAIL_FLASH_WRITE, CALIB_DETAIL_NONE);
		m->encoder.set_offset(&m->encoder, pos);
		io->param->encoder_param.enc_offset = pos;
		io->param->encoder_param.elec_angle_bias = 0.0f;
	}
	else if (stage < ALIGN_NEG_Q)
	{
		calib_step_reset(&s_l3.step);
		calib_step_next(&s_l3.step, stage + 1u);
		calib_mgr_set_step(stage + 1u);
		return CALIB_STATE_RUNNING;
	}
	else
	{
		float plus = calib_angle_delta_deg(s_l3.position_deg[ALIGN_POS_Q], s_l3.position_deg[ALIGN_D]);
		float minus = calib_angle_delta_deg(pos, s_l3.position_deg[RETURN_D]);
		float closure = calib_angle_delta_deg(s_l3.position_deg[RETURN_D], s_l3.position_deg[ALIGN_D]);
		if (fabsf(plus) < 0.5f * expected || fabsf(minus) < 0.5f * expected)
			return encoder_fail(CALIB_FAIL_MOTOR_STUCK, CALIB_DETAIL_ENCODER_TRAVEL);
		if (plus * minus >= 0.0f || fabsf(plus) > 1.5f * expected || fabsf(minus) > 1.5f * expected ||
		    fabsf(plus + minus) > 0.5f * expected || fabsf(closure) > 0.5f * expected)
			return encoder_fail(CALIB_FAIL_SAMPLE_ABNORMAL, CALIB_DETAIL_ENCODER_TRAVEL);
		int8_t dir = plus > 0.0f ? 1 : -1;
		int8_t phase_dir = calib_mgr_get_phase_seq_direction();
		if (phase_dir != 0 && phase_dir != dir)
			return encoder_fail(CALIB_FAIL_SAMPLE_ABNORMAL, CALIB_DETAIL_ENCODER_PHASE_MISMATCH);
		if (motor_info_calib_submit_enc_direction(dir) != 0)
			return encoder_fail(CALIB_FAIL_FLASH_WRITE, CALIB_DETAIL_NONE);
		m->encoder.set_dir(&m->encoder, dir);
		io->param->encoder_param.enc_direction = dir;
	}
	calib_hw_exit(&s_l3.session);
	calib_mgr_mark_done(CALIB_LEVEL3_ENCODER, s_l3.submode);
	return CALIB_STATE_DONE;
}

/* ===================== ops 接口 ===================== */
/**
 * @brief 校验 L3 编码器子模式，并初始化本次标定状态。
 * @param submode : L3 子模式，枚举定义见 calib_types.h。
 * @param param : 本次标定关联的运行参数。
 * @param dt : 标定控制周期，单位 s。
 * @return : true=子模式已接受；false=子模式或启动条件无效。
 */
static bool calib_level3_start(uint8_t submode, motor_param_t *param, float dt)
{
	(void)param;
	(void)dt;

	s_l3.submode = submode;
	s_l3.elapsed = 0u;
	calib_step_reset(&s_l3.step);
	s_l3.session.motor = NULL;
	s_l3.session.orig_ele_cb = NULL;
	s_l3.session.forced_ele_angle = 0.0f;

	switch (submode)
	{
		case CALIB_L3_ZERO_OFFSET:
		case CALIB_L3_DIRECTION:
		case CALIB_L3_LINEARITY:
		case CALIB_L3_SINCOS:
		case CALIB_L3_MULTITURN_ZERO:
			return true;
		default:
			return false;
	}
}

/**
 * @brief 按控制节拍推进当前 L3 编码器子模式。
 * @return : RUNNING=继续推进；DONE=成功；FAILED=失败；其他值表示未运行。
 */
static calib_state_e calib_level3_poll(void)
{
	switch (s_l3.submode)
	{
		case CALIB_L3_ZERO_OFFSET:
		case CALIB_L3_DIRECTION: return poll_alignment();
		case CALIB_L3_LINEARITY:
		case CALIB_L3_SINCOS:
		case CALIB_L3_MULTITURN_ZERO:
			return CALIB_STATE_DONE; /* 保留未实现子项的既有应答 */
		default: return CALIB_STATE_FAILED;
	}
}

/** @brief 中止 L3 编码器标定并复位该级运行状态。 */
static void calib_level3_abort(void)
{
	const calib_io_t *io = calib_mgr_get_io();
	if (io != NULL && io->motor != NULL)
		calib_hw_exit(&s_l3.session);
	calib_step_reset(&s_l3.step);
}

const calib_level_ops_t calib_level3_ops = {
	.start = calib_level3_start,
	.poll = calib_level3_poll,
	.abort = calib_level3_abort,
};
