/**
 * @file calib_level3_encoder.c
 * @brief L3 编码器校准（零位/方向/线性度/正余弦/多圈零点）
 * @note 重构后：硬件访问通过 calib_hw 共享层，参数通过 calib_config.h 集中管理。
 *       零位标定（d轴对齐法）与方向标定（施加uq观测角度变化）为真实实现；
 *       线性度/正余弦/多圈零点保持桩实现。
 *
 * @par 零位标定原理
 *   施加 ud 电压（强制电角度=0），转子磁场与 A 相绕组对齐。
 *   稳定后读取编码器原始角度作为 offset（机械零点对应的编码器读数）。
 *
 * @par 方向标定原理
 *   先用 ud 电压对齐转子到电角度 0 位置（消除转子初始位置随机性），
 *   再施加正向 uq 电压（此时 cos(δ)≈1，产生确定性正向力矩），
 *   观测编码器角度变化方向。角度增大→CW（正向），角度减小→CCW（反向）。
 */
#include "calib_types.h"
#include "calib_config.h"
#include "calib_config_runtime.h" /* 运行期派生参数 */
#include "calib_mgr.h"
#include "calib_hw.h"
#include "dev_motor.h" /* 通过 dev_motor_t.encoder 抽象层访问编码器，不直接依赖具体芯片 */
#include "motor_param.h"
#include "calib_step.h"
#include "calib_validate.h"
#include "motor_info_calib.h"

/* ===================== 模块私有状态（合并为单一结构体）===================== */
static struct
{
	uint8_t submode;
	calib_step_t step;          /* 统一状态机骨架（cur/tick/sample_cnt/sample_sum）*/
	float dir_start_angle;      /* 方向测试起始角度 */
	calib_hw_session_t session; /* 标定电压会话（替换电角度回调 + 施加电压）*/
} s_l3;

/* ===================== 零位标定状态机 =====================
 * STEP 0: 初始化，施加 ud 电压（电角度强制为0），转子开始对齐
 * STEP 1: 等待转子稳定对齐（calib_cfg_l3_align_ticks() 个周期）
 * STEP 2: 多次采样编码器原始角度取平均
 * STEP 3: 写入 offset 到抽象编码器层和 encoder_param，撤销电压，完成
 * ========================================================== */
/** @brief 对齐转子后平均原始编码器角，写入电角度零位配置。 */
static calib_state_e poll_zero_offset(void)
{
	const calib_io_t *io = calib_mgr_get_io();
	dev_motor_t *m = io->motor;
	uint32_t align_ticks = calib_cfg_l3_align_ticks();
	float total_ticks = (float)align_ticks + (float)calib_cfg_l3_sample_count();
	float align_voltage = calib_cfg_l3_align_voltage_v();
	if (calib_is_low_r())
	{
		const calib_motor_ident_t *ident = calib_motor_ident_get();
		align_voltage += fminf(CALIB_CFG_L3_ZERO_CURRENT_BOOST_A, ident->peak_current * 0.05f) * ident->r;
	}

	switch (s_l3.step.cur)
	{
		case 0: /* 施加 d 轴对齐电压 */
			calib_hw_enter(&s_l3.session, m);
			/* 零位保存未补偿的原始角度，get_raw_deg 不受方向影响。
			 * 本流程先统一运行方向为正向，case 3 同步配置；后续方向标定再确定方向。 */
			m->encoder.set_dir(&m->encoder, 1);
			calib_hw_apply_voltage(&s_l3.session, align_voltage, 0.0f, 0.0f);
			calib_mgr_set_step(0);
			calib_step_next(&s_l3.step, 1);
			calib_mgr_set_step(1);
			return CALIB_STATE_RUNNING;

		case 1: /* 等待转子稳定对齐 */
			calib_hw_apply_voltage(&s_l3.session, align_voltage, 0.0f, 0.0f);
			calib_mgr_set_progress_ratio(s_l3.step.tick + 1u, total_ticks);
			if (calib_step_wait(&s_l3.step, calib_cfg_l3_align_ticks()))
				return CALIB_STATE_RUNNING;
			calib_step_next(&s_l3.step, 2);
			calib_mgr_set_step(2);
			return CALIB_STATE_RUNNING;

		case 2: /* 多次采样编码器原始角度 */
			calib_hw_apply_voltage(&s_l3.session, align_voltage, 0.0f, 0.0f);
			calib_step_accumulate(&s_l3.step, calib_hw_get_encoder_raw_deg(m));
			calib_mgr_set_progress_ratio((float)align_ticks + s_l3.step.sample_cnt, total_ticks);
			if (s_l3.step.sample_cnt < calib_cfg_l3_sample_count())
				return CALIB_STATE_RUNNING;
			calib_step_next(&s_l3.step, 3);
			calib_mgr_set_step(3);
			return CALIB_STATE_RUNNING;

		case 3: /* 写入标定结果，完成 */
		{
			float avg_deg = calib_step_average(&s_l3.step);
			/* 通过抽象编码器层写入运行时（offset = 对齐位置的原始角度，使 mech_angle=0）*/
			m->encoder.set_offset(&m->encoder, avg_deg);
			m->encoder.set_dir(&m->encoder, 1); /* 零位标定先置 CW，方向由后续方向标定确定 */
			/* 写入 motor_param_t（持久化），enc_offset 用 deg 角度值 */
			if (!calib_validate_enc_offset(avg_deg))
			{
				calib_mgr_set_fail_reason(CALIB_FAIL_OUT_OF_RANGE);
				calib_hw_exit(&s_l3.session);
				return CALIB_STATE_FAILED;
			}
			(io->param)->encoder_param.enc_offset = avg_deg;
			(io->param)->encoder_param.enc_direction = 1; /* 1=CW */
			(io->param)->encoder_param.elec_angle_bias = 0.0f;
			/* 提交零位标定结果到 motor_info */
			(void)motor_info_calib_submit_enc_zero(0.0f, avg_deg, 1);
			calib_hw_exit(&s_l3.session);
			calib_mgr_mark_done(CALIB_LEVEL3_ENCODER, CALIB_L3_ZERO_OFFSET);
			calib_step_reset(&s_l3.step);
			return CALIB_STATE_DONE;
		}

		default:
			calib_mgr_set_fail_reason(CALIB_FAIL_TIMEOUT);
			calib_hw_exit(&s_l3.session);
			return CALIB_STATE_FAILED;
	}
}

/* ===================== 方向标定状态机 =====================
 * STEP 0: 施加 ud 对齐电压，把转子拉到电角度 0 位置
 * STEP 1: 等待转子稳定对齐（align_ticks=2s）
 * STEP 2: 记录对齐后起始角度，切换为 uq 电压
 * STEP 3: 持续施加 uq，等待 dir_ticks 个周期让电机转动
 * STEP 4: 采样角度变化方向，判定 CW/CCW，写入 direction，撤销电压，完成
 *
 * @note 方向标定前提：零位已标定（offset 已写入）。
 *       若未标定，先执行零位标定再执行方向标定。
 *       预对齐步骤消除转子初始位置随机性，避免 cos(δ) 符号随机导致方向结果不稳定。
 * ================================================================== */
/** @brief 对齐后施加 q 轴电压，根据机械角变化辨识编码器方向。 */
static calib_state_e poll_direction(void)
{
	const calib_io_t *io = calib_mgr_get_io();
	dev_motor_t *m = io->motor;
	uint32_t align_ticks = calib_cfg_l3_align_ticks();
	float total_ticks = (float)align_ticks + (float)calib_cfg_l3_dir_ticks();

	switch (s_l3.step.cur)
	{
		case 0: /* 施加 ud 对齐电压，把转子拉到电角度 0 位置 */
			calib_hw_enter(&s_l3.session, m);
			/* 临时设为正向(1)，确保下文读取的机械角度不含方向补偿。
			 * 否则 delta 会包含上次方向的符号，导致重复标定结果交替正负。
			 * 标定完成后 case 4 会设置正确的 enc_dir */
			m->encoder.set_dir(&m->encoder, 1);
			calib_hw_apply_voltage(&s_l3.session, calib_cfg_l3_align_voltage_v(), 0.0f, 0.0f);
			calib_mgr_set_step(0);
			calib_step_next(&s_l3.step, 1);
			calib_mgr_set_step(1);
			return CALIB_STATE_RUNNING;

		case 1: /* 等待转子稳定对齐（复用 align_ticks=2s）*/
			calib_hw_apply_voltage(&s_l3.session, calib_cfg_l3_align_voltage_v(), 0.0f, 0.0f);
			calib_mgr_set_progress_ratio(s_l3.step.tick + 1u, total_ticks);
			if (calib_step_wait(&s_l3.step, calib_cfg_l3_align_ticks()))
				return CALIB_STATE_RUNNING;
			calib_step_next(&s_l3.step, 2);
			calib_mgr_set_step(2);
			return CALIB_STATE_RUNNING;

		case 2: /* 记录对齐后起始角度，切换为 uq 电压 */
			s_l3.dir_start_angle = calib_hw_get_encoder_mech_angle(m);
			calib_hw_apply_voltage(&s_l3.session, 0.0f, calib_cfg_l3_dir_voltage_v(), 0.0f);
			calib_step_next(&s_l3.step, 3);
			calib_mgr_set_step(3);
			return CALIB_STATE_RUNNING;

		case 3: /* 持续施加 uq，等待电机转动 */
			calib_hw_apply_voltage(&s_l3.session, 0.0f, calib_cfg_l3_dir_voltage_v(), 0.0f);
			calib_mgr_set_progress_ratio((float)align_ticks + s_l3.step.tick + 1u, total_ticks);
			if (calib_step_wait(&s_l3.step, calib_cfg_l3_dir_ticks()))
				return CALIB_STATE_RUNNING;
			calib_step_next(&s_l3.step, 4);
			calib_mgr_set_step(4);
			return CALIB_STATE_RUNNING;

		case 4: /* 采样当前角度，判定方向 */
		{
			float end_angle = calib_hw_get_encoder_mech_angle(m);
			float delta = end_angle - s_l3.dir_start_angle;
			/* 处理 0/360 跳变：若 delta 绝对值 >180，说明跨越了 0° 边界 */
			if (delta > 180.0f)
				delta -= 360.0f;
			else if (delta < -180.0f)
				delta += 360.0f;

			int8_t enc_dir;
			if (delta > 0.5f)       /* 角度增大 → 正向 CW */
				enc_dir = 1;
			else if (delta < -0.5f) /* 角度减小 → 反向 CCW */
				enc_dir = -1;
			else                    /* 角度几乎无变化，可能电机未转动 */
			{
				calib_mgr_set_fail_reason(CALIB_FAIL_MOTOR_STUCK);
				calib_hw_exit(&s_l3.session);
				return CALIB_STATE_FAILED;
			}

			if (!calib_validate_enc_direction(enc_dir))
			{
				calib_mgr_set_fail_reason(CALIB_FAIL_OUT_OF_RANGE);
				calib_hw_exit(&s_l3.session);
				return CALIB_STATE_FAILED;
			}
			/* 通过抽象编码器层写入运行时方向（统一 -1/1 约定）*/
			m->encoder.set_dir(&m->encoder, enc_dir);
			/* 写入 motor_param_t（持久化） */
			(io->param)->encoder_param.enc_direction = enc_dir;
			(void)motor_info_calib_submit_enc_direction(enc_dir);
			calib_hw_exit(&s_l3.session);
			calib_mgr_mark_done(CALIB_LEVEL3_ENCODER, CALIB_L3_DIRECTION);
			calib_step_reset(&s_l3.step);
			return CALIB_STATE_DONE;
		}

		default:
			calib_mgr_set_fail_reason(CALIB_FAIL_TIMEOUT);
			calib_hw_exit(&s_l3.session);
			return CALIB_STATE_FAILED;
	}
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
		case CALIB_L3_ZERO_OFFSET: return poll_zero_offset();
		case CALIB_L3_DIRECTION: return poll_direction();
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
