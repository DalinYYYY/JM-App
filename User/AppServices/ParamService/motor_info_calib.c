/**
 * @file        motor_info_calib.c
 * @brief       标定结果回流 motor_info 的提交 API 实现
 *
 * @author      Dalin (dalinyy@163.com)
 * @version     1.0
 * @date        2026-07-02
 */
#include "motor_info_calib.h"
#include "motor_info_storage.h"
#include "motor_loop.h"

#if defined(USE_DEV_FLASH)

/* ===== 内部工具：取全局 motor_info 句柄并校验 ===== */
/**
 * @brief 取得 motor_info RAM 参数实例，供标定结果写入使用。
 * @return : RAM 配置指针；存储服务不可用时为 NULL。
 */
static motor_info_t *get_info_checked(void)
{
	return motor_info_storage_get(); /* init 后保证非 NULL */
}

/* ===== L2.3 R ===== */
/** @brief 提交 L2.3 R（相电阻）标定结果 */
int motor_info_calib_submit_r(float r)
{
	motor_info_t *p = get_info_checked();
	if (p == NULL)
		return -1;
	return motor_info_write_f32(p, MOTOR_INFO_PID_PHASE_RESISTANCE, r);
}

/* ===== L2.4 Ld ===== */
/** @brief 提交 L2.4 Ld（d轴电感）标定结果 */
int motor_info_calib_submit_ld(float ld)
{
	motor_info_t *p = get_info_checked();
	if (p == NULL)
		return -1;
	return motor_info_write_f32(p, MOTOR_INFO_PID_PHASE_INDUCTANCE_D, ld);
}

/* ===== L2.5 Lq ===== */
/** @brief 提交 L2.5 Lq（q轴电感）标定结果 */
int motor_info_calib_submit_lq(float lq)
{
	motor_info_t *p = get_info_checked();
	if (p == NULL)
		return -1;
	return motor_info_write_f32(p, MOTOR_INFO_PID_PHASE_INDUCTANCE_Q, lq);
}

/* ===== L2.6 flux ===== */
/** @brief 提交 L2.6 flux（磁链）标定结果 */
int motor_info_calib_submit_flux(float flux)
{
	motor_info_t *p = get_info_checked();
	if (p == NULL)
		return -1;
	return motor_info_write_f32(p, MOTOR_INFO_PID_FLUX_LINKAGE, flux);
}

/* ===== L4.1 torque_constant（峰值 iq 对应的电机轴转矩常数）===== */
/** @brief 提交 L4.1 电机轴转矩常数，Kt = 1.5*p*flux */
int motor_info_calib_submit_kt(float kt)
{
	motor_info_t *p = get_info_checked();
	if (p == NULL)
		return -1;
	return motor_info_write_f32(p, MOTOR_INFO_PID_TORQUE_CONSTANT, kt);
}

/* ===== L2.2 pole_pairs ===== */
/** @brief 提交 L2.2 pole_pairs（极对数）标定结果 */
int motor_info_calib_submit_pole_pairs(uint32_t pole_pairs)
{
	motor_info_t *p = get_info_checked();
	if (p == NULL)
		return -1;
	return motor_info_write_u32(p, MOTOR_INFO_PID_POLE_PAIRS, pole_pairs);
}

/* ===== L6.1 rotor_inertia（轴系转动惯量）===== */
/** @brief 提交 L6.1 rotor_inertia（轴系转动惯量）标定结果 */
int motor_info_calib_submit_inertia(float inertia)
{
	motor_info_t *p = get_info_checked();
	if (p == NULL)
		return -1;
	return motor_info_write_f32(p, MOTOR_INFO_PID_ROTOR_INERTIA, inertia);
}

/* ===== L5.3 死区补偿（压降 + 使能，两项与运行期 RAM 状态一致）===== */
/** @brief 提交 L5.3 死区补偿标定结果 */
int motor_info_calib_submit_deadtime_comp(float v_dt, uint32_t enable)
{
	motor_info_t *p = get_info_checked();
	if (p == NULL)
		return -1;
	int rc = motor_info_write_f32(p, MOTOR_INFO_PID_COMP_DU_V, v_dt);
	if (rc != 0)
		return rc;
	return motor_info_write_u32(p, MOTOR_INFO_PID_DEADTIME_COMP_ENABLE, enable);
}

/* ===== L2.1 direction（相序辨识产出，0=正向 1=反向）===== */
/** @brief 提交 L2.1 direction（相序方向）标定结果 */
int motor_info_calib_submit_direction(uint32_t direction)
{
	motor_info_t *p = get_info_checked();
	if (p == NULL)
		return -1;
	uint32_t old_direction = p->blocks.motor_calib.direction;
	int rc = motor_info_write_u32(p, MOTOR_INFO_PID_DIRECTION, direction);
	if (rc != 0) return rc;
	rc = motor_info_write_i32(p, MOTOR_INFO_PID_ENC_DIRECTION, direction == 0u ? 1 : -1);
	if (rc != 0) p->blocks.motor_calib.direction = old_direction;
	else motor_loop_position_invalidate(true);
	return rc;
}

/** @brief d 轴对齐得到原始机械零位，清电角偏置，保留独立辨识的方向。 */
int motor_info_calib_submit_enc_zero(float enc_offset)
{
	motor_info_t *p = get_info_checked();
	if (p == NULL)
		return -1;
	float old_offset = p->blocks.motor_calib.enc_offset;
	int rc = motor_info_write_f32(p, MOTOR_INFO_PID_ENC_OFFSET, enc_offset);
	if (rc != 0) return rc;
	rc = motor_info_write_f32(p, MOTOR_INFO_PID_ELEC_ANGLE_BIAS, 0.0f);
	if (rc != 0) p->blocks.motor_calib.enc_offset = old_offset;
	else motor_loop_position_invalidate(true);
	return rc;
}

/* ===== L3.2 编码器方向 ===== */
/** @brief 提交 L3.2 编码器方向标定结果 */
int motor_info_calib_submit_enc_direction(int32_t enc_direction)
{
	if (enc_direction != 1 && enc_direction != -1) return MOTOR_INFO_DISPATCH_E_BOUNDS;
	return motor_info_calib_submit_direction(enc_direction < 0 ? 1u : 0u);
}

/* ===== L7 置位 is_calibrated ===== */
/** @brief 标记电机已完成全流程标定(is_calibrated = 1) */
int motor_info_calib_mark_calibrated(void)
{
	motor_info_t *p = get_info_checked();
	if (p == NULL)
		return -1;
	p->blocks.motor_calib.is_calibrated = 1U; /* L7 自动置位，也允许主机显式设置 0/1。 */
	return 0;
}

/* ===== 重置标定状态 ===== */
/** @brief 清除标定状态(is_calibrated = 0)，并清零电机电气字段 */
int motor_info_calib_reset(void)
{
	motor_info_t *p = get_info_checked();
	if (p == NULL)
		return -1;

	p->blocks.motor_calib.is_calibrated = 0U;
	(void)motor_info_write_f32(p, MOTOR_INFO_PID_PHASE_RESISTANCE, 0.0f);
	(void)motor_info_write_f32(p, MOTOR_INFO_PID_PHASE_INDUCTANCE_D, 0.0f);
	(void)motor_info_write_f32(p, MOTOR_INFO_PID_PHASE_INDUCTANCE_Q, 0.0f);
	(void)motor_info_write_f32(p, MOTOR_INFO_PID_FLUX_LINKAGE, 0.0f);
	(void)motor_info_write_f32(p, MOTOR_INFO_PID_ELEC_ANGLE_BIAS, 0.0f);
	(void)motor_info_write_f32(p, MOTOR_INFO_PID_ENC_OFFSET, 0.0f);
	(void)motor_info_write_i32(p, MOTOR_INFO_PID_ENC_DIRECTION, 0);
	motor_loop_position_invalidate(true);

	return 0;
}

/* ===== 重置标定状态（保留电机本体参数，仅清编码器+is_calibrated）=====
 * 用于场景 C: 同一电机重做编码器标定（如零位漂移），保留电气字段和限幅字段。*/
/** @brief 重置标定状态以便重新标定（保留电机本体参数） */
int motor_info_calib_reset_for_recalibration(void)
{
	motor_info_t *p = get_info_checked();
	if (p == NULL)
		return -1;

	/* 清除标定状态标志 */
	p->blocks.motor_calib.is_calibrated = 0U;
	/* 清除编码器标定字段（L3 标定结果）*/
	(void)motor_info_write_f32(p, MOTOR_INFO_PID_ELEC_ANGLE_BIAS, 0.0f);
	(void)motor_info_write_f32(p, MOTOR_INFO_PID_ENC_OFFSET, 0.0f);
	(void)motor_info_write_i32(p, MOTOR_INFO_PID_ENC_DIRECTION, 0);  /* 0 视为未标定，apply_info 会 fallback=1 */
	motor_loop_position_invalidate(true);

	/* 保留：R/Ld/Lq/flux/pole_pairs/kt/inertia（电机本体参数）
	 *      peak_current/max_speed（运行时限幅参数）
	 *      protect_over_current（保护阈值）
	 *      decouple_algo/bemf_ff_enable/deadtime_comp_enable（解耦配置）*/
	return 0;
}

#else /* !USE_DEV_FLASH */

/* ===== 未启用 Flash 存储的 stub 实现 =====
 * V1 等未启用 USE_DEV_FLASH 的板级配置: 无 motor_info_t 全局实例, 标定结果
 * 仅写入运行期 motor_param_t(由 calib_level*.c 直接调用 motor_param_set_*),
 * 不持久化到 Flash。本组 stub 返回 0(成功)使标定流程继续, 实际不保存任何数据。
 * 上位机 0xEA 命令在 jm_proto_ops.c 中已被 #if 屏蔽, 不会触发保存。*/
/** @brief 提交 L2.3 R（相电阻）标定结果 */
int motor_info_calib_submit_r(float r)                 { (void)r; return 0; }
/** @brief 提交 L2.4 Ld（d轴电感）标定结果 */
int motor_info_calib_submit_ld(float ld)               { (void)ld; return 0; }
/** @brief 提交 L2.5 Lq（q轴电感）标定结果 */
int motor_info_calib_submit_lq(float lq)               { (void)lq; return 0; }
/** @brief 提交 L2.6 flux（磁链）标定结果 */
int motor_info_calib_submit_flux(float flux)           { (void)flux; return 0; }
/** @brief 提交 L4.1 电机轴转矩常数，Kt = 1.5*p*flux */
int motor_info_calib_submit_kt(float kt)               { (void)kt; return 0; }
/** @brief 提交 L2.2 pole_pairs（极对数）标定结果 */
int motor_info_calib_submit_pole_pairs(uint32_t pp)    { (void)pp; return 0; }
/** @brief 提交 L6.1 rotor_inertia（轴系转动惯量）标定结果 */
int motor_info_calib_submit_inertia(float inertia)     { (void)inertia; return 0; }
/** @brief 提交 L5.3 死区补偿标定结果 */
int motor_info_calib_submit_deadtime_comp(float v_dt, uint32_t en)
{ (void)v_dt; (void)en; return 0; }
/** @brief 提交 L2.1 direction（相序方向）标定结果 */
int motor_info_calib_submit_direction(uint32_t dir)   { (void)dir; return 0; }
/** @brief 提交 L3.1 编码器零位标定结果 */
int motor_info_calib_submit_enc_zero(float off)        { (void)off; return 0; }
/** @brief 提交 L3.2 编码器方向标定结果 */
int motor_info_calib_submit_enc_direction(int32_t dir) { (void)dir; return 0; }
/** @brief 标记电机已完成全流程标定(is_calibrated = 1) */
int motor_info_calib_mark_calibrated(void)             { return 0; }
/** @brief 清除标定状态(is_calibrated = 0)，并清零电机电气字段 */
int motor_info_calib_reset(void)                       { return 0; }
/** @brief 重置标定状态以便重新标定（保留电机本体参数） */
int motor_info_calib_reset_for_recalibration(void)     { return 0; }

#endif /* USE_DEV_FLASH */
