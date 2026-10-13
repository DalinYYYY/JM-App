/**
 * @file calib_level4_torque.c
 * @brief L4 转矩基础校准（力矩常数 Kt）
 * @note 按现有 FOC 的峰值 iq 约定，由磁链推算电机轴 Kt = 1.5*p*flux。
 *       不施加电压、不重新测量磁链；输入精度由 L2.2/L2.6 或配置值决定。
 */
#include <math.h>
#include <stddef.h>
#include "calib_mgr.h"
#include "motor_info_calib.h"
#include "motor_info_storage.h"

static motor_param_t *s_param;
static calib_state_e s_state;

static calib_state_e kt_failed(calib_fail_reason_e reason)
{
	calib_mgr_set_fail_reason(reason);
	s_state = CALIB_STATE_FAILED;
	return s_state;
}

static calib_state_e poll_kt(void)
{
	if (s_state != CALIB_STATE_RUNNING)
		return s_state;

	float flux;
	uint32_t pole_pairs;
#if defined(USE_DEV_FLASH)
	/* E7 更新电气字段后不一定已同步到 motor_param，采用可读回的当前配置。
	 * 不要求本次上电重做 L2；已加载或人工填写的有效 p/flux 也可使用。 */
	const motor_info_t *info = motor_info_storage_get();
	if (info == NULL)
		return kt_failed(CALIB_FAIL_DEP_NOT_MET);
	flux = info->blocks.motor_calib.flux_linkage;
	pole_pairs = info->blocks.motor_calib.pole_pairs;
#else
	/* 无配置存储时使用运行期值，包含本次 L2 标定写入的结果。 */
	flux = s_param->motor_base.flux;
	pole_pairs = s_param->motor_base.pole_pairs;
#endif

	if (!isfinite(flux))
		return kt_failed(CALIB_FAIL_SAMPLE_ABNORMAL);
	if (pole_pairs == 0u || flux == 0.0f)
		return kt_failed(CALIB_FAIL_DEP_NOT_MET);
	/* 与 motor_info PID 17/23/24 的绝对范围一致，不依赖旧 Kt。 */
	if (pole_pairs > 128u || flux < 1.0e-5f || flux > 1.0f)
		return kt_failed(CALIB_FAIL_OUT_OF_RANGE);

	float kt = 1.5f * (float)pole_pairs * flux;
	if (!isfinite(kt) || kt < 1.0e-5f || kt > 50.0f)
		return kt_failed(CALIB_FAIL_OUT_OF_RANGE);

	/* 先提交可读回的 motor_info，再更新控制环镜像，写入失败不报 DONE。
	 * submit 仅改 RAM；0xEA 参数固化仍由上位机触发。 */
	int rc = motor_info_calib_submit_kt(kt);
	if (rc != 0)
		return kt_failed(rc == MOTOR_INFO_DISPATCH_E_BOUNDS
		                     ? CALIB_FAIL_OUT_OF_RANGE : CALIB_FAIL_FLASH_WRITE);
	s_param->motor_base.kt = kt;
	s_state = CALIB_STATE_DONE;
	return s_state;
}

static bool calib_level4_start(uint8_t submode, motor_param_t *param, float dt)
{
	(void)dt;
	if (submode != CALIB_L4_KT || param == NULL)
		return false;

	s_param = param;
	s_state = CALIB_STATE_RUNNING;
	return true;
}

static calib_state_e calib_level4_poll(void)
{
	/* L4 只有一个子模式，无需 switch 分发 */
	return poll_kt();
}

static void calib_level4_abort(void)
{
	s_param = NULL;
	s_state = CALIB_STATE_IDLE;
}

const calib_level_ops_t calib_level4_ops = {
	.start = calib_level4_start,
	.poll = calib_level4_poll,
	.abort = calib_level4_abort,
};
