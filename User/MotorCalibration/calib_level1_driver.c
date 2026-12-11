/**
 * @file calib_level1_driver.c
 * @brief L1 驱动硬件底层校准（ADC偏置/增益/电流传感器/温度/母线电压/死区特性）
 * @note L1.1 ADC 偏置标定已实现（阻塞式 1000 次采样取均值）。
 *       L1.2-6 仍为桩实现，后续逐个填充。
 *       添加新子模式：在 start/poll 的 switch 中各加一个 case。
 */
#include "calib_types.h"
#include "calib_config.h"
#include "calib_mgr.h"
#include "dev_motor.h"
#include "motor_param.h"
#include <stddef.h>

static uint8_t s_submode;

/* ===================== L1.1 ADC 偏置标定 =====================
 * 阻塞式：调用 m->phase_current.calibrate_offset() 采样 N 次取均值。
 * 须在电机不通电、相电流为 0 时调用（L7 序列中 L1.1 排在所有施加电压的标定之前）。
 * 采样数 CALIB_CFG_L1_ADC_OFFSET_SAMPLES=1000，采样间隔
 * PHASE_CURRENT_CALIB_INTERVAL_US=150µs(≥1个PWM注入周期)，约耗时 150ms。
 * ========================================================================= */
/** @brief 在零相电流条件下调用 ADC 偏置采样并报告结果。 */
static calib_state_e poll_adc_offset(void)
{
	const calib_io_t *io = calib_mgr_get_io();
	dev_motor_t *m = io->motor;

	/* 阻塞式采样：calibrate_offset 内部循环 N 次 dev_phase_current_get_value */
	m->phase_current.calibrate_offset(&m->phase_current, CALIB_CFG_L1_ADC_OFFSET_SAMPLES);

	calib_mgr_mark_done(CALIB_LEVEL1_DRIVER, CALIB_L1_ADC_OFFSET);
	return CALIB_STATE_DONE;
}

/**
 * @brief 校验 L1 驱动子模式，并初始化本次标定状态。
 * @param submode : L1 子模式，枚举定义见 calib_types.h。
 * @param param : 本次标定关联的运行参数。
 * @param dt : 标定控制周期，单位 s。
 * @return : true=子模式已接受；false=子模式或启动条件无效。
 */
static bool calib_level1_start(uint8_t submode, motor_param_t *param, float dt)
{
	(void)param;
	(void)dt;
	s_submode = submode;

	switch (submode)
	{
		case CALIB_L1_ADC_OFFSET:
		case CALIB_L1_ADC_GAIN:
		case CALIB_L1_CURRENT_SENSOR:
		case CALIB_L1_TEMP_SENSOR:
		case CALIB_L1_VBUS:
		case CALIB_L1_DEADTIME:
			return true;
		default:
			return false; /* 不支持的子模式 */
	}
}

/**
 * @brief 按控制节拍推进当前 L1 驱动子模式。
 * @return : RUNNING=继续推进；DONE=成功；FAILED=失败；其他值表示未运行。
 */
static calib_state_e calib_level1_poll(void)
{
	switch (s_submode)
	{
		case CALIB_L1_ADC_OFFSET: return poll_adc_offset();
		case CALIB_L1_ADC_GAIN:
		case CALIB_L1_CURRENT_SENSOR:
		case CALIB_L1_TEMP_SENSOR:
		case CALIB_L1_VBUS:
		case CALIB_L1_DEADTIME:
			return CALIB_STATE_DONE; /* 保留未实现子项的既有应答 */
		default: return CALIB_STATE_FAILED;
	}
}

const calib_level_ops_t calib_level1_ops = {
	.start = calib_level1_start,
	.poll = calib_level1_poll,
	.abort = NULL,
};
