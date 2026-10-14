/**
 * @file control_irq.c
 * @brief ADC 注入转换完成中断到电机控制和观测模块的接入。
 */

#include "control_irq.h"
#include "dev_dwt_counter.h"
#include "adc.h"
#include "motor_loop.h"
#include "motor_observer.h"

/**
 * @brief 在 U 相 ADC 注入转换完成时执行电流控制、观测和耗时统计。
 *
 * 电流环中断任务 典型频率  10KHZ
 * @param hadc : 完成注入转换的 ADC 句柄；仅 U 相 ADC 触发一次控制计算。
 * @note 中断上下文执行，调用前设备及 motor_loop 必须已初始化。
 */
void CURRENT_LOOP_IRQ_TASK(ADC_HandleTypeDef *hadc)
{
	if (hadc->Instance == UVW_CURRENT_U_HANDLE.Instance)
	{
		dev_dwt_counter_stop(SYS_TIMER_RECORD_IRQ_CYCLE); /* 测量电流环周期 */
		dev_dwt_counter_start(SYS_TIMER_RECORD_IRQ_CYCLE);

		dev_dwt_counter_start(SYS_TIMER_RECORD_IRQ_TOTAL); /* 测量 ISR 总耗时 */

		// 三环控制入口（电流10kHz / 速度2kHz / 位置1kHz 分频）
		motor_loop_isr();
		/* 控制完成后的唯一观察点：按需高速采样，并按位置环分频发布实时快照。 */
		dev_dwt_counter_start(SYS_TIMER_RECORD_OBSERVER); /* 分段耗时: 观察者 */
		motor_observer_on_control_isr(motor_loop_get());
		dev_dwt_counter_stop(SYS_TIMER_RECORD_OBSERVER);

		dev_dwt_counter_stop(SYS_TIMER_RECORD_IRQ_TOTAL);
	}
}
