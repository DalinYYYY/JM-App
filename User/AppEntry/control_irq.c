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
		DEV_DWT_IRQ_STOP(SYS_TIMER_RECORD_IRQ_CYCLE); /* 测量电流环周期 */
		DEV_DWT_IRQ_START(SYS_TIMER_RECORD_IRQ_CYCLE);
#if JM_DEBUG_DWT_ISR_TRACE
		dev_dwt_isr_trace_begin();
#endif
#if JM_DWT_PROBE_MODE == JM_DWT_PROBE_TOTAL
		const uint32_t irq_start = drv_dwt_timer_get_ticks();
#else
		DEV_DWT_IRQ_START(SYS_TIMER_RECORD_IRQ_TOTAL); /* 包含冻结采样与重建窗口检查 */
#endif
#if defined(PHASE_CURRENT_RECONSTRUCT_EN) && PHASE_CURRENT_RECONSTRUCT_EN
		motor_loop_t *loop = motor_loop_get();
		/* 在编码器SPI及状态机计算前冻结三相JDR和该次PWM窗口。 */
		DEV_DWT_PROFILE_START(SYS_TIMER_RECORD_IRQ_ADC_CAPTURE);
		dev_phase_current_capture_pwm_sample(&loop->motor.phase_current, &loop->motor.half_bridge,
			loop->sys.top_state == TOP_FSM_RUN && loop->sys.motor.ref.ctrl_type >= REF_CTRL_CURRENT);
		DEV_DWT_PROFILE_STOP(SYS_TIMER_RECORD_IRQ_ADC_CAPTURE);
#endif
		// 三环控制入口（电流10kHz / 速度2kHz / 位置1kHz 分频）
		motor_loop_isr();
		/* 控制完成后的唯一观察点：按需高速采样，并按位置环分频发布实时快照。 */
		DEV_DWT_MODULE_START(SYS_TIMER_RECORD_OBSERVER); /* 分段耗时: 观察者 */
		motor_observer_on_control_isr(motor_loop_get());
		DEV_DWT_MODULE_STOP(SYS_TIMER_RECORD_OBSERVER);

#if JM_DWT_PROBE_MODE == JM_DWT_PROBE_TOTAL
		dev_dwt_counter_record_irq(irq_start, drv_dwt_timer_get_ticks());
#else
		DEV_DWT_IRQ_STOP(SYS_TIMER_RECORD_IRQ_TOTAL);
#endif
#if JM_DEBUG_DWT_ISR_TRACE
		const motor_loop_t *trace_loop = motor_loop_get();
		dev_dwt_isr_trace_end(trace_loop->sched_cnt, trace_loop->sys.top_state, trace_loop->sys.motor.ref.ctrl_type);
#endif
	}
}
