#ifndef _DEV_DWT_COUNTER_H_
#define _DEV_DWT_COUNTER_H_

#include "drv_dwt_timer.h"
#include "runtime_param.h"
#ifdef __cplusplus
extern "C"
{
#endif

	typedef struct dwtTimer_s
	{
		uint32_t now_records[SYS_TIMER_RECORD_MAX_INDEX];      /* 记录各索引对应的起始时刻(DWT_CYCCNT计数值) */
		uint32_t duration_records[SYS_TIMER_RECORD_MAX_INDEX]; /* 记录各索引对应的持续时长(时钟周期数) */
		float duration_us[SYS_TIMER_RECORD_MAX_INDEX];         /* 记录各索引对应的持续时长(微秒) */
		uint32_t sys_freq_hz;                                  /* 系统时钟频率，单位Hz */
		float ticks_to_us;                                     /* 时钟周期数→微秒的换算系数(1e6/freq)，用于快速换算 */
	} dwtTimer_t;

	/* 全局实例（定义在 dev_dwt_counter.c），供调试映射指针绑定 */
	extern dwtTimer_t dwt_timer;

	/**
 * @brief  初始化DWT计数器（含底层周期计数器使能与频率换算系数计算）
 */
	void dev_dwt_counter_init(void);

#if JM_DWT_PROBE_MODE == JM_DWT_PROBE_FULL
	/**
 * @brief  打点：记录指定索引的起始时刻
 * @param  index 计数器索引(0 ~ SYS_TIMER_RECORD_MAX_INDEX-1)，越界则忽略
 */
	void dev_dwt_counter_start(uint8_t index);

	/**
 * @brief  打点：记录从start到此刻的持续周期数
 * @param  index 计数器索引(0 ~ SYS_TIMER_RECORD_MAX_INDEX-1)，越界则忽略
 */
	void dev_dwt_counter_stop(uint8_t index);

#define DEV_DWT_IRQ_START(index) dev_dwt_counter_start(index)
#define DEV_DWT_IRQ_STOP(index)  dev_dwt_counter_stop(index)
#define DEV_DWT_MODULE_START(index) dev_dwt_counter_start(index)
#define DEV_DWT_MODULE_STOP(index)  dev_dwt_counter_stop(index)
#else
#define DEV_DWT_IRQ_START(index) ((void)0)
#define DEV_DWT_IRQ_STOP(index)  ((void)0)
#define DEV_DWT_MODULE_START(index) ((void)0)
#define DEV_DWT_MODULE_STOP(index)  ((void)0)
#endif

#if JM_DEBUG_DWT_TIMING
#define DEV_DWT_PROFILE_START(index) DEV_DWT_MODULE_START(index)
#define DEV_DWT_PROFILE_STOP(index)  DEV_DWT_MODULE_STOP(index)
#else
#define DEV_DWT_PROFILE_START(index) ((void)0)
#define DEV_DWT_PROFILE_STOP(index)  ((void)0)
#endif

#if JM_DWT_PROBE_MODE == JM_DWT_PROBE_TOTAL
	/* 两次计数在控制段边界读取，扣除空读开销和保存结果在区间外完成。 */
	void dev_dwt_counter_record_irq(uint32_t start, uint32_t end);
#endif

#if JM_DEBUG_DWT_ISR_TRACE
	void dev_dwt_isr_trace_begin(void);
	void dev_dwt_isr_trace_end(uint8_t beat, uint8_t state, uint8_t ref_type);
	void dev_dwt_isr_trace_export(float debug[JM_DBG_CH]);
#endif

	/**
 * @brief  获取指定索引的持续时间
 * @param  index 计数器索引(0 ~ SYS_TIMER_RECORD_MAX_INDEX-1)
 * @return 持续时间(单位: 微秒)，索引越界返回0
 */
	float dev_dwt_counter_get_duration_us(uint8_t index);

	/**
 * @brief  微秒级阻塞延时
 * @param  us 延时时长(单位: 微秒)
 */
	void dev_dwt_counter_blocking_delay_us(uint32_t us);

	/**
 * @brief  毫秒级阻塞延时
 * @param  ms 延时时长(单位: 毫秒)
 */
	void dev_dwt_counter_blocking_delay_ms(uint32_t ms);

#ifdef __cplusplus
}
#endif

#endif /* _DEV_DWT_COUNTER_H_ */
