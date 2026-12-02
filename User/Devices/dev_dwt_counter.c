/**
 * @file        dev_dwt_counter.c
 * @brief       基于内核DWT周期计数器的耗时打点与阻塞延时
 *
 * @author      yangsl (yangsl@robot.com)
 * @version     1.1
 * @date        2026-06-9
 *
 * @copyright   Copyright (c) 2026 RuidiculousTech.co, Ltd. All rights reserved.
 *
 * @par 修改日志:
 * | 日期       | 版本 | 作者   | 修改内容                                   |
 * |------------|------|--------|--------------------------------------------|
 * | 2026-06-10 | 1.0  | yangsl | 初始创建                                   |
 * | 2026-06-11 | 1.1  | yangsl | 修复延时溢出/下溢，增加索引边界检查         |
 *
 * @note        本文件遵循《嵌入式C代码规范V1.0》开发
 */

#include "dev_dwt_counter.h"

/* 跨板兼容: 包含 HAL 头文件以访问 RCC 寄存器和 HAL_RCC_GetSysClockFreq */
#if defined(STM32F405xx)
#include "stm32f4xx_hal.h"
#elif defined(STM32G474xx) || defined(STM32G473xx)
#include "stm32g4xx_hal.h"
#endif

dwtTimer_t dwt_timer;

#if JM_DWT_PROBE_MODE == JM_DWT_PROBE_TOTAL
static uint8_t s_irq_empty_cycles;
static uint8_t s_irq_start_valid;
#endif

#if JM_DEBUG_DWT_ISR_TRACE
#include <string.h>

#define DWT_ISR_TRACE_ARMED 1u
#define DWT_ISR_TRACE_RECORDING 2u
#define DWT_ISR_TRACE_COMPLETE 3u
#define DWT_ISR_TRACE_TICK_LIMIT 0x7fffu
#define DWT_ISR_TRACE_TRUNCATED (1u << 12)
#define DWT_ISR_TRACE_REPEATED (1u << 13)
#define DWT_ISR_TRACE_TOTAL_ONLY (1u << 14)
#define DWT_ISR_TRACE_CALIBRATED (1u << 15)
#define DWT_ISR_TRACE_EMPTY_SHIFT 16u
#define DWT_ISR_TRACE_MAGIC 0x445754u

/* 通信线程请求一次采集，ISR 写完一个完整快照后交还通信线程。 */
static struct
{
	uint32_t spans[SYS_TIMER_RECORD_MAX_INDEX];
	uint32_t valid_mask;
	uint32_t origin;
	uint32_t period;
	uint32_t total;
	uint32_t metadata;
} s_trace;
static volatile uint8_t s_trace_status;
#if JM_DWT_PROBE_MODE == JM_DWT_PROBE_FULL
static struct
{
	uint8_t irq_empty_cycles;
	uint8_t module_empty_cycles;
	uint8_t nested_cycles;
} s_probe_cal;
#endif

void dev_dwt_isr_trace_begin(void)
{
	if (s_trace_status != DWT_ISR_TRACE_ARMED)
		return;
	s_trace.valid_mask = 0u;
	s_trace.metadata = 0u;
	s_trace_status = DWT_ISR_TRACE_RECORDING;
}

void dev_dwt_isr_trace_end(uint8_t beat, uint8_t state, uint8_t ref_type)
{
	if (s_trace_status != DWT_ISR_TRACE_RECORDING)
		return;
	s_trace.origin = dwt_timer.now_records[SYS_TIMER_RECORD_IRQ_TOTAL];
	s_trace.period = dwt_timer.duration_records[SYS_TIMER_RECORD_IRQ_CYCLE];
	s_trace.total = dwt_timer.duration_records[SYS_TIMER_RECORD_IRQ_TOTAL];
	s_trace.metadata |= ((uint32_t)beat & 15u) | (((uint32_t)state & 15u) << 4u) |
	                    (((uint32_t)ref_type & 15u) << 8u);
#if JM_DWT_PROBE_MODE == JM_DWT_PROBE_TOTAL
	s_trace.metadata |= DWT_ISR_TRACE_TOTAL_ONLY | ((uint32_t)s_irq_empty_cycles << DWT_ISR_TRACE_EMPTY_SHIFT);
#elif JM_DWT_PROBE_MODE == JM_DWT_PROBE_FULL
	if (s_probe_cal.nested_cycles != 0u)
		s_trace.metadata |= DWT_ISR_TRACE_CALIBRATED | ((uint32_t)s_probe_cal.irq_empty_cycles << DWT_ISR_TRACE_EMPTY_SHIFT);
#endif
	__DMB();
	s_trace_status = DWT_ISR_TRACE_COMPLETE;
}

#if JM_DWT_PROBE_MODE == JM_DWT_PROBE_FULL
static void dwt_isr_trace_record(uint8_t slot, uint32_t start, uint32_t end)
{
	uint32_t origin = dwt_timer.now_records[SYS_TIMER_RECORD_IRQ_TOTAL];
	start -= origin;
	end -= origin;
	if (start > end || end > DWT_ISR_TRACE_TICK_LIMIT)
	{
		s_trace.metadata |= DWT_ISR_TRACE_TRUNCATED;
		return;
	}
	uint32_t bit = 1u << slot;
	if (s_trace.valid_mask & bit)
		s_trace.metadata |= DWT_ISR_TRACE_REPEATED;
	s_trace.spans[slot] = (start << 15u) | end;
	s_trace.valid_mask |= bit;
}

/* 启动控制中断前标定。嵌套打点走实际记录路径，采集区间仍保存原始计数。 */
static void dwt_isr_calibrate_probes(void)
{
	const uint8_t slot = SYS_TIMER_RECORD_ENC_UPDATE;
	uint32_t min_irq = UINT32_MAX;
	uint32_t min_module = UINT32_MAX;
	uint32_t min_with_module = UINT32_MAX;
	memset(&s_probe_cal, 0, sizeof(s_probe_cal));
	s_trace_status = DWT_ISR_TRACE_RECORDING;
	for (uint8_t i = 0u; i < 16u; ++i)
	{
		dev_dwt_counter_start(SYS_TIMER_RECORD_IRQ_TOTAL);
		dev_dwt_counter_stop(SYS_TIMER_RECORD_IRQ_TOTAL);
		const uint32_t irq = dwt_timer.duration_records[SYS_TIMER_RECORD_IRQ_TOTAL];

		s_trace.valid_mask = 0u;
		dev_dwt_counter_start(SYS_TIMER_RECORD_IRQ_TOTAL);
		dev_dwt_counter_start(slot);
		dev_dwt_counter_stop(slot);
		dev_dwt_counter_stop(SYS_TIMER_RECORD_IRQ_TOTAL);
		const uint32_t with_module = dwt_timer.duration_records[SYS_TIMER_RECORD_IRQ_TOTAL];
		const uint32_t module = dwt_timer.duration_records[slot];

		if (irq < min_irq)
			min_irq = irq;
		if (module < min_module)
			min_module = module;
		if (with_module < min_with_module)
			min_with_module = with_module;
	}
	s_trace_status = 0u;
	dwt_timer.now_records[SYS_TIMER_RECORD_IRQ_TOTAL] = 0u;
	dwt_timer.now_records[slot] = 0u;
	dwt_timer.duration_records[SYS_TIMER_RECORD_IRQ_TOTAL] = 0u;
	dwt_timer.duration_records[slot] = 0u;
	dwt_timer.duration_us[SYS_TIMER_RECORD_IRQ_TOTAL] = 0.0f;
	dwt_timer.duration_us[slot] = 0.0f;

	if (min_irq == 0u || min_irq > UINT8_MAX || min_module == 0u || min_with_module <= min_irq)
		return;
	const uint32_t nested = min_with_module - min_irq;
	if (nested >= min_module && nested <= UINT8_MAX)
	{
		s_probe_cal.irq_empty_cycles = (uint8_t)min_irq;
		s_probe_cal.module_empty_cycles = (uint8_t)min_module;
		s_probe_cal.nested_cycles = (uint8_t)nested;
	}
}
#endif

void dev_dwt_isr_trace_export(float debug[JM_DBG_CH])
{
	if (s_trace_status == DWT_ISR_TRACE_COMPLETE)
	{
		__DMB();
		debug[0] = dwt_timer.ticks_to_us * (float)s_trace.period;
		debug[1] = dwt_timer.ticks_to_us * (float)s_trace.total;
		for (uint8_t slot = 2u; slot < SYS_TIMER_RECORD_MAX_INDEX; ++slot)
		{
			/* 两个 15 位计数用正规正 f32 的位型传输，0 表示本拍未打点。 */
			uint32_t bits = (s_trace.valid_mask & (1u << slot)) ? s_trace.spans[slot] + 0x00800000u : 0u;
			memcpy(&debug[slot], &bits, sizeof(bits));
		}
		debug[25] = (float)dwt_timer.sys_freq_hz;
		debug[26] = (float)s_trace.metadata;
		uint32_t origin_low = s_trace.origin & 0xffffu;
		uint32_t origin_high = s_trace.origin >> 16u;
#if JM_DWT_PROBE_MODE == JM_DWT_PROBE_FULL
		/* 低 16 位仍是起始计数。高 8 位记录模块空探针、完整嵌套探针对开销。 */
		origin_low |= (uint32_t)s_probe_cal.module_empty_cycles << 16u;
		origin_high |= (uint32_t)s_probe_cal.nested_cycles << 16u;
#endif
		debug[27] = (float)origin_low;
		debug[28] = (float)origin_high;
		debug[29] = (float)s_trace.period;
		debug[30] = (float)s_trace.total;
		debug[31] = (float)DWT_ISR_TRACE_MAGIC;
	}
	else if (s_trace_status != 0u)
	{
		return;
	}
	__DMB();
	s_trace_status = DWT_ISR_TRACE_ARMED;
}
#endif

/**
 * @brief  初始化DWT计数器
 */
void dev_dwt_counter_init(void)
{
	drv_dwt_timer_init();

	dwt_timer.sys_freq_hz = HAL_RCC_GetSysClockFreq();
	dwt_timer.ticks_to_us = 1000000.0f / (float)dwt_timer.sys_freq_hz;
#if JM_DWT_PROBE_MODE == JM_DWT_PROBE_TOTAL
	/* 取最短空读区间，避免把初始化时偶发的额外等待扣进控制段。 */
	uint32_t min_ticks = UINT8_MAX;
	for (uint8_t i = 0u; i < 8u; ++i)
	{
		const uint32_t first = drv_dwt_timer_get_ticks();
		const uint32_t ticks = drv_dwt_timer_get_ticks() - first;
		if (ticks < min_ticks)
			min_ticks = ticks;
	}
	s_irq_empty_cycles = (uint8_t)min_ticks;
	s_irq_start_valid = 0u;
#elif JM_DEBUG_DWT_ISR_TRACE && JM_DWT_PROBE_MODE == JM_DWT_PROBE_FULL
	dwt_isr_calibrate_probes();
#endif
}

#if JM_DWT_PROBE_MODE == JM_DWT_PROBE_FULL
/* 让启动标定与 ISR 使用相同的函数调用路径。 */
#if JM_DEBUG_DWT_ISR_TRACE
__attribute__((noinline))
#endif
void dev_dwt_counter_start(uint8_t index)
{
	if (index >= SYS_TIMER_RECORD_MAX_INDEX)
		return;

	dwt_timer.now_records[index] = drv_dwt_timer_get_ticks();
}

#if JM_DEBUG_DWT_ISR_TRACE
__attribute__((noinline))
#endif
void dev_dwt_counter_stop(uint8_t index)
{
	if (index >= SYS_TIMER_RECORD_MAX_INDEX)
		return;

	/* 无符号回环减法天然正确处理CYCCNT溢出 */
	uint32_t end = drv_dwt_timer_get_ticks();
	uint32_t start = dwt_timer.now_records[index];
	dwt_timer.duration_records[index] = end - start;
	dwt_timer.duration_us[index] = dwt_timer.ticks_to_us * (float)dwt_timer.duration_records[index];
#if JM_DEBUG_DWT_ISR_TRACE
	if (s_trace_status == DWT_ISR_TRACE_RECORDING && index > SYS_TIMER_RECORD_IRQ_TOTAL)
		dwt_isr_trace_record(index, start, end);
#endif
}
#endif

#if JM_DWT_PROBE_MODE == JM_DWT_PROBE_TOTAL
void dev_dwt_counter_record_irq(uint32_t start, uint32_t end)
{
	const uint32_t ticks = end - start;
	const uint32_t period = s_irq_start_valid ? start - dwt_timer.now_records[SYS_TIMER_RECORD_IRQ_TOTAL] : 0u;
	const uint32_t total = ticks > s_irq_empty_cycles ? ticks - s_irq_empty_cycles : 0u;
	dwt_timer.now_records[SYS_TIMER_RECORD_IRQ_TOTAL] = start;
	dwt_timer.duration_records[SYS_TIMER_RECORD_IRQ_CYCLE] = period;
	dwt_timer.duration_records[SYS_TIMER_RECORD_IRQ_TOTAL] = total;
	s_irq_start_valid = 1u;
#if !JM_DEBUG_DWT_ISR_TRACE
	dwt_timer.duration_us[SYS_TIMER_RECORD_IRQ_CYCLE] = dwt_timer.ticks_to_us * (float)period;
	dwt_timer.duration_us[SYS_TIMER_RECORD_IRQ_TOTAL] = dwt_timer.ticks_to_us * (float)total;
#endif
}
#endif

/**
 * @brief  获取DWT计数器持续时间
 * @param  index 计数器索引 (范围: 0 ~ SYS_TIMER_RECORD_MAX_INDEX-1)
 * @return 持续时间 (单位: 微秒)，索引越界返回0
 */
float dev_dwt_counter_get_duration_us(uint8_t index)
{
	if (index >= SYS_TIMER_RECORD_MAX_INDEX)
		return 0.0f;

	return dwt_timer.ticks_to_us * (float)dwt_timer.duration_records[index];
}

/**
 * @brief  微秒级阻塞延时
 * @param  us 延时时长 (单位: 微秒)
 * @note   用64位计算目标周期数，避免 us * freq 在32位下溢出；
 *         经过的周期数用无符号回环减法判断，天然处理CYCCNT溢出。
 */
void dev_dwt_counter_blocking_delay_us(uint32_t us)
{
	if (us == 0u)
		return;

	uint32_t start = drv_dwt_timer_get_ticks();
	uint32_t wait = (uint32_t)(((uint64_t)us * dwt_timer.sys_freq_hz) / 1000000u);

	while ((drv_dwt_timer_get_ticks() - start) < wait)
	{
	}
}

/**
 * @brief  毫秒级阻塞延时
 * @param  ms 延时时长 (单位: 毫秒)
 * @note   按毫秒分段延时，单次目标周期数始终落在32位范围内，避免溢出。
 */
void dev_dwt_counter_blocking_delay_ms(uint32_t ms)
{
	while (ms-- > 0u)
	{
		dev_dwt_counter_blocking_delay_us(1000u);
	}
}
