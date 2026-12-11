/**
 * @file        dev_motor_phase_current.h
 * @brief       电机三相相电流采样设备(ADC注入组, 与PWM同步触发)
 *
 * @author      Dalin (dalinyy@163.com)
 * @version     1.0
 * @date        2026-06-17
 *
 * @copyright   Copyright (c) 2026 RuidiculousTech.co, Ltd. All rights reserved.
 *
 * @par 修改日志:
 * | 日期       | 版本 | 作者   | 修改内容                                   |
 * |------------|------|--------|--------------------------------------------|
 * | 2026-06-16 | 1.0  | Dalin  | 初始创建                                   |
 * | 2026-06-17 | 1.1  | Dalin  | start按配置表推导(ADC,rank); 滤波状态对象化; 增加取值/标定接口 |
 *
 * @note        本文件遵循《嵌入式C代码规范V1.0》开发
 */
#include "dev_motor_phase_current.h"
#if defined(USE_DEV_PHASE_CURRENT)

#include "assert_report.h"
#include "dev_dwt_counter.h" /* 零位标定采样间隔等待 */
#include "current_sample_window.h"
#if defined(PHASE_CURRENT_RECONSTRUCT_EN) && PHASE_CURRENT_RECONSTRUCT_EN
#include "dev_half_bridge.h"
#include "drv_dwt_timer.h"
#include "adc.h"
#include "tim.h"
#endif

/* 一阶低通: y = alpha*x + (1-alpha)*y_prev */
#define PHASE_CURRENT_LPF(alpha, cur_val, prev_val) ((alpha) * (cur_val) + (1.0f - (alpha)) * (prev_val))

/**
 * @brief 依据配置表为每相推导(ADC,rank)并启动注入组
 * @note  同一ADC内按通道在 phase_current_list 中的出现次序递增rank,
 *        需与CubeMX注入序列顺序一致; 每个用到的ADC只启动一次。
 */
static int dev_phase_current_start(struct dev_adc_injected *pobj)
{
	assert_report(pobj != NULL);

	uint8_t rank_cnt[DRV_ADC_MAX] = {0}; /* 各ADC已分配的rank数 */
	bool adc_used[DRV_ADC_MAX] = {0};    /* 各ADC是否被相电流占用 */
	int status = DEV_EOK;

	/* step 1: 遍历配置表, 同一ADC内按出现次序分配rank1~rankN */
	for (int i = 0; i < ADCX_INX_INJECTED_MAX; i++)
	{
#if defined(DRV8301_TWO_PHASE_CURRENT)
		/* 2-shunt: 跳过合成相, 不为其分配注入序列rank(占位通道不参与ADC转换) */
		if (i == DRV8301_TWO_PHASE_SYNTH_PHASE)
			continue;
#endif
		adcNumber_e id = phase_current_list[i].id;
		assert_report(id > DRV_ADC_INIT && id < DRV_ADC_MAX);

		pobj->src[i].id = id;
		pobj->src[i].rank = (adc_injected_rank_e)(DRV_ADC_RANK1 + rank_cnt[id]);
		rank_cnt[id]++;
		adc_used[id] = true;
	}

	/* step 2: 每个被占用的ADC仅启动一次注入组 */
	for (adcNumber_e id = DRV_ADC_1; id < DRV_ADC_MAX; id++)
	{
		if (adc_used[id])
		{
			if (drv_adc_injected_start(id) != DEV_EOK)
			{
				status = DEV_ERROR;
			}
		}
	}
	return status;
}

/* 读取三相注入组原始ADC值到调用方缓冲，供中断采样与零位标定共用并避免共享字段竞态 */
static void dev_phase_current_read_raw(const struct dev_adc_injected *pobj, dev_current_i3axis_t *out)
{
	assert_report(pobj != NULL);
	assert_report(out != NULL);
#if defined(DRV8301_TWO_PHASE_CURRENT)
	/* 2-shunt: 仅读实测两相, 合成相由基尔霍夫定律计算(不读占位通道).
	 * DRV8301_TWO_PHASE_SYNTH_PHASE 指定合成相: 0=IA 1=IB 2=IC (预处理阶段枚举不可见, 用数值) */
#if (DRV8301_TWO_PHASE_SYNTH_PHASE == 0) /* IA 合成: 读 IB, IC */
	out->b = drv_adc_injected_get_value(pobj->src[ADCX_IB].id, pobj->src[ADCX_IB].rank);
	out->c = drv_adc_injected_get_value(pobj->src[ADCX_IC].id, pobj->src[ADCX_IC].rank);
	out->a = -(out->b + out->c);
#elif (DRV8301_TWO_PHASE_SYNTH_PHASE == 1) /* IB 合成: 读 IA, IC */
	out->a = drv_adc_injected_get_value(pobj->src[ADCX_IA].id, pobj->src[ADCX_IA].rank);
	out->c = drv_adc_injected_get_value(pobj->src[ADCX_IC].id, pobj->src[ADCX_IC].rank);
	out->b = -(out->a + out->c);
#elif (DRV8301_TWO_PHASE_SYNTH_PHASE == 2) /* IC 合成: 读 IA, IB */
	out->a = drv_adc_injected_get_value(pobj->src[ADCX_IA].id, pobj->src[ADCX_IA].rank);
	out->b = drv_adc_injected_get_value(pobj->src[ADCX_IB].id, pobj->src[ADCX_IB].rank);
	out->c = -(out->a + out->b);
#else
#error "DRV8301_TWO_PHASE_SYNTH_PHASE must be 0(IA), 1(IB) or 2(IC)"
#endif
#else
	/* 3-shunt: 三相全实测 (SFOC 等板) */
	out->a = drv_adc_injected_get_value(pobj->src[ADCX_IA].id, pobj->src[ADCX_IA].rank);
	out->b = drv_adc_injected_get_value(pobj->src[ADCX_IB].id, pobj->src[ADCX_IB].rank);
	out->c = drv_adc_injected_get_value(pobj->src[ADCX_IC].id, pobj->src[ADCX_IC].rank);
#endif
}

/* 读取三相注入组原始ADC值(按各相推导出的 id/rank) */
static void dev_phase_current_get_value(struct dev_adc_injected *pobj)
{
	assert_report(pobj != NULL);
	dev_phase_current_read_raw(pobj, &pobj->adc);
}

void dev_phase_current_capture_pwm_sample(dev_phase_current_t *pobj,
                                        const struct dev_half_bridge *bridge,
                                        uint8_t reconstruct)
{
#if defined(PHASE_CURRENT_RECONSTRUCT_EN) && PHASE_CURRENT_RECONSTRUCT_EN
	uint32_t tick_first, tick_last, arr, cnt, dir, elapsed, valley_first, valley_last;
	uint32_t required_max = 0u;
	uint8_t ranks[3];
	unsigned i;
	pobj->reconstruction_active = reconstruct;
	pobj->reconstructed_mask = 0u;
	pobj->phase_sum_rejected = 0u;
	pobj->next_pwm_phase_mask = 0u;
	pobj->pwm_sample_known = 0u;
	#if defined(JM_ENABLE_PHASE_CURRENT_CAPTURE) && JM_ENABLE_PHASE_CURRENT_CAPTURE
	pobj->capture_adc_read_tick = 0u;
	#endif
	pobj->valid_mask = 7u;
	/* 先读完整三相，随后取完成时间作为采样孔径终点的保守上界。 */
	dev_phase_current_get_value(pobj);
	pobj->captured_adc_ready = 1u;
	if (pobj->sample_count != UINT32_MAX) pobj->sample_count++;
	if (!reconstruct) return;
	pobj->valid_mask = 0u;
	pobj->minimum_duty = 0.5f;
	pobj->minimum_duty_phase[0] = 0.5f;
	pobj->minimum_duty_phase[1] = 0.5f;
	pobj->minimum_duty_phase[2] = 0.5f;
	tick_first = drv_dwt_timer_get_ticks();
	dir = TIM1->CR1 & TIM_CR1_DIR;
	cnt = TIM1->CNT;
	tick_last = drv_dwt_timer_get_ticks();
	arr = TIM1->ARR;
	if ((TIM1->CR1 & TIM_CR1_DIR) != dir || arr == 0u || cnt > arr ||
	    TIM1->PSC != 0u || TIM1->RCR != 0u || (TIM1->CR1 & TIM_CR1_UDIS) != 0u || bridge == NULL ||
	    SystemCoreClock != HAL_RCC_GetHCLKFreq() ||
	    HAL_RCC_GetPCLK2Freq() != HAL_RCC_GetHCLKFreq() ||
	    hadc1.Init.ClockPrescaler != ADC_CLOCK_SYNC_PCLK_DIV4 || hadc1.Init.Resolution != ADC_RESOLUTION_12B ||
	    (ADC1->JSQR & ADC_JSQR_JL) != 2u ||
	    ((ADC1->SMPR1 >> 6u) & 7u) != 2u ||
	    ((ADC1->SMPR1 >> 9u) & 7u) != 2u ||
	    ((ADC1->SMPR1 >> 12u) & 7u) != 2u ||
	    (DWT_CR & DWT_CR_CYCCNTENA) == 0u)
		return;
	/* V1: core=HCLK=TIM1，ADC=HCLK/4；25 ADC周期/rank=100 TIM ticks。
	 * DIR 下数的 CC4 触发在谷底前 CCR4 ticks；不支持的时基拒绝用于闭环。 */
	elapsed = dir ? (TIM1->CCR4 + 2u * arr - cnt) : (TIM1->CCR4 + cnt);
	if (elapsed >= 2u * arr) elapsed -= 2u * arr;
	#if defined(JM_ENABLE_PHASE_CURRENT_CAPTURE) && JM_ENABLE_PHASE_CURRENT_CAPTURE
	pobj->capture_adc_read_tick = (uint16_t)elapsed;
	#endif
	/* A normal 60us controller submits after the peak, so its preload loads at
	 * this valley. Preserve BOTH vectors instead of rejecting every late beat. */
	if (elapsed < 300u || elapsed >= arr ||
	    (uint32_t)(tick_first - bridge->ccr_update_tick) < elapsed + (tick_last - tick_first) ||
	    TIM1->CCR1 != bridge->ccr[0] || TIM1->CCR2 != bridge->ccr[1] ||
	    TIM1->CCR3 != bridge->ccr[2])
		return;
	valley_first = tick_first - elapsed + TIM1->CCR4;
	valley_last = tick_last - elapsed + TIM1->CCR4;
	/* The middle of the preceding descending half has the same active CCRs as
	 * just before the valley, with ample distance from the ambiguous UEV edge. */
	if (!pwm_preload_resolve(&bridge->preload_history, valley_first - arr / 2u,
		valley_last - arr / 2u, pobj->sampled_ccr) ||
	    !pwm_preload_resolve(&bridge->preload_history, tick_first, tick_last, pobj->sampled_ccr_after))
		return;
	for (i = 0u; i < 3u; ++i)
	{
		ranks[i] = (uint8_t)pobj->src[i].rank;
	}
	pobj->pwm_sample_known = 1u;
	pobj->valid_mask = current_sample_window_mask(pobj->sampled_ccr, pobj->sampled_ccr_after, ranks,
		(int32_t)TIM1->CCR4, (int32_t)elapsed - (int32_t)TIM1->CCR4,
		100, 50,
		(int32_t)((SystemCoreClock / 1000000u) * PHASE_CURRENT_SETTLE_NS / 1000u),
		(int32_t)((SystemCoreClock / 1000000u) * PHASE_CURRENT_EDGE_MARGIN_NS / 1000u),
		pobj->required_ccr);
	for (i = 0u; i < 3u; ++i)
	{
		uint32_t required = pobj->required_ccr[i];
		/* 加2个比较计数，覆盖float->CCR向下取整；各相按自身 Rank 独立限幅。 */
		pobj->minimum_duty_phase[i] = (float)(required + 2u) / (float)arr;
		if (required > required_max) required_max = required;
#if defined(PHASE_CURRENT_COMMON_WINDOW_EN) && PHASE_CURRENT_COMMON_WINDOW_EN
		/* 下一次谷底前可能沿用当前向量，也可能已装载上次提交的向量。
		 * 用两侧需求的较大值筛出两种向量都满足的相，覆盖不同提交时刻。 */
		if (pobj->sampled_ccr_after[i] >= required && bridge->ccr[i] >= required)
			pobj->next_pwm_phase_mask |= (uint8_t)(1u << i);
#endif
	}
	/* 保留三者最大值供兼容诊断(sample_diag[15])与快速边界判据使用。 */
	pobj->minimum_duty = (float)(required_max + 2u) / (float)arr;
#else
	(void)pobj; (void)bridge; (void)reconstruct;
#endif
}

/* 原始ADC值去偏置后转为采样电压(V) */
static void dev_phase_current_get_voltage(struct dev_adc_injected *pobj)
{
	const float lsb = PHASE_CURRENT_VREF / PHASE_CURRENT_RESOLUTION; /* 每LSB对应电压 */
	assert_report(pobj != NULL);
	pobj->voltage.a = (float)(pobj->adc.a - pobj->offset.a) * lsb;
	pobj->voltage.b = (float)(pobj->adc.b - pobj->offset.b) * lsb;
	pobj->voltage.c = (float)(pobj->adc.c - pobj->offset.c) * lsb;
}

/* 采样电压经增益与采样电阻转为相电流(A) */
static dev_current_f3axis_t dev_adc_get_current(struct dev_adc_injected *pobj)
{
	dev_current_f3axis_t current;
	float k = PHASE_CURRENT_POLARITY / (pobj->gain * pobj->shunt_resistor); /* V→A 换算系数(含极性) */

	assert_report(pobj != NULL);
	current.a = pobj->voltage.a * k;
	current.b = pobj->voltage.b * k;
	current.c = pobj->voltage.c * k;
	return current;
}

/* 设置三相零电流偏置(ADC计数) */
static void dev_phase_current_set_offset(struct dev_adc_injected *pobj, dev_current_i3axis_t offset)
{
	assert_report(pobj != NULL);
	pobj->offset = offset;
}

/* 多次采样取均值标定零位(须在电机不通电、相电流为0时调用)
 * 每次采样间隔≥1个PWM注入周期(PHASE_CURRENT_CALIB_INTERVAL_US):
 * JDR仅在注入转换完成时刷新, 若间隔小于PWM周期, 紧循环只重复读到同1~2次
 * 转换值, 均值无法消除采样噪声; ≥周期才能保证N次样本跨越N个独立转换 */
static void dev_phase_current_calibrate_offset(struct dev_adc_injected *pobj, uint16_t samples)
{
	int64_t sum_a = 0, sum_b = 0, sum_c = 0;

	assert_report(pobj != NULL);
	if (samples == 0)
	{
		return;
	}
	for (uint16_t i = 0; i < samples; i++)
	{
		dev_current_i3axis_t raw;
		/* 注入组中断此时已在运行，使用栈局部读出避免与 ISR 竞写 pobj->adc。 */
		dev_phase_current_read_raw(pobj, &raw);
		sum_a += raw.a;
		sum_b += raw.b;
		sum_c += raw.c;
		dev_dwt_counter_blocking_delay_us(PHASE_CURRENT_CALIB_INTERVAL_US);
	}
	pobj->offset.a = (int32_t)(sum_a / samples);
	pobj->offset.b = (int32_t)(sum_b / samples);
	pobj->offset.c = (int32_t)(sum_c / samples);
}

/* 取最新滤波三相电流 */
static dev_current_f3axis_t dev_phase_current_get_current(struct dev_adc_injected *pobj)
{
	assert_report(pobj != NULL);
	return pobj->current;
}

/* 电流采样流程: 读ADC→去偏置转电压→转电流→低通滤波(滤波状态保存在对象内) */
static void dev_phase_current_update(struct dev_adc_injected *pobj)
{
	assert_report(pobj != NULL);
	pobj->phase_sum_rejected = 0u;

	if (!pobj->captured_adc_ready)
	{
		if (pobj->reconstruction_active)
		{
			pobj->sample_usable = 0u;
			pobj->valid_mask = pobj->reconstructed_mask = 0u;
			if (pobj->invalid_count != UINT32_MAX) pobj->invalid_count++;
			return; /* 每次闭环更新必须有自己的冻结采样，禁止重复用上拍窗口。 */
		}
		dev_phase_current_get_value(pobj);
	}
	pobj->captured_adc_ready = 0u;
	dev_phase_current_get_voltage(pobj);
	dev_current_f3axis_t current = dev_adc_get_current(pobj);
	pobj->raw_current = current;
	pobj->reconstructed_mask = 0u;
	pobj->sample_usable = 1u;
	if (pobj->reconstruction_active)
	{
		float value[3] = {current.a, current.b, current.c};
		uint8_t valid = pobj->pwm_sample_known ? pobj->valid_mask : 0u;
		/* 到达ADC量程边界的实测相也不能参与两相重建。 */
		if (pobj->adc.a <= 0 || pobj->adc.a >= 4095) valid &= (uint8_t)~1u;
		if (pobj->adc.b <= 0 || pobj->adc.b >= 4095) valid &= (uint8_t)~2u;
		if (pobj->adc.c <= 0 || pobj->adc.c >= 4095) valid &= (uint8_t)~4u;
		pobj->valid_mask = valid;
#if defined(PHASE_CURRENT_SUM_LIMIT_A)
		/* 只有三相均有效时才检查电流和。和超限时无法确定是哪一相出错。 */
		if (valid == 7u)
		{
			float sum = current.a + current.b + current.c;
			pobj->phase_sum_rejected = sum < -PHASE_CURRENT_SUM_LIMIT_A || sum > PHASE_CURRENT_SUM_LIMIT_A;
		}
#endif
		pobj->sample_usable = !pobj->phase_sum_rejected &&
			current_sample_reconstruct(value, valid, &pobj->reconstructed_mask);
		if (!pobj->sample_usable)
		{
			if (pobj->invalid_count != UINT32_MAX) pobj->invalid_count++;
			return; /* 不污染滤波历史；调用方本拍禁止推进PI。 */
		}
		current.a = value[0]; current.b = value[1]; current.c = value[2];
		if (pobj->reconstructed_mask && pobj->reconstructed_count != UINT32_MAX)
			pobj->reconstructed_count++;
	}

	pobj->current.a = PHASE_CURRENT_LPF(pobj->lpf_alpha, current.a, pobj->prev_current.a);
	pobj->current.b = PHASE_CURRENT_LPF(pobj->lpf_alpha, current.b, pobj->prev_current.b);
	pobj->current.c = PHASE_CURRENT_LPF(pobj->lpf_alpha, current.c, pobj->prev_current.c);

	pobj->prev_current = pobj->current;
}

void dev_phase_current_init(struct dev_adc_injected *pobj, float gain, float shunt_resistor)
{
	assert_report(pobj != NULL);
	memset(pobj, 0, sizeof(*pobj));
	pobj->gain = gain;
	pobj->shunt_resistor = shunt_resistor;
	pobj->lpf_alpha = PHASE_CURRENT_LPF_ALPHA;
	pobj->sample_usable = 1u;
	pobj->valid_mask = 7u;

	pobj->offset = (dev_current_i3axis_t){0, 0, 0};
	pobj->current = (dev_current_f3axis_t){0.0f, 0.0f, 0.0f};
	pobj->prev_current = (dev_current_f3axis_t){0.0f, 0.0f, 0.0f};

	pobj->start = dev_phase_current_start;
	pobj->update = dev_phase_current_update;
	pobj->get_current = dev_phase_current_get_current;
	pobj->set_offset = dev_phase_current_set_offset;
	pobj->calibrate_offset = dev_phase_current_calibrate_offset;
}

#endif /* USE_DEV_PHASE_CURRENT */
