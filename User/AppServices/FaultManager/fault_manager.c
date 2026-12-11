/**
 * @file        fault_manager.c
 * @brief       故障管理器实现：记录/仲裁/级别动作/历史/兼容映射
 *
 * @author      Dalin (dalinyy@163.com)
 * @version     1.0
 * @date        2026-09-03
 *
 * @copyright   Copyright (c) 2026 RuidiculousTech.co, Ltd. All rights reserved.
 *
 * @par 修改日志:
 * | 日期       | 版本 | 作者  | 修改内容   |
 * |------------|------|-------|------------|
 * | 2026-09-03 | 1.0  | Dalin | 初始创建   |
 *
 * @note        本文件遵循《嵌入式C代码规范V1.0》开发
 *
 * @details 数据流: detect(fast/slow) -> report(记录+历史) -> eval(仲裁+动作)。
 *          动作执行依赖 attach 的 system_state(切 FAULT 态), 与原 fault_check
 *          在 ISR 内调 top_fsm_switch 的上下文一致, 无新增约束。
 */

#include "fault_manager.h"
#include "system_state.h"
#include "runtime_param.h"
#include "main.h" /* RCC 复位标志读取 */
#include <math.h>
#include <string.h>

fault_mgr_t g_fault_mgr; /* 单例(工程无多电机故障管理需求) */

/* 配置默认值(与 protect_comm 旧默认对齐; FaultParam 块加载后覆盖) */
static const fault_cfg_t s_cfg_default = {
	.ov_mid_v = 56.0f,
	.uv_mid_v = 17.0f,
	.ibus_over_A = 30.0f,
	.ibus_cont_A = 15.0f,
	.ibus_cont_time_s = 10.0f,
	.temp_fet_over_d = 85.0f,
	.temp_motor_over_d = 120.0f,
	.temp_motor_hot_d = 90.0f,
	.temp_under_d = -20.0f,
	.temp_warn_offset_d = 10.0f,
	.stall_vel = 0.5f,
	.stall_current_A = 15.0f,
	.stall_time_s = 2.0f,
	.follow_err_rad = 0.5f,
	.pos_jump_deg = 10.0f,
	.enc_err_frames = 10u,
	.soft_limit_min_rad = -100.0f,
	.soft_limit_max_rad = 100.0f,
	.soft_limit_warn_deg = 5.0f,
	.derate_mid = 0.7f,
	.derate_severe = 0.5f,
	.vbus_invalid_ms = 200u,
	.enable_mask = {0xFFFFFFFFFFFFFFFFULL, 0xFFFFFFFFFFFFFFFFULL, 0xFFFFFFFFFFFFFFFFULL},
	/* 各级别按故障码表执行动作 */
	.action_policy = {0u, 0u, 0u},
};

/* 新故障码 -> 旧 SYSTEM_FAULT_* 位映射(低13位兼容旧上位机) */
typedef struct
{
	uint16_t code;
	uint32_t bit;
} fault_compat_map_t;

static const fault_compat_map_t s_compat_map[] = {
	{FAULT_I_OVER_PEAK, SYSTEM_FAULT_OVER_CURRENT},
	{FAULT_VBUS_OVER, SYSTEM_FAULT_OVER_VOLTAGE},
	{FAULT_VBUS_UNDER, SYSTEM_FAULT_UNDER_VOLTAGE},
	{FAULT_MOTOR_OVER_SPEED, SYSTEM_FAULT_OVER_SPEED},
	{FAULT_ALGO_DIVERGE, SYSTEM_FAULT_NUMERIC},
	{FAULT_GATE_NFAULT, SYSTEM_FAULT_GATE_DRIVER},
};
#define COMPAT_MAP_COUNT (sizeof(s_compat_map) / sizeof(s_compat_map[0]))

/* ------------------------------------------------------------------ */
/*  内部工具                                                           */
/* ------------------------------------------------------------------ */

/** @brief 仅电流环三个不可自动恢复的兜底停机事件使用独立记录位。 */
static uint8_t fm_drive_stop_bit(uint16_t code)
{
	switch (code)
	{
		case FAULT_I_OVER_PEAK: return 1u;
		case FAULT_MOTOR_OVER_SPEED: return 2u;
		case FAULT_ALGO_DIVERGE: return 4u;
		default: return 0u;
	}
}

/** @brief 历史环形缓冲更新: 同码最近 8 条内命中则刷新, 否则写新条(循环覆盖) */
static void fm_hist_update(fault_mgr_t *fm, uint16_t code, const fault_rec_t *rec, float value)
{
	fault_hist_t *h = NULL;

	for (uint16_t k = 0u; k < fm->hist_count && k < 8u; k++)
	{
		uint16_t j = (uint16_t)((fm->hist_head + FAULT_HISTORY_DEPTH - 1u - k) % FAULT_HISTORY_DEPTH);
		if (fm->hist[j].code == code)
		{
			h = &fm->hist[j];
			break;
		}
	}
	if (h == NULL)
	{
		h = &fm->hist[fm->hist_head];
		h->code = code;
		h->first_ms = rec->first_ms;
		h->first_value = rec->first_value;
		fm->hist_head = (uint16_t)((fm->hist_head + 1u) % FAULT_HISTORY_DEPTH);
		if (fm->hist_count < FAULT_HISTORY_DEPTH)
			fm->hist_count++;
	}
	h->count = rec->count;
	h->value = value;
	h->last_ms = fm->uptime_ms;
}

/** @brief 触发/维持一条故障(短临界区写记录+历史; idx 由调用方保证有效) */
static void fm_set_active_core(fault_mgr_t *fm, uint8_t idx, float value)
{
	fault_rec_t *rec = &fm->rec[idx];
	uint32_t primask;

	primask = __get_PRIMASK();
	__disable_irq();
	if (rec->status != FAULT_STATUS_ACTIVE)
	{
		/* 首次触发: 记录激活 + 统计 */
		rec->status = FAULT_STATUS_ACTIVE;
		rec->first_ms = fm->uptime_ms;
		rec->first_value = value;
		rec->count = 1u;
		if (fm->fault_count != 0xFFFFu)
			fm->fault_count++;
		fm->last_fault_code = (uint8_t)(idx & 0xFFu); /* 最近一次新故障位(旧语义) */
	}
	else
	{
		rec->count++;
	}
	rec->last_ms = fm->uptime_ms;
	rec->value = value;
	fm_hist_update(fm, fault_meta_table[idx].code, rec, value);
	fm->dirty = 1u;
	__set_PRIMASK(primask);
}

/**
 * @brief 条件消失处理: 非停机动作自动清除, 停机类保持锁存(需 CLEAR_FAULT)
 * 判定依据级别策略覆盖后的有效动作(与 fm_eval 一致):
 * 故障级/异常级被 action_policy 覆盖为仅记录时, 条件消失即自动清除
 */
static void fm_set_inactive_core(fault_mgr_t *fm, uint8_t idx)
{
	const fault_meta_t *meta = &fault_meta_table[idx];
	fault_rec_t *rec = &fm->rec[idx];
	uint8_t lv, act;
	uint32_t primask = __get_PRIMASK();

	__disable_irq();
	fm->hysteresis_active[idx / 32u] &= ~(1u << (idx % 32u));
	/* PWM已经因该事件被撤销，条件消失或调试LOG策略不能抹掉停机原因。 */
	if (rec->status == FAULT_STATUS_ACTIVE &&
	    (fm->drive_stop_mask & fm_drive_stop_bit(meta->code)) == 0u)
	{
		fm->dirty = 1u;
		lv = (uint8_t)FAULT_META_LEVEL(meta);
		act = fm->cfg.action_policy[lv - 1u];
		if (act == 0u)
			act = (uint8_t)FAULT_META_ACTION(meta);

		if (act != FAULT_ACTION_STOP_POWER && act != FAULT_ACTION_STOP_BRAKE &&
			act != FAULT_ACTION_STOP_IDLE && act != FAULT_ACTION_STOP_RAMP)
			rec->status = FAULT_STATUS_CLEARED;
	}
	__set_PRIMASK(primask);
}

/** @brief code 版入口(冷路径: 慢速检测/外部上报), 二分查索引后走 idx 核心 */
static void fm_set_active(fault_mgr_t *fm, uint16_t code, float value)
{
	int16_t idx = fault_code_to_index(code);

	if (idx < 0 || idx >= FAULT_CODE_COUNT)
		return; /* 未定义码或越界: 忽略(防御性检查) */
	/* 常规检测/外部事件遵守使能掩码；已执行的强制停机走专用记录入口。 */
	if (!fault_mgr_is_enabled_idx((uint8_t)idx))
		return;
	fm_set_active_core(fm, (uint8_t)idx, value);
}

/** @brief 按故障码解除触发条件，锁存状态仍由统一规则处理。 */
static void fm_set_inactive(fault_mgr_t *fm, uint16_t code)
{
	int16_t idx = fault_code_to_index(code);

	if (idx < 0 || idx >= FAULT_CODE_COUNT)
		return;
	fm_set_inactive_core(fm, (uint8_t)idx);
}

/**
 * @brief 仲裁+动作执行: 遍历活动记录重算 top/derate/mask, 执行级别动作
 * 快速路径: 无活动故障且无记录变化时直接返回(空闲态 10kHz 零遍历开销)
 */
static void fm_eval(fault_mgr_t *fm)
{
	uint32_t compat = 0u, warn = 0u, latched = 0u, level = 0u;
	uint16_t top = 0u;
	uint16_t cnt = 0u;
	float derate = 1.0f;
	uint8_t clamp = 0u, deny = 0u, ramp_stop = 0u, other_critical = 0u;

	if (fm->active_cnt == 0u && fm->dirty == 0u)
		return; /* 空闲快速路径: 状态已是清零, 无需重算 */

	for (int i = 0; i < FAULT_CODE_COUNT; i++)
	{
		const fault_meta_t *meta = &fault_meta_table[i];
		const fault_rec_t *rec = &fm->rec[i];
		uint8_t lv, action;

		if (rec->status != FAULT_STATUS_ACTIVE)
			continue;
		/* 预留码(硬件缺失)不会有人触发, 防御性跳过 */
		if (FAULT_META_PHASE(meta) == FAULT_PHASE_RESERVED)
			continue;

		lv = (uint8_t)FAULT_META_LEVEL(meta);
		cnt++;
		if (top == 0u || fault_is_higher_priority(meta->code, top))
			top = meta->code;
		level |= (1u << (lv - 1u));

		/* 策略覆盖: 1=全部停机(保守) 2=仅记录(调试) */
		action = fm->cfg.action_policy[lv - 1u];
		if (action == 0u)
			action = (uint8_t)FAULT_META_ACTION(meta);
		/* 电流环已执行停机，仲裁必须与实际动作一致并保持原因锁存。 */
		if ((fm->drive_stop_mask & fm_drive_stop_bit(meta->code)) != 0u)
			action = FAULT_ACTION_STOP_POWER;
		if (lv == FAULT_LEVEL_CRITICAL && action != FAULT_ACTION_STOP_RAMP)
			other_critical = 1u;

		switch (action)
		{
		case FAULT_ACTION_STOP_RAMP:
			/* 控制中断中的 fault_check 启动 STOP 渐变，其他立即停机故障可抢占 */
			latched |= (1u << (lv - 1u));
			ramp_stop = 1u;
			break;
		case FAULT_ACTION_STOP_POWER:
		case FAULT_ACTION_STOP_BRAKE:
		case FAULT_ACTION_STOP_IDLE:
			latched |= (1u << (lv - 1u));
			/* 停机故障交由状态机执行(fault_check 调用点在 ISR,
			 * top_fsm_switch 在该上下文本就安全) */
			if (fm->sys != NULL)
			{
				fm->sys->motor.ref.ctrl_type = REF_CTRL_IDLE;
				top_fsm_switch(fm->sys, TOP_FSM_FAULT);
			}
			break;
		case FAULT_ACTION_DERATE:
		{
			float f = (FAULT_META_DERATE(meta) == 1u) ? fm->cfg.derate_mid : fm->cfg.derate_severe;
			if (f < derate)
				derate = f;
			break;
		}
		case FAULT_ACTION_CLAMP_POS:
			clamp = 1u;
			break;
		case FAULT_ACTION_DENY:
			deny = 1u;
			break;
		default: /* LOG/RECAL/RESET: 仅记录 */
			break;
		}

		/* 兼容掩码: 旧6故障映射低位, 其余故障级 index&15 置 bit16-31 */
		if (lv == FAULT_LEVEL_CRITICAL)
		{
			uint32_t bit = 0u;
			for (uint32_t k = 0u; k < COMPAT_MAP_COUNT; k++)
			{
				if (s_compat_map[k].code == meta->code)
				{
					bit = s_compat_map[k].bit;
					break;
				}
			}
			if (bit == 0u)
				bit = 0x10000u << ((uint32_t)i & 0x0Fu);
			compat |= bit;
		}
		else if (lv == FAULT_LEVEL_EXCEPTION)
			warn |= (1u << ((uint32_t)i & 0x0Fu));
		else
			warn |= 0x10000u << ((uint32_t)i & 0x0Fu);
	}

	fm->top_fault = top;
	fm->active_cnt = cnt;
	fm->level_active = level;
	fm->derate = derate;
	fm->clamp_active = clamp;
	fm->deny_enable = deny;
	fm->ramp_stop_active = (ramp_stop != 0u && other_critical == 0u) ? 1u : 0u;
	fm->compat_mask = compat;
	fm->warn_mask = warn;
	/* 锁存语义由记录 status 承载(CLEARED 前 FAULT 态不离开),
	 * 此字段仅作"存在停机类活动故障"标志供 sync 派生 */
	fm->fault_latched = latched;
	fm->dirty = 0u;
}

/* ------------------------------------------------------------------ */
/*  对外接口                                                           */
/* ------------------------------------------------------------------ */

/** @brief 初始化故障管理器 */
void fault_mgr_init(void)
{
	/* 编译期断言：确保 fault_meta_table 大小与 FAULT_CODE_COUNT 匹配
	 * 使用数组大小技巧实现编译期检查（兼容C99） */
	typedef char static_assert_fault_meta_table_size[
		(sizeof(fault_meta_table) / sizeof(fault_meta_table[0]) == FAULT_CODE_COUNT) ? 1 : -1];

	/* 保留 attach 的状态机绑定(system_state_init 先于本函数执行) */
	struct system_state_s *sys = g_fault_mgr.sys;
	memset(&g_fault_mgr, 0, sizeof(g_fault_mgr));
	g_fault_mgr.cfg = s_cfg_default;
	g_fault_mgr.derate = 1.0f;
	g_fault_mgr.sys = sys;
	if (sys != NULL)
		fault_detect_fast_init_cycles(&g_fault_mgr, ((system_state_t *)sys)->motor.dt);

	/* 看门狗复位补录(0x8101): IWDG 复位后 RAM 历史已清空,
	 * 借 RCC 标志在 init 留痕, first_ms=0 表示复位前发生 */
	if (__HAL_RCC_GET_FLAG(RCC_FLAG_IWDGRST) != RESET)
	{
		g_fault_mgr.uptime_ms = 0u;
		fm_set_active(&g_fault_mgr, FAULT_WDT_RESET, 0.0f);
	}
	__HAL_RCC_CLEAR_RESET_FLAGS();
}

/** @brief 绑定系统状态机(动作执行需切换 FAULT 态) */
void fault_mgr_attach(struct system_state_s *sys)
{
	g_fault_mgr.sys = sys;
	/* 消抖阈值按快检测采样周期换算(控制周期×FAULT_DET_FAST_DIV):
	 * 快检测错峰分频后计数器每采样周期递增一次, 阈值同步缩放保持响应时间 */
	if (sys != NULL)
		fault_detect_fast_init_cycles(&g_fault_mgr,
		                              sys->motor.dt * (float)FAULT_DET_FAST_DIV);
}

/** @brief 快速故障检测与仲裁(错峰分频, 1kHz @10kHz 电流环) */
void fault_mgr_poll_fast(void)
{
	fault_mgr_t *fm = &g_fault_mgr;

	fm->uptime_ms = usr.sys.info.uptime_ms;
	fault_detect_fast(fm);
	fm_eval(fm);
}

/** @brief 三相电流和超限检测与仲裁(10kHz ISR, 紧跟 cur_loop_run 采样之后) */
void fault_mgr_poll_phase_sum(uint8_t active, uint8_t valid_mask, uint8_t rejected, float sum_a)
{
	fault_mgr_t *fm = &g_fault_mgr;

	fm->uptime_ms = usr.sys.info.uptime_ms;
	fault_detect_phase_sum(fm, active, valid_mask, rejected, sum_a);
	fm_eval(fm);
}

/** @brief 慢速故障检测与仲裁(5ms 线程) */
void fault_mgr_poll_slow(void)
{
	fault_mgr_t *fm = &g_fault_mgr;

	fm->uptime_ms = usr.sys.info.uptime_ms;
	fault_detect_slow(fm);
	fm_eval(fm);
}

/** @brief 外部事件上报(任意上下文) */
void fault_mgr_report(uint16_t code, float value)
{
	fault_mgr_t *fm = &g_fault_mgr;

	fm->uptime_ms = usr.sys.info.uptime_ms;

	/* 检查故障是否使能，未使能则不上报 */
	if (!fault_mgr_is_enabled(code))
		return;

	fm_set_active(fm, code, value);
	fm_eval(fm);
}

/** @brief 解除已恢复的事件条件，并立即更新使能限制等仲裁结果。 */
void fault_mgr_resolve(uint16_t code)
{
	fm_set_inactive(&g_fault_mgr, code);
	fm_eval(&g_fault_mgr);
}

/** @brief 已执行的电流环强制停机必须留存记录，即使其常规检测被屏蔽。 */
void fault_mgr_report_drive_stop(uint16_t code, float value)
{
	fault_mgr_t *fm = &g_fault_mgr;
	uint8_t bit = fm_drive_stop_bit(code);
	int8_t idx;
	uint32_t primask;
	if (bit == 0u)
		return;
	idx = fault_code_to_index(code);
	if (idx < 0)
		return;
	primask = __get_PRIMASK();
	__disable_irq();
	fm->uptime_ms = usr.sys.info.uptime_ms;
	fm->drive_stop_mask |= bit;
	fm_set_active_core(fm, (uint8_t)idx, value);
	__set_PRIMASK(primask);
	fm_eval(fm);
}

/** @brief 清除故障/历史 */
void fault_mgr_clear(uint8_t flags)
{
	fault_mgr_t *fm = &g_fault_mgr;

	if ((flags & FAULT_CLEAR_LATCHED) != 0u)
	{
		uint32_t primask = __get_PRIMASK();
		__disable_irq();
		/* 停机类故障条件已消失的记录置 CLEARED; 仍活动的保留
		 * (状态机据此维持 FAULT 态, 与旧 fault_code!=0 拒绝清障语义一致) */
		for (int i = 0; i < FAULT_CODE_COUNT; i++)
		{
			fault_rec_t *rec = &fm->rec[i];
			if (rec->status != FAULT_STATUS_ACTIVE)
				continue;
			/* 回差区间内仍属于活动条件，清障不能导致提前恢复功率/解除锁存。 */
			if ((fm->hysteresis_active[i / 32u] & (1u << (i % 32u))) != 0u)
				continue;
			/* 欠压停机后需升到触发阈值 + 9.6V 以上才可清障。
			 * 同时读取最新反馈，防止检测节拍间的电压回落/无效值绕过回差。 */
			if (i == FAULT_IDX_VBUS_UNDER &&
				(fm->sys == NULL || fm->sys->motor.param == NULL ||
				 !isfinite(fm->sys->motor.fb.bus_voltage) ||
				 !(fm->sys->motor.fb.bus_voltage >
				   fm->sys->motor.param->protection_param.protect_under_voltage + FAULT_VBUS_UNDER_HYST_V)))
				continue;
			/* 绕组过热须冷却越过恢复线、NTC 健康且渐停完成后才允许清障。
			 * 反向比较同时拒绝 NaN，避免无效温度绕过保护。 */
			if (i == FAULT_IDX_MOTOR_OVER_TEMP &&
				(!(usr.motor_state[M1].thermal.temp_motor <
				   fm->cfg.temp_motor_over_d - FAULT_TEMP_HYST_D) ||
				 fm->ntc_motor_bad_cycles != 0u ||
				 (fm->sys != NULL && fm->sys->top_state == TOP_FSM_RUN)))
				continue;
			/* 温度采样仍无效时不能清除采样故障并短暂重新使能。 */
			if ((i == FAULT_IDX_FET_TEMP_SAMPLE && fm->ntc_fet_bad_cycles != 0u) ||
				(i == FAULT_IDX_MOTOR_TEMP_SAMPLE && fm->ntc_motor_bad_cycles != 0u))
				continue;
			/* 清障请求时条件是否仍存在由检测器下拍刷新,
			 * 此处先全部放行: 下拍仍触发的会重新 ACTIVE */
			rec->status = FAULT_STATUS_CLEARED;
		}
		fm->drive_stop_mask = 0u;
		fm->phase_sum_bucket = 0u;
		fm->dirty = 1u;
		__set_PRIMASK(primask);
		fm_eval(fm);
	}
	if ((flags & FAULT_CLEAR_HISTORY) != 0u)
	{
		uint32_t primask = __get_PRIMASK();
		__disable_irq();
		memset(fm->hist, 0, sizeof(fm->hist));
		fm->hist_head = 0u;
		fm->hist_count = 0u;
		__set_PRIMASK(primask);
	}
}

/** @brief 读取故障仲裁后的功率降额系数。 */
float fault_mgr_get_derate(void)
{
	return g_fault_mgr.derate;
}

/** @brief 读取当前最高优先级活动故障码。 */
uint16_t fault_mgr_get_top_fault(void)
{
	return g_fault_mgr.top_fault;
}

/** @brief 读取当前活动故障总数。 */
uint16_t fault_mgr_active_count(void)
{
	return g_fault_mgr.active_cnt;
}

/** @brief 读取各故障等级是否存在活动项的位掩码。 */
uint32_t fault_mgr_level_active(void)
{
	return g_fault_mgr.level_active;
}

/** @brief 读取兼容遥测的异常和警告位掩码。 */
uint32_t fault_mgr_get_warn_mask(void)
{
	return g_fault_mgr.warn_mask;
}

/** @brief 判断当前故障动作是否禁止电机使能。 */
uint8_t fault_mgr_deny_enable(void)
{
	return g_fault_mgr.deny_enable;
}

/** @brief 判断是否有要求渐变停机的活动故障。 */
uint8_t fault_mgr_ramp_stop_active(void)
{
	return g_fault_mgr.ramp_stop_active;
}

/** @brief 取得故障管理配置，供参数加载服务更新阈值。 */
fault_cfg_t *fault_mgr_get_cfg(void)
{
	return &g_fault_mgr.cfg;
}

/**
 * @brief 检查指定故障是否使能
 * @param code 故障码
 * @return 1=使能 0=禁用
 * @note  enable_mask[0/1/2] 按位粒度控制(64bit): bit=级别内序号, 由
 * fault_param_generate.py 生成时直接绑定进 fault_meta_table
 * (FAULT_META_LEVEL_BIT), 1=使能该故障 0=禁用; 未知故障默认使能
 */
uint8_t fault_mgr_is_enabled(uint16_t code)
{
	int16_t idx = fault_code_to_index(code);

	if (idx < 0 || idx >= FAULT_CODE_COUNT)
		return 1u; /* 未知故障默认使能 */
	return fault_mgr_is_enabled_idx((uint8_t)idx);
}

/** @brief O(1) 索引版: idx=FAULT_IDX_*(编译期绑定), 快检测热路径专用 */
uint8_t fault_mgr_is_enabled_idx(uint8_t idx)
{
	const fault_meta_t *meta = &fault_meta_table[idx];
	uint8_t level = FAULT_META_LEVEL(meta);

	if (level < FAULT_LEVEL_CRITICAL || level > FAULT_LEVEL_WARNING)
		return 1u; /* 未知级别默认使能 */

	/* 位粒度: 掩码对应位=1 启用该故障, =0 禁用 (bit 编译期绑定) */
	return (uint8_t)((g_fault_mgr.cfg.enable_mask[level - 1u] >> FAULT_META_LEVEL_BIT(meta)) & 1u);
}

/** @brief 加载三个等级的使能配置，并清除被整级禁用的记录。 */
void fault_mgr_set_enable_mask(const uint64_t mask[3])
{
	fault_mgr_t *fm = &g_fault_mgr;
	if (mask == NULL)
		return;

	uint32_t primask = __get_PRIMASK();
	__disable_irq();
	fm->cfg.enable_mask[0] = mask[0];
	fm->cfg.enable_mask[1] = mask[1];
	fm->cfg.enable_mask[2] = mask[2];
	for (int i = 0; i < FAULT_CODE_COUNT; i++)
	{
		uint8_t level = (uint8_t)FAULT_META_LEVEL(&fault_meta_table[i]);
		if (level >= FAULT_LEVEL_CRITICAL && level <= FAULT_LEVEL_WARNING &&
			mask[level - 1u] == 0u &&
			(fm->drive_stop_mask & fm_drive_stop_bit(fault_meta_table[i].code)) == 0u)
		{
			fm->rec[i].status = FAULT_STATUS_CLEARED;
			fm->hysteresis_active[i / 32u] &= ~(1u << (i % 32u));
		}
	}
	fm->dirty = 1u;
	__set_PRIMASK(primask);
	fm_eval(fm);
}

/** @brief 软限位钳制(CLAMP_POS 动作) */
void fault_mgr_clamp_pos(float *pos)
{
	fault_mgr_t *fm = &g_fault_mgr;

	if (pos == NULL)
		return;
	if (fm->clamp_active == 0u)
		return;
	if (*pos > fm->cfg.soft_limit_max_rad)
		*pos = fm->cfg.soft_limit_max_rad;
	else if (*pos < fm->cfg.soft_limit_min_rad)
		*pos = fm->cfg.soft_limit_min_rad;
}

/** @brief 活动故障记录查询(优先级序) */
const fault_rec_t *fault_mgr_get_active(uint8_t idx, uint16_t *code)
{
	fault_mgr_t *fm = &g_fault_mgr;
	uint16_t seen = 0u;

	if (idx >= fm->active_cnt)
		return NULL;

	/* 按优先级序(码表升序=优先级序)遍历活动记录 */
	for (int i = 0; i < FAULT_CODE_COUNT; i++)
	{
		if (fm->rec[i].status != FAULT_STATUS_ACTIVE ||
			FAULT_META_PHASE(&fault_meta_table[i]) == FAULT_PHASE_RESERVED)
			continue;
		if (seen == idx)
		{
			if (code != NULL)
				*code = fault_meta_table[i].code;
			return &fm->rec[i];
		}
		seen++;
	}
	return NULL;
}

/** @brief 历史记录查询(时间倒序) */
const fault_hist_t *fault_mgr_get_history(uint8_t idx)
{
	fault_mgr_t *fm = &g_fault_mgr;

	if (idx >= fm->hist_count)
		return NULL;
	/* 时间倒序: idx=0 为最新(写指针前一条) */
	uint16_t j = (uint16_t)((fm->hist_head + FAULT_HISTORY_DEPTH - 1u - idx) % FAULT_HISTORY_DEPTH);
	return &fm->hist[j];
}

/** @brief 读取环形故障历史中的有效记录数。 */
uint16_t fault_mgr_history_count(void)
{
	return g_fault_mgr.hist_count;
}

/** @brief 同步兼容字段到旧状态机结构(fault_check 每拍调用) */
void fault_mgr_sync_compat(struct system_state_s *sys)
{
	fault_mgr_t *fm = &g_fault_mgr;

	/* compat_mask 包含所有活动故障级；DENY 等非停机动作仍保留在故障
	 * 记录中，但不应令状态机进 FAULT。旧字段仅呈现停机类故障。 */
	uint32_t stop_mask = (fm->fault_latched != 0u) ? fm->compat_mask : 0u;
	sys->fault_code = stop_mask;
	sys->fault_latched = stop_mask;
	sys->fault_count = fm->fault_count;
	sys->last_fault_code = fm->last_fault_code;
}

/* ------------------------------------------------------------------ */
/*  检测器与记录联动: fm_set_active/fm_set_inactive 供 detect 调用      */
/*  (声明于此, 定义依赖 fault_mgr 单例; detect 文件 include 本头文件     */
/*   无法访问 static, 故导出内部接口)                                   */
/* ------------------------------------------------------------------ */
/** @brief 按故障码上报条件成立和触发值，更新记录与历史。 */
void fault_mgr_internal_set(uint16_t code, float value)
{
	fm_set_active(&g_fault_mgr, code, value);
}

/** @brief 按故障码上报条件消失，由记录规则决定是否解除锁存。 */
void fault_mgr_internal_clear(uint16_t code)
{
	fm_set_inactive(&g_fault_mgr, code);
}

/** @brief O(1) 热路径(10kHz 快检测): idx=FAULT_IDX_* 编译期绑定, 免二分查找 */
void fault_mgr_internal_set_idx(uint8_t idx, float value)
{
	fault_mgr_t *fm = &g_fault_mgr;

	if (idx >= FAULT_CODE_COUNT)
		return;
	if (!fault_mgr_is_enabled_idx(idx))
		return;
	fm_set_active_core(fm, idx, value);
}

/** @brief 按元数据索引上报故障条件消失，供检测器快速路径调用。 */
void fault_mgr_internal_clear_idx(uint8_t idx)
{
	if (idx >= FAULT_CODE_COUNT)
		return;
	fm_set_inactive_core(&g_fault_mgr, idx);
}

/** @brief 保持触发/恢复两条线之间的条件状态，停机锁存仍由记录核心处理。 */
void fault_mgr_internal_check_hysteresis_idx(uint8_t idx, bool triggered,
                                           bool recovered, float value)
{
	fault_mgr_t *fm = &g_fault_mgr;
	uint32_t primask;
	uint32_t bit;
	if (idx >= FAULT_CODE_COUNT)
		return;
	primask = __get_PRIMASK();
	__disable_irq();
	bit = 1u << (idx % 32u);
	if (!fault_mgr_is_enabled_idx(idx))
	{
		fm_set_inactive_core(fm, idx);
	}
	else
	{
		if (triggered)
			fm->hysteresis_active[idx / 32u] |= bit;
		else if (recovered)
			fm->hysteresis_active[idx / 32u] &= ~bit;

		if ((fm->hysteresis_active[idx / 32u] & bit) != 0u)
			fm_set_active_core(fm, idx, value);
		else
			fm_set_inactive_core(fm, idx);
	}
	__set_PRIMASK(primask);
}

