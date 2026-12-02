/**
 * @file        jm_host_commun.c
 * @brief       关节电机上位机通信(承载 joint_proto 协议)接入层实现
 *
 * @author      Dalin (dalinyy@163.com)
 * @version     1.0
 * @date        2026-06-24
 *
 * @copyright   Copyright (c) 2026 Robot Tech.co, Ltd. All rights reserved.
 *
 * @note        本文件遵循《嵌入式C代码规范V1.0》开发
 * @note        遥控模式(周期无应答上报):
 *              - 上位机用 SET_TELEMETRY(0xCB)=enable+mask+period 配置开关/种类/周期;
 *                ops 记录后, 本模块每拍读 jm_app_telemetry_enabled() 决定是否上报。
 *              - 使能时按 mask 变长打包 TELEMETRY(0xCA): 帧体 = mask(u16) + 按位序拼接
 *                所选数据组, 位序严格对齐 jm_telemetry_bit_e 与上位机 parse_telemetry。
 *              - 数据帧不要求上位机逐帧应答; 仅 0xCB 开关回单次 ACK 供上位机确认。
 */
#include "jm_host_commun.h"

/* ---- 公共头文件(UART/CAN 共用遥测打包) ---- */
#include "runtime_param.h" /* JM_DBG_CH, jm_dbg[] */
#include "thread_config.h" /* THREAD_DELAY_COMMUN */
#include "jm_proto_ops.h"  /* 共享协议操作与命令定义 */
#include "motor_observer.h"
#include "motor_loop.h"    /* motor_loop_get: 调试通道观测 sys.motor 内部量 */
#include "main.h" /* HAL_GetTick: cyclic telemetry age on either transport */
#if JM_DEBUG_DWT_TIMING
#include "dev_dwt_counter.h"
typedef char dwt_debug_channels_fit[(SYS_TIMER_RECORD_MAX_INDEX <= JM_DBG_CH) ? 1 : -1];
#endif
#if defined(USE_DEV_COMMUN_UART)
#include "dev_commun_uart.h"
#endif
#if defined(USE_DEV_COMMUN_CAN)
#include "dev_commun_can.h"
#endif
/* ---------------- 公共遥测打包函数(UART/CAN 共用) ---------------- */
#if defined(USE_DEV_COMMUN_UART) || defined(USE_DEV_COMMUN_CAN)
/**
 * @brief 取出一包完整 TRACE 数据，成功时写回载荷长度。
 * @param body : 输出 TRACE 载荷缓冲。
 * @param len : 输出载荷字节数。
 * @return : 1=取得完整包，0=入参无效或暂时无包。
 */
static int jm_host_commun_trace_pop(uint8_t *body, uint16_t *len)
{
	return (body != NULL && len != NULL && jm_app_trace_pop(body, len) == JM_ERR_OK) ? 1 : 0;
}
#endif

/** @brief 按链路发送预算排空 TRACE 队列，UART 存在时优先使用 UART。 */
static void jm_host_commun_trace_service(void)
{
	uint8_t body[MOTOR_OBSERVER_TRACE_PAYLOAD_MAX];
	uint16_t len = 0u;
#if defined(USE_DEV_COMMUN_UART)
	/* UART 链路: 单周期循环排空(上限4包), 支撑扫频2k~10kHz采样率
	 * 的实时上传; 稳态下队列每周期0~1包, 上限仅用于突发排空防溢出。
	 * UART+CAN 并存板 TRACE 主走 UART: 经典 CAN 拆帧(一包约30帧)
	 * 吞吐撑不起高频扫频, 双路串行发送会把排空速率拖到 512 深度
	 * 缓冲溢出(实测 4900Hz 采样即溢出)。 */
	uint8_t budget = 4u;
	while (budget-- > 0u && jm_host_commun_trace_pop(body, &len) != 0)
	{
		dev_commun_uart.report(&dev_commun_uart, JM_CMD_TRACE_DATA, body, len);
	}
#elif defined(USE_DEV_COMMUN_CAN)
	/* CAN 链路吞吐受限: 维持单周期单包(高频扫频溢出按 OVERFLOW 标志上报)。 */
	if (jm_host_commun_trace_pop(body, &len) != 0)
	{
		dev_commun_can.report(&dev_commun_can, JM_CMD_TRACE_DATA, body, len);
	}
#endif
}

/** @brief 按系统毫秒计时，UART 接收事件唤醒和线程延迟都不会累加为额外采样拍。 */
static uint8_t jm_host_commun_telemetry_due(uint32_t *last_ms, uint32_t now_ms, uint16_t period_ms)
{
	const uint32_t interval_ms = period_ms != 0u ? period_ms : 5u * THREAD_DELAY_COMMUN;
	if ((uint32_t)(now_ms - *last_ms) < interval_ms)
		return 0u;
	*last_ms = now_ms;
	return 1u;
}

/**
 * @brief 按订阅位序将反馈序列化为小端遥测载荷。
 * @param mask : 订阅分组位掩码，位序见 jm_telemetry_bit_e。
 * @param fb : 已采集的反馈，调用方保证非空。
 * @param o : 输出载荷缓冲。
 * @param capacity : 输出缓冲字节数。
 * @return : 已写入的载荷字节数，容量不足返回 0。
 */
static uint16_t jm_host_commun_pack_telemetry(uint16_t mask, const jm_feedback_t *fb,
	uint8_t *o, uint16_t capacity)
{
	uint16_t n = 0;

	if (capacity < 2u)
		return 0u;
	jm_wr_u16(&o[n], mask);
	n += 2;                    /* 帧头: 订阅掩码 */

	if (mask & JM_TLM_POS_VEL) /* pos,vel  8B */
	{
		if (n + 8u > capacity)
			return 0u;
		jm_wr_f32(&o[n], fb->pos);
		n += 4;
		jm_wr_f32(&o[n], fb->vel);
		n += 4;
	}
	if (mask & JM_TLM_DQ) /* id,iq  8B */
	{
		if (n + 8u > capacity)
			return 0u;
		jm_wr_f32(&o[n], fb->id);
		n += 4;
		jm_wr_f32(&o[n], fb->iq);
		n += 4;
	}
	if (mask & JM_TLM_PHASE) /* ia,ib,ic  12B */
	{
		if (n + 12u > capacity)
			return 0u;
		jm_wr_f32(&o[n], fb->ia);
		n += 4;
		jm_wr_f32(&o[n], fb->ib);
		n += 4;
		jm_wr_f32(&o[n], fb->ic);
		n += 4;
	}
	if (mask & JM_TLM_BUS) /* vbus,ibus,power  12B */
	{
		if (n + 12u > capacity)
			return 0u;
		jm_wr_f32(&o[n], fb->vbus);
		n += 4;
		jm_wr_f32(&o[n], fb->ibus);
		n += 4;
		jm_wr_f32(&o[n], fb->vbus * fb->ibus);
		n += 4;
	}
	if (mask & JM_TLM_TEMP) /* tempFet,tempMotor  8B */
	{
		if (n + 8u > capacity)
			return 0u;
		jm_wr_f32(&o[n], fb->temp_fet);
		n += 4;
		jm_wr_f32(&o[n], fb->temp_motor);
		n += 4;
	}
	if (mask & JM_TLM_MULTITURN) /* multiturn(u32),single(f32)  8B */
	{
		if (n + 8u > capacity)
			return 0u;
		jm_wr_u32(&o[n], (uint32_t)fb->multiturn);
		n += 4;
		jm_wr_f32(&o[n], fb->single);
		n += 4;
	}
	if (mask & JM_TLM_TORQUE) /* torque  4B */
	{
		if (n + 4u > capacity)
			return 0u;
		jm_wr_f32(&o[n], fb->torque);
		n += 4;
	}
	if (mask & JM_TLM_FAULT) /* fault(u32),warn(u32)  8B */
	{
		if (n + 8u > capacity)
			return 0u;
		jm_wr_u32(&o[n], fb->fault_mask);
		n += 4;
		jm_wr_u32(&o[n], fb->warn_mask);
		n += 4;
	}
	if (mask & JM_TLM_STATE) /* topFsm,runState,ctrlMode,enable(u8)  4B */
	{
		if (n + 4u > capacity)
			return 0u;
		o[n++] = fb->top_fsm;
		o[n++] = fb->run_state;
		o[n++] = fb->ctrl_mode;
		o[n++] = fb->enable;
	}
	if (mask & JM_TLM_CURRENT_TARGET) /* idRef,iqRef  8B */
	{
		if (n + 8u > capacity)
			return 0u;
		jm_wr_f32(&o[n], fb->id_ref);
		n += 4;
		jm_wr_f32(&o[n], fb->iq_ref);
		n += 4;
	}
	if (mask & JM_TLM_MOTION_TARGET) /* velRef,posRef  8B */
	{
		if (n + 8u > capacity)
			return 0u;
		jm_wr_f32(&o[n], fb->vel_ref);
		n += 4;
		jm_wr_f32(&o[n], fb->pos_ref);
		n += 4;
	}
	if (mask & JM_TLM_CYCLIC) /* fixed 14B; DEBUG always follows all fixed groups */
	{
		if (n + 14u > capacity)
			return 0u;
		const motor_cyclic_link_t *link = &motor_loop_get()->cyclic_link;
		uint32_t age = motor_cyclic_is_active(link) ? (uint32_t)(HAL_GetTick() - link->last_rx_ms) : 0u;
		o[n++] = link->state;
		o[n++] = link->mode;
		jm_wr_u16(&o[n], (uint16_t)link->rx_count); n += 2u;
		jm_wr_u16(&o[n], (uint16_t)link->drop_count); n += 2u;
		jm_wr_u16(&o[n], (uint16_t)link->timeout_count); n += 2u;
		jm_wr_u16(&o[n], (uint16_t)link->underrun_count); n += 2u;
		jm_wr_u16(&o[n], (uint16_t)(age > 65535u ? 65535u : age)); n += 2u;
		jm_wr_u16(&o[n], (uint16_t)link->sync_count); n += 2u;
	}
	if (mask & JM_TLM_DEBUG) /* jm_dbg[JM_DBG_CH](f32)  N*4B */
	{
		if (n + JM_DBG_CH * 4u > capacity)
			return 0u;
#if JM_DEBUG_DWT_ISR_TRACE
		dev_dwt_isr_trace_export(jm_dbg);
#endif
		uint8_t i;
		for (i = 0; i < JM_DBG_CH; i++)
		{
			jm_wr_f32(&o[n], jm_dbg[i]);
			n += 4;
		}
	}
	return n;
}

#if defined(USE_DEV_COMMUN_UART)

#include "drv_rtos.h"
#include "dev_commun_uart.h"
#include "motor_observer.h"

/* UART 专用的接收信号量与统计计数器 */
static drv_rtos_sem_handle_t s_rx_sem = NULL;
static volatile uint32_t s_rx_notify_count = 0;
static volatile uint32_t s_rx_wakeup_count = 0;
static volatile uint32_t s_rx_timeout_count = 0;

/** @brief 按订阅使能及周期推送 UART 遥测。 */
static void commun_uart_push_telemetry(dev_commun_uart_t *dev)
{
	jm_feedback_t fb;
	uint8_t o[JM_PAYLOAD_MAX];
	uint16_t mask;
	uint16_t n;

	mask = jm_app_telemetry_mask();
	if (mask == 0u)
	{
		return; /* 未选任何组, 无需上报 */
	}
	if (jm_app_get_feedback(&fb) != JM_ERR_OK)
	{
		return;
	}

	n = jm_host_commun_pack_telemetry(mask, &fb, o, sizeof(o));
	if (n != 0u)
		dev->report(dev, JM_CMD_TELEMETRY, o, n);
}

/* ---------------- 调试通道绑定 ---------------- */
/** @brief 将控制及通信观测量映射到上位机调试通道。 */
static void jm_host_commun_update_debug(void)
{
#if !JM_DEBUG_DWT_ISR_TRACE
	uint8_t i;
#if JM_DEBUG_DWT_TIMING
	/* 控制中断更新各槽位，通信线程逐通道读取最近一次测量。 */
	const volatile float *duration_us = dwt_timer.duration_us;
	for (i = 0u; i < SYS_TIMER_RECORD_MAX_INDEX; ++i)
		jm_dbg[i] = duration_us[i];
#else
	motor_observer_snapshot_t obs;
	/* 保留最近完整帧；重试失败时不能把旧电流与另一拍新电压拼成假关联。 */
	if (motor_observer_snapshot_read(&obs) != 0)
		return;
	jm_dbg[0] = obs.id_ref;
	jm_dbg[1] = obs.iq_ref;
	jm_dbg[2] = obs.torque_ref;
	jm_dbg[3] = obs.id;
	jm_dbg[4] = obs.iq;
	jm_dbg[5] = obs.electrical_angle_rad;
	jm_dbg[6] = obs.mechanical_angle_deg;
	jm_dbg[7] = obs.encoder_offset_deg;

	/* FOC 补偿诊断(8~15), 单位为 V / rad/s, 由电流环 V 域快照提供。
	 * [10] 是交叉解耦 d 轴项，[11] 是反电势 q 轴项；
	 * [12]/[13] 仍是全部补偿叠加后的 ud/uq。
	 * diag_config: 低4位为 algo/BEMF/deadtime, 高位为 decoupling_gain×1000。 */
	for (i = 0u; i < 8u; ++i)
		jm_dbg[8u + i] = obs.foc_diag[i];
	/* Keep raw readings and validity beside the same-frame FOC voltage data. */
	for (i = 0u; i < 16u; ++i)
		jm_dbg[16u + i] = obs.sample_diag[i];
#endif
#endif
}

/* ---------------- 对外接口 ---------------- */

/** @brief 初始化关节电机上位机串口通信(UART+DMA空闲中断) */
void jm_host_commun_init(void)
{
	/* 关节电机串口通信(USART+DMA空闲中断): 初始化→注入业务回调→启动接收 */
	if (s_rx_sem == NULL)
	{
		s_rx_sem = drv_rtos_sem_create(1u, 1u);
	}
	if (s_rx_sem != NULL)
	{
		(void)drv_rtos_sem_wait(s_rx_sem, 0u);
	}
	dev_commun_uart_init(&dev_commun_uart, JM_UART_COMM_ID_1);
	dev_commun_uart.set_ops(&dev_commun_uart, jm_app_ops_get()); /* 串口/CAN 共用同一份回调 */
	dev_commun_uart.start(&dev_commun_uart);
}

/** @brief UART RX IDLE 中断唤醒通信线程 */
void jm_host_commun_notify_rx(void)
{
	s_rx_notify_count++;
	if (s_rx_sem != NULL)
	{
		(void)drv_rtos_sem_release(s_rx_sem);
	}
}

/** @brief 等待通信事件或周期超时 */
void jm_host_commun_wait(uint32_t timeout_ms)
{
	if (s_rx_sem == NULL)
	{
		drv_rtos_delay_ms(timeout_ms);
		return;
	}
	if (drv_rtos_sem_wait(s_rx_sem, timeout_ms) == DRV_EOK)
	{
		s_rx_wakeup_count++;
	}
	else
	{
		s_rx_timeout_count++;
	}
}

/** @brief 通信周期处理(在通信线程主循环每拍调用) */
void jm_host_commun_process(void)
{
	static uint32_t telemetry_last_ms;
	uint32_t now_ms;
	jm_app_pid_debug_poll();
	jm_app_soft_reset_poll();

	/* 刷新 jm_dbg[]，供查询与主动遥测共用。 */
	jm_host_commun_update_debug();

	/* 取空闲突发数据喂协议栈, 自动完成命令分发与应答 */
	dev_commun_uart.poll(&dev_commun_uart);

	/* LIVE 优先于 TRACE；每个通信周期最多发送一帧各自数据。 */
	now_ms = HAL_GetTick();
	if (!jm_app_telemetry_enabled())
	{
		telemetry_last_ms = now_ms;
	}
	else if (jm_host_commun_telemetry_due(&telemetry_last_ms, now_ms, jm_app_telemetry_period_ms()))
	{
		commun_uart_push_telemetry(&dev_commun_uart);
	}
	/* TRACE 排空: UART 使能即主走 UART(见 trace_service 注释) */
	jm_host_commun_trace_service();
}

#endif /* USE_DEV_COMMUN_UART */

/* ====================================================================== */
/* CAN/CAN-FD 通信接入层 (与 UART 路径并存, 业务回调共用 jm_proto_ops) */
/* ====================================================================== */
#if defined(USE_DEV_COMMUN_CAN)
#include "dev_commun_can.h"
#include "main.h" /* HAL_GetTick (降级检查) */

/**
 * @brief 双通道并发: 开发期关闭主控仲裁(JM_DUAL_CHANNEL_ARB_ENABLE=0),
 * UART 和 CAN 可同时下发命令, motor_state 临界区(__disable_irq)保证原子性。
 * 两路各自独立 init/process, 互不干扰。
 */

void jm_host_commun_can_init(void)
{
	/* CAN 通信: init → 注入业务回调(与 UART 共用) → 启动 CAN */
	dev_commun_can_init(&dev_commun_can, JM_CAN_COMM_ID_1);
	dev_commun_can.set_ops(&dev_commun_can, jm_app_ops_get());
	dev_commun_can.start(&dev_commun_can);
}

/** @brief CAN 通信周期处理(在通信线程主循环每拍调用) */
void jm_host_commun_can_process(void)
{
	static uint32_t telemetry_last_ms;
	static uint32_t cyclic_fb_tick = 0; /* 周期同步反馈节拍 */
	uint32_t now_ms;
	jm_app_pid_debug_poll();
	jm_app_soft_reset_poll();
	/* CAN 路径也必须刷新通用调试通道；否则 0xC9/0xCA 读到的是
	 * UART 线程上一次更新的快照，CAN-only 或 UART低频时无法判断补偿是否生效。 */
	jm_host_commun_update_debug();

	/* 刷新诊断统计(供应用读取总线负载/通信质量) */
	dev_commun_can.poll(&dev_commun_can);

	/* CAN 通信超时检测：结果当前仅作预留，未触发降级动作 */
	if (dev_commun_can.check_loss(&dev_commun_can, HAL_GetTick()))
	{
	}

	/* 周期同步会话期间自动推送压缩反馈；FIFO满只丢弃本拍，不阻塞通信线程。 */
	if (!dev_commun_can.id_switch_pending &&
	    (int32_t)(HAL_GetTick() - dev_commun_can.commissioning_quiet_until) >= 0 &&
	    motor_loop_get()->sys.top_state == TOP_FSM_RUN &&
	    motor_cyclic_is_active(&motor_loop_get()->cyclic_link) &&
	    (uint32_t)(HAL_GetTick() - cyclic_fb_tick) >= MOTOR_CYCLIC_FB_PERIOD_MS)
	{
		cyclic_fb_tick = HAL_GetTick();
		dev_commun_can.tx_nonblocking = 1u;
		dev_commun_can.report(&dev_commun_can, JM_CMD_READ_FEEDBACK, NULL, 0);
		dev_commun_can.tx_nonblocking = 0u;
	}
	else if (!motor_cyclic_is_active(&motor_loop_get()->cyclic_link))
	{
		cyclic_fb_tick = HAL_GetTick();
	}

	/* CAN-DI扫描窗口暂停所有主动数据，避免TRACE/LIVE干扰发现时隙。 */
	now_ms = HAL_GetTick();
	if (dev_commun_can.id_switch_pending || (int32_t)(now_ms - dev_commun_can.commissioning_quiet_until) < 0)
	{
		telemetry_last_ms = now_ms;
		return;
	}

	/* LIVE 优先于 TRACE；TRACE 只使用剩余的低优先级通信预算。 */
	if (!jm_app_telemetry_enabled())
	{
		telemetry_last_ms = now_ms;
	}
	else if (jm_host_commun_telemetry_due(&telemetry_last_ms, now_ms, jm_app_telemetry_period_ms()))
	{
		jm_feedback_t fb;
		uint8_t o[JM_PAYLOAD_MAX];
		uint16_t mask = jm_app_telemetry_mask();
		if (mask != 0u && jm_app_get_feedback(&fb) == JM_ERR_OK)
		{
			uint16_t n = jm_host_commun_pack_telemetry(mask, &fb, o, sizeof(o));
			if (n != 0u)
				dev_commun_can.report(&dev_commun_can, JM_CMD_TELEMETRY, o, n);
		}
	}
#if !defined(USE_DEV_COMMUN_UART)
	/* UART 在位时 TRACE 已由 UART 路径排空, 此处仅 CAN-only 板兜底 */
	jm_host_commun_trace_service();
#endif
}

#endif /* USE_DEV_COMMUN_CAN */
