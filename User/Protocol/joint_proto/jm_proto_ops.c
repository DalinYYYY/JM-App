/**
 * @file        jm_proto_ops.c
 * @brief       关节电机协议-业务回调实现(传输无关, 串口/CAN 共用)
 *
 * @author      Dalin (dalinyy@163.com)
 * @version     1.0
 * @date        2026-06-23
 *
 * @copyright   Copyright (c) 2026 RuidiculousTech.co, Ltd. All rights reserved.
 *
 * @par 修改日志:
 * | 日期       | 版本 | 作者   | 修改内容   |
 * |------------|------|--------|------------|
 * | 2026-06-23 | 1.0  | Dalin  | 初始创建 |
 * | 2026-06-25 | 1.1  | Dalin  | 补全 0xC9/0xE2/0xE3/0xF0/0xF1 回调实现 |
 * | 2026-08-27 | 1.2  | Dalin  | 新增 0x07 软件复位(延迟复位); 0xB2 补魔数校验 |
 * | 2026-09-03 | 1.3  | Dalin  | 新增 0xA3/0xA4 缓启动渐变配置读写; 0xE7 写 softstart PID 同步 hook |
 * | 2026-09-09 | 1.4  | Dalin  | 协议 v1.12: 0xE7 value 按类型定长(4/8B); FaultParam 块取消,
 *                       三级使能掩码拆低/高32位对(PID148~153)融合进 ProtectComm 热应用;
 *                       softstart thresh/fallback 参数删除 |
 *
 * @note        本文件遵循《嵌入式C代码规范V1.0》开发
 * @note        jm_proto_ops_t 全部回调的统一落点。jm_proto_dispatch() 解析出
 *              cmd+payload 后回调到这里, 串口(jm_proto_uart)与 CAN(jm_proto_can)
 *              注入同一份 ops, 故两条链路命令处理完全一致。
 * @note        载荷布局严格依据 Protocol/docs/joint_motor_command_list.csv 与
 *              joint_motor_param_index.csv; 全部小端, 用 jm_proto.h 小端助手解析。
 * @note        回调沿绑定层上下文同步执行：UART 通信线程或 CAN 接收中断。
 *              控制目标写入 sys.motor.cmd 后由控制 ISR 读取；整批参数提交
 *              使用短中断临界区，同步调用方仍须遵守各命令的状态及互斥约束。
 */
#include <stddef.h>
#include <string.h>
#include <math.h> /* isfinite: 0xA3 缓启动配置值校验 */

#include "jm_proto_ops.h"
#if defined(JM_OTA_CE)
#include "jm_ota_app.h"
#endif
#include "runtime_param.h"      /* usr, motor_state_t, motor_param_t, M1 */
#if JM_DEBUG_DWT_ISR_TRACE
#include "dev_dwt_counter.h"
#endif
#include "motor_param.h"        /* motor_param_init / 字段类型 */
#include "motor_profile.h"      /* motor_profile_apply_param/info 覆盖电机电气身份 */
#include "version.h"            /* HW_/APP_ 版本号 */
#include "motor_loop.h"         /* motor_loop_get / motor_loop_set_cmd */
#include "motor_mode.h"         /* motor_sweep_configure/abort */
#include "motor_info.h"         /* motor_info_t / motor_info_init / motor_info_dispatch_read/write */
#include "motor_info_storage.h" /* motor_info_storage_get: 获取全局 motor_info 句柄 */
#if defined(JM_BOARD_V1) || defined(JM_BOARD_V2) || defined(JM_BOARD_SFOC_V2)
#define JM_PROTO_HAS_FAULT_MANAGER 1
#include "fault_manager.h"      /* fault_mgr_report: 未标定(0x8109)等事件上报 */
#endif
#include "motor_info_calib.h"   /* motor_info_calib_reset_for_recalibration: 0xEC 命令实现 */
#include "calib_mgr.h"          /* 标定管理器 start/poll/abort/get_status */
#include "calib_config.h"
#include "cogging_comp.h"
#include "motor_pid_autotune.h" /* motor_pid_autotune_apply: 零极点对消法理论估计 */
#include "motor_pid_load.h"     /* motor_pid_set_source / motor_pid_reload: 三环独立 source */
#include "motor_pid_profile.h"
#include "motor_observer.h"     /* 统一实时快照与 TRACE 高速采样 */
#include "main.h"               /* HAL_GetTick (速率限制) */
#if defined(USE_DEV_LED) || defined(USE_DEV_RGB_LED)
#include "led_manager.h"
#endif
#if defined(USE_DEV_COMMUN_CAN)
#include "dev_commun_can.h" /* dev_commun_can: 0xF3 SET_FD_MODE 切换运行期FD模式 */
#include "jm_proto_can.h"   /* jm_proto_can_set_fd_mode */
#endif

#if defined(USE_DEV_FLASH)
/* 强实现位于 motor_info_storage.c, 本文件后部保留弱实现供无存储后端时覆盖。
 * flags: MOTORINFO_SAVE_FLAG_* 位, 0=仅 EEPROM, FLASH=追加 Flash 备份。 */
motor_info_storage_status_t jm_app_motor_info_storage_save(const motor_info_t *cfg, uint32_t flags);
#endif

/* ============================================================================
 * 命令速率限制 (防 DoS / Flash 寿命损耗)
 *   对危险/高开销命令按类别设最小间隔, 超频返回 NACK(RATE_LIMIT)
 *   开发期默认关闭 (JM_CAN_AUTH_ENABLE=0 时速率限制也关闭, 便于调试)
 * ==========================================================================*/
#if defined(JM_RATE_LIMIT_ENABLE) && (JM_RATE_LIMIT_ENABLE == 1)
#define JM_RATE_MIN_INTERVAL_PARAM_WRITE_MS  100u  /* 0xE1 PARAM_WRITE: 100ms (10Hz) */
#define JM_RATE_MIN_INTERVAL_PARAM_SAVE_MS   1000u /* 0xE4 PARAM_SAVE: 1s (防 Flash 频繁擦写) */
#define JM_RATE_MIN_INTERVAL_CALIB_MS        2000u /* 0x90~0x96 CALIB: 2s (防并发启动) */
#define JM_RATE_MIN_INTERVAL_MOTOR_INFO_W_MS 0u    /* 0xE7/0xE9 MOTOR_INFO_WRITE: 只写 RAM 不耗 Flash/EEPROM, 不限制(支持上位机批量改参) */
#define JM_RATE_MIN_INTERVAL_MOTOR_INFO_S_MS 1000u /* 0xEA MOTOR_INFO_SAVE: 1s (防 Flash 频繁擦写) */

static uint32_t s_last_tick_param_write = 0;
static uint32_t s_last_tick_param_save = 0;
static uint32_t s_last_tick_calib = 0;
static uint32_t s_last_tick_motor_info_w = 0;
static uint32_t s_last_tick_motor_info_s = 0;

/** @brief 检查速率限制: 返回 1=允许, 0=拒绝(超频) */
static int jm_rate_check(uint32_t *last_tick, uint32_t min_interval_ms)
{
	uint32_t now = HAL_GetTick();
	uint32_t elapsed = now - *last_tick;
	if (elapsed < min_interval_ms)
	{
		return 0; /* 超频 */
	}
	*last_tick = now;
	return 1; /* 允许 */
}

#define JM_RATE_CHECK(last_tick_ptr, min_ms) jm_rate_check((last_tick_ptr), (min_ms))
#else
#define JM_RATE_CHECK(last_tick_ptr, min_ms) (1) /* 速率限制关闭, 始终允许 */
#endif                                           /* JM_RATE_LIMIT_ENABLE */

/* PID DEBUG 会话：A1 首次进入时保存 source/profile；A2 作为心跳续租。
 * 通信中断、STOP/DISABLE 或 2s 无心跳都会恢复快照并让电机回到 IDLE。 */
typedef struct
{
	uint8_t active;
	uint32_t last_heartbeat;
	pid_source_e source[PID_RING_MAX];
	motor_pid_profile_t profiles[MOTOR_PID_PROFILE_MAX];
} pid_debug_session_t;
static pid_debug_session_t s_pid_debug;

/** @brief 退出 PID 调试会话：恢复快照的来源与 profile，使电机回到 IDLE */
static void app_pid_debug_abort(void)
{
	uint32_t primask;
	uint8_t i;
	if (!s_pid_debug.active)
		return;
	motor_observer_trace_stop();
	primask = __get_PRIMASK();
	__disable_irq();
	for (i = 0u; i < PID_RING_MAX; i++)
		motor_pid_set_source((pid_ring_e)i, s_pid_debug.source[i]);
	memcpy(s_motor_pid_profiles, s_pid_debug.profiles, sizeof(s_pid_debug.profiles));
	motor_loop_get()->out.id_ref = 0.0f;
	motor_loop_get()->out.iq_ref = 0.0f;
	motor_pid_profile_reset_state(&motor_loop_get()->current.pid_id);
	motor_pid_profile_reset_state(&motor_loop_get()->current.pid_iq);
	motor_pid_profile_reset_state(&motor_loop_get()->cascade.pid_vel);
	motor_pid_profile_reset_state(&motor_loop_get()->cascade.pid_pos);
	cascade_control_reset_torque_speed(&motor_loop_get()->cascade);
	motor_pid_reload();
	motor_loop_set_cmd(CONTROL_MODE_IDLE);
	__set_PRIMASK(primask);
	s_pid_debug.active = 0u;
}

/** @brief PID DEBUG 会话租约检查: 通信线程每拍调用，超时自动回滚。 */
void jm_app_pid_debug_poll(void)
{
	top_fsm_e top_state;
	if (!s_pid_debug.active)
		return;
	top_state = motor_loop_get()->sys.top_state;
	if (top_state == TOP_FSM_FAULT || top_state == TOP_FSM_SAFETY || (uint32_t)(HAL_GetTick() - s_pid_debug.last_heartbeat) > 2000u)
		app_pid_debug_abort();
}

/** @brief 续期 PID 调试会话租约，避免活动会话被超时回滚。 */
static void app_pid_debug_touch(void)
{
	if (s_pid_debug.active)
		s_pid_debug.last_heartbeat = HAL_GetTick();
}

/** @brief 进入 PID 调试会话：保存当前来源与 profile 快照并激活 */
static void app_pid_debug_begin(void)
{
	uint8_t i;
	if (!s_pid_debug.active)
	{
		for (i = 0u; i < PID_RING_MAX; i++)
			s_pid_debug.source[i] = motor_pid_get_source((pid_ring_e)i);
		memcpy(s_pid_debug.profiles, s_motor_pid_profiles, sizeof(s_pid_debug.profiles));
		s_pid_debug.active = 1u;
	}
	s_pid_debug.last_heartbeat = HAL_GetTick();
}

/* ============================================================================
 * 鉴权令牌 (开发期关闭, 量产期启用)
 *   危险命令前 4 字节必须匹配 JM_CAN_AUTH_TOKEN, 否则 NACK(UNAUTHORIZED)
 *   适用命令(实际仅 0xE1 已实现 JM_AUTH_CHECK, 其余为 TODO):
 *     0xE1 PARAM_WRITE        ✓ 已实现
 *     0xE4 PARAM_SAVE         ✗ TODO
 *     0xF0 SET_CAN_ID         ✗ TODO
 *     0xF1 SET_BAUDRATE       ✗ TODO
 *     0x96 CALIB_LEVEL7       ✗ TODO
 *     0xEA MOTOR_INFO_SAVE    ✗ TODO
 * ==========================================================================*/
#if defined(JM_CAN_AUTH_ENABLE) && (JM_CAN_AUTH_ENABLE == 1)
#define JM_AUTH_CHECK(value_ptr, len_var) jm_auth_check((value_ptr), (len_var))
/** @brief 按敏感操作认证开关检查载荷中的认证口令。 */
static int jm_auth_check(const uint8_t *value, uint16_t len)
{
	if (len < 4)
		return 0; /* 令牌缺失 */
	uint32_t token = jm_rd_u32(value);
	return (token == JM_CAN_AUTH_TOKEN) ? 1 : 0;
}
/* 鉴权通过后, 跳过前 4 字节令牌, 实际载荷从 value+4 开始 */
#define JM_AUTH_SKIP(value_ptr, len_var) \
	do                                   \
	{                                    \
		(value_ptr) += 4;                \
		(len_var) -= 4;                  \
	} while (0)
#else
#define JM_AUTH_CHECK(value_ptr, len_var) (1)       /* 鉴权关闭, 始终通过 */
#define JM_AUTH_SKIP(value_ptr, len_var)  ((void)0) /* 无令牌跳过 */
#endif                                              /* JM_CAN_AUTH_ENABLE */

/* ============================================================================
 *  1) 控制/模式: CMD 0x00~0xB8  ->  set_mode
 *     CMD 数值即 ctrl_mode_e。先把目标量写入 sys.motor.cmd(motor_cmd_t),
 *     再调 motor_loop_set_cmd() 触发状态机切换; 下游 run_*_control 读取这些目标。
 * ==========================================================================*/

/* 前向声明: app_param_save 定义在 0xE4 处理段, 此处 0xB3 需提前调用 */
static jm_err_e app_param_save(void);
static int app_float_is_finite(float value);

/**
 * @brief 检查当前位置设零条件：IDLE/READY、编码器稳定、电机轴速度 <=0.1 rad/s。
 * @return JM_ERR_OK 可设置；BUSY 正在保存；STATE_DENY 电机状态或反馈不满足条件。
 * @note STOP 完成后处于 READY，不能仅以去使能状态判断电机是否停止。
 */
static jm_err_e app_position_stopped_check(void)
{
	const motor_loop_t *m = motor_loop_get();
	if (m->position_config_busy)
		return JM_ERR_BUSY;
	if ((m->sys.top_state != TOP_FSM_IDLE && m->sys.top_state != TOP_FSM_READY) || !m->position.ready ||
		!app_float_is_finite(m->motor.motor_param.slide_rad_s) ||
		fabsf(m->motor.motor_param.slide_rad_s) > 0.1f)
		return JM_ERR_STATE_DENY;
	return JM_ERR_OK;
}

/** @brief 几何配置和已知位置恢复仅允许 IDLE，并复用静止/反馈稳定检查。 */
static jm_err_e app_position_idle_check(void)
{
	if (motor_loop_get()->sys.top_state != TOP_FSM_IDLE)
		return JM_ERR_STATE_DENY;
	return app_position_stopped_check();
}

/** @brief 把 set_mode 的目标量写入电机控制核心的指令缓冲(motor_cmd_t) */
static motor_cmd_t *app_motor_cmd(void)
{
	return &motor_loop_get()->sys.motor.cmd;
}

/** @brief 串口/CAN 周期同步快路径；只写邮箱，首帧交给 app_set_mode 握手。 */
static uint8_t app_cyclic_setpoint(uint8_t cmd, const uint8_t *payload,
                                   uint16_t len, uint32_t tick_ms)
{
	motor_cyclic_link_t *link = &motor_loop_get()->cyclic_link;
	uint32_t primask = __get_PRIMASK();
	uint8_t consumed;
	/* 串口通信线程和 CAN 接收中断共用邮箱，写入时保持单生产者。 */
	__disable_irq();
	consumed = motor_cyclic_publish(link, cmd, payload, len, tick_ms ? tick_ms : HAL_GetTick());
	__set_PRIMASK(primask);
	return consumed;
}

static void app_cyclic_cancel(void)
{
	motor_loop_t *loop = motor_loop_get();
	if (loop->cyclic_link.need_handshake)
		motor_cyclic_abort(&loop->cyclic_link, NULL);
}

static void app_cyclic_sync(const uint8_t *payload, uint16_t len, uint32_t tick_ms)
{
	uint32_t primask = __get_PRIMASK();
	__disable_irq();
	motor_cyclic_sync(&motor_loop_get()->cyclic_link, payload, len, tick_ms ? tick_ms : HAL_GetTick());
	__set_PRIMASK(primask);
}

/** @brief 判断协议中的浮点值是否为有限数，拒绝 NaN 和无穷大。 */
static int app_float_is_finite(float value)
{
	uint32_t bits;
	memcpy(&bits, &value, sizeof(bits));
	return (bits & 0x7F800000u) != 0x7F800000u;
}

/** @brief 按当前固件编译裁剪配置检查控制命令是否已实现。 */
static int app_mode_is_supported(uint8_t cmd)
{
	switch (cmd)
	{
		case JM_CMD_IDLE:
		case JM_CMD_HOLD:
		case JM_CMD_BRAKE:
		case JM_CMD_ESTOP:
		case JM_CMD_ENABLE:
		case JM_CMD_DISABLE:
		case JM_CMD_STOP:
		case JM_CMD_OPEN_LOOP:
		case JM_CMD_CURRENT:
		case JM_CMD_TORQUE:
		case JM_CMD_MIT:
		case JM_CMD_VELOCITY:
		case JM_CMD_POSITION:
		case JM_CMD_POSITION_VELOCITY:
		case JM_CMD_POSITION_TORQUE:
		case JM_CMD_VELOCITY_TORQUE:
		case JM_CMD_ETHERCAT_CSP:
		case JM_CMD_ETHERCAT_CSV:
		case JM_CMD_ETHERCAT_CST:
		case JM_CMD_PVT:
		case JM_CMD_DUTY_CYCLE:
		case JM_CMD_PP:
		case JM_CMD_PV:
		case JM_CMD_PT:
		case JM_CMD_JOG:
		case JM_CMD_HOMING:
		case JM_CMD_ZERO_FORCE:
		case JM_CMD_PASSIVE_TORQUE:
		case JM_CMD_CALIB_LEVEL1:
		case JM_CMD_CALIB_LEVEL2:
		case JM_CMD_CALIB_LEVEL3:
		case JM_CMD_CALIB_LEVEL4:
		case JM_CMD_CALIB_LEVEL5:
		case JM_CMD_CALIB_LEVEL6:
		case JM_CMD_CALIB_LEVEL7:
		case JM_CMD_CALIB_ABORT:
		case JM_CMD_CLEAR_FAULT:
		case JM_CMD_TEST_SWEEP_FREQ:
		case JM_CMD_ENTER_BOOTLOADER:
			return 1;
		default:
			return 0;
	}
}

#if (JM_ENABLE_BODE_SWEEP == 1)
static uint16_t s_sweep_session_id;

/** @brief 校验扫频启停载荷，协调控制模式及 TRACE 会话并生成配置应答。 */
static jm_err_e app_test_sweep(const uint8_t *pl, uint16_t len,
                               uint8_t *out, uint16_t *out_len)
{
	motor_loop_t *loop = motor_loop_get();
	motor_ctrl_t *ctrl = &loop->sys.motor;
	motor_sweep_config_t cfg;
	motor_sweep_point_t *points;
	uint16_t point_count = 0u;
	uint32_t duration_x100 = 0u;
	uint32_t control_hz;
	uint32_t rate_hz;
	uint32_t rate_min_hz;
	uint32_t channel_mask;
	uint8_t control;
	uint32_t primask;

	if (pl == NULL || out == NULL || out_len == NULL || len == 0u)
		return JM_ERR_LENGTH;
	control = pl[0];
	if ((control & JM_SWEEP_CONTROL_ENABLE) == 0u)
	{
		primask = __get_PRIMASK();
		__disable_irq();
		motor_sweep_abort(ctrl);
		__set_PRIMASK(primask);
		motor_observer_trace_finish();
		motor_loop_set_cmd(CONTROL_MODE_STOP);
		*out_len = 0u;
		return JM_ERR_OK;
	}
	if (motor_sweep_is_active(ctrl) || ctrl->sweep_finish_pending || motor_observer_trace_is_busy())
		return JM_ERR_BUSY;
	if (loop->sys.top_state != TOP_FSM_READY)
		return JM_ERR_STATE_DENY;
	if (len == JM_SWEEP_PAYLOAD_LEN)
	{
		cfg.test_mode = (uint8_t)((control & JM_SWEEP_CONTROL_TEST_MODE_MASK) >> 4);
		cfg.sweep_mode = (uint8_t)((control & JM_SWEEP_CONTROL_SWEEP_MASK) >> 2);
		cfg.flags = (uint8_t)(control & JM_SWEEP_CONTROL_FLAGS_MASK);
		cfg.point_cfg = pl[1];
		cfg.f_start_x10 = jm_rd_u16(&pl[2]);
		cfg.f_end_x10 = jm_rd_u16(&pl[4]);
		cfg.amp_raw = jm_rd_u16(&pl[6]);
		cfg.bias_raw = 0;
	}
	else if (len == JM_SWEEP_BIAS_PAYLOAD_LEN && jm_rd_u16(&pl[10]) == JM_SWEEP_BIAS_FORMAT_TAG)
	{
		cfg.test_mode = (uint8_t)((control & JM_SWEEP_CONTROL_TEST_MODE_MASK) >> 4);
		cfg.sweep_mode = (uint8_t)((control & JM_SWEEP_CONTROL_SWEEP_MASK) >> 2);
		cfg.flags = (uint8_t)(control & JM_SWEEP_CONTROL_FLAGS_MASK);
		cfg.point_cfg = pl[1];
		cfg.f_start_x10 = jm_rd_u16(&pl[2]);
		cfg.f_end_x10 = jm_rd_u16(&pl[4]);
		cfg.amp_raw = jm_rd_u16(&pl[6]);
		cfg.bias_raw = (int16_t)jm_rd_u16(&pl[8]);
	}
#if (JM_SWEEP_LEGACY_FLOAT_COMPAT == 1)
	else if (len == JM_SWEEP_LEGACY_PAYLOAD_LEN)
	{
		float f_start = jm_rd_f32(&pl[0]);
		float f_end = jm_rd_f32(&pl[4]);
		float amp = jm_rd_f32(&pl[8]);
		if (!app_float_is_finite(f_start) || !app_float_is_finite(f_end) || !app_float_is_finite(amp) || f_start < 0.1f || f_end < f_start || f_end > 6553.5f || amp <= 0.0f || amp > 65.535f)
			return JM_ERR_OUT_OF_RANGE;
		memset(&cfg, 0, sizeof(cfg));
		cfg.test_mode = JM_SWEEP_TEST_TORQUE_TO_VELOCITY;
		cfg.sweep_mode = JM_SWEEP_MODE_LOG;
		cfg.point_cfg = 10u;
		cfg.f_start_x10 = (uint16_t)(f_start * 10.0f + 0.5f);
		cfg.f_end_x10 = (uint16_t)(f_end * 10.0f + 0.5f);
		cfg.amp_raw = (uint16_t)(amp * 1000.0f + 0.5f);
		cfg.bias_raw = 0;
	}
#endif
	else
		return JM_ERR_LENGTH;
	if (cfg.test_mode > JM_SWEEP_TEST_CURRENT_MEAS_TO_VELOCITY || cfg.sweep_mode > JM_SWEEP_MODE_STEP || cfg.flags != 0u)
		return JM_ERR_OUT_OF_RANGE;

	s_sweep_session_id++;
	if (s_sweep_session_id == 0u)
		s_sweep_session_id = 1u;
	cfg.session_id = s_sweep_session_id;
	control_hz = (uint32_t)(1.0f / loop->current.dt + 0.5f);
	/* 高速上传采样策略: 电流环对象不低于5kHz, 速度/位置对象不低于2kHz,
	 * 同时保底 f_end 的20倍采样; 超过控制频率时钳制到控制频率。 */
	rate_min_hz = (cfg.test_mode == JM_SWEEP_TEST_CURRENT_TO_CURRENT) ? 5000u : 2000u;
	rate_hz = (uint32_t)((float)cfg.f_end_x10 * 0.1f * 20.0f + 0.5f);
	if (rate_hz < rate_min_hz)
		rate_hz = rate_min_hz;
	if (rate_hz > control_hz)
		rate_hz = control_hz;
	if (rate_hz < (uint32_t)((float)cfg.f_end_x10 * 0.1f * 10.0f + 0.5f))
		return JM_ERR_OUT_OF_RANGE;
	/* 机械扫频双模式: 模式0/1输入取目标电流(IQ_REF, 无采样噪声,
	 * 低频段电流环增益高、实测≈目标, 惯量辨识干净稳定);
	 * 模式6输入取实测电流(IQ, 高频段电流环跟不上目标时仍反映真正
	 * 进入机械对象的电流, 谐振/带宽测量不受电流环跟踪误差污染)。
	 * 模式3输入取实测速度; 验证模式(2/4/5)测闭环传函 T(s)=反馈/参考,
	 * 输入保持参考通道。 */
	channel_mask = (cfg.test_mode == JM_SWEEP_TEST_CURRENT_TO_CURRENT) ? (MOTOR_OBS_IQ_REF | MOTOR_OBS_IQ) : ((cfg.test_mode == JM_SWEEP_TEST_CURRENT_MEAS_TO_VELOCITY) ? (MOTOR_OBS_IQ | MOTOR_OBS_VEL) : ((cfg.test_mode == JM_SWEEP_TEST_VELOCITY_TO_POSITION) ? (MOTOR_OBS_VEL | MOTOR_OBS_POS) : ((cfg.test_mode == JM_SWEEP_TEST_VELOCITY_TO_VELOCITY) ? (MOTOR_OBS_VEL_REF | MOTOR_OBS_VEL) : ((cfg.test_mode == JM_SWEEP_TEST_POSITION_TO_POSITION) ? (MOTOR_OBS_POS_REF | MOTOR_OBS_POS) : (MOTOR_OBS_IQ_REF | MOTOR_OBS_VEL)))));
	/* 每包24样本(2通道227B载荷) + 采样率逐频点钳制(20*f, 下限 rate_min):
	 * 会话起始采样率仅作用于最高频点, 低频点写入速率降至排空能力内,
	 * 避免 512 深 TRACE 缓冲溢出在组包前丢样(丢包包序无跳变、仅
	 * first_sample_index 跳变, 上位机无法归因修复)。 */
	if (motor_observer_trace_start(channel_mask, rate_hz, 24u,
	                               1.0f / loop->current.dt, cfg.session_id, NULL, &points)
	    != 0)
		return motor_observer_trace_is_busy() ? JM_ERR_BUSY : JM_ERR_OUT_OF_RANGE;
	if (motor_sweep_configure(ctrl, &cfg, points, rate_min_hz, rate_hz,
		&point_count, &duration_x100) != 0)
	{
		motor_observer_trace_stop();
		return JM_ERR_OUT_OF_RANGE;
	}
	/* 频点表预计算包含 log10f/powf，必须在开中断状态完成。这里只对
	 * READY 复核和顶层状态切换做短临界区保护。 */
	primask = __get_PRIMASK();
	__disable_irq();
	if (loop->sys.top_state != TOP_FSM_READY)
	{
		motor_sweep_abort(ctrl);
		__set_PRIMASK(primask);
		motor_observer_trace_stop();
		return JM_ERR_STATE_DENY;
	}
	/* A sweep has a local centre; never reset the device's cumulative position. */
	if (cfg.test_mode == JM_SWEEP_TEST_POSITION_TO_POSITION)
	{
		if (!loop->position.valid)
		{
			motor_sweep_abort(ctrl);
			__set_PRIMASK(primask);
			motor_observer_trace_stop();
			return JM_ERR_STATE_DENY;
		}
		ctrl->sweep_bias += ctrl->fb.pos;
	}
	motor_loop_set_cmd(CONTROL_MODE_TEST_SWEEP_FREQ);
	__set_PRIMASK(primask);
	if (loop->sys.top_state != TOP_FSM_RUN)
	{
		motor_sweep_abort(ctrl);
		motor_observer_trace_finish();
		return JM_ERR_STATE_DENY;
	}
	jm_wr_u16(&out[0], cfg.session_id);
	jm_wr_u16(&out[2], point_count);
	jm_wr_u32(&out[4], duration_x100);
	*out_len = 8u;
	return JM_ERR_OK;
}
#endif /* JM_ENABLE_BODE_SWEEP */

/* 轮廓配置与运动目标分离。阶段写入不影响运行中的目标；COMMIT 原子发布。
 * PP 短帧仅在四项参数齐备且版本匹配时执行。上电 revision=0 表示未配置。 */
typedef struct
{
	float value[JM_PROFILE_FIELD_MAX + 1u];
} app_profile_cfg_t;

static app_profile_cfg_t s_profile_active;
static app_profile_cfg_t s_profile_stage;
static uint16_t s_profile_revision;
static uint16_t s_profile_stage_token;
static uint16_t s_profile_stage_mask;
static uint8_t s_profile_stage_open;
static uint8_t s_profile_pp_valid;
static uint8_t s_pp_last_seq_valid;
static uint8_t s_pp_last_seq;
static uint8_t s_pp_last_flags;
static float s_pp_last_pos;

/** @brief 按轮廓字段检查速度、加减速度、限流和力矩斜率的合法范围。 */
static uint8_t app_profile_field_valid(uint8_t field, float value)
{
	if (field < JM_PROFILE_PP_VEL || field > JM_PROFILE_FIELD_MAX ||
	    !app_float_is_finite(value))
		return 0u;
	if (field == JM_PROFILE_PV_CURRENT || field == JM_PROFILE_PT_CURRENT ||
	    field == JM_PROFILE_PT_VEL)
		return (value >= 0.0f) ? 1u : 0u;
	return (value > 0.0f) ? 1u : 0u;
}

/** @brief 在候选轮廓配置上校验整批字段，全部通过后一次提交。 */
static jm_err_e app_profile_config(const uint8_t *pl, uint16_t len,
	                                uint8_t out[8], uint16_t *out_len)
{
	uint8_t op;
	uint32_t primask;
	if (pl == NULL || out == NULL || out_len == NULL || len == 0u)
		return JM_ERR_LENGTH;
	op = pl[0];
	*out_len = 0u;
	if (op == JM_PROFILE_CFG_WRITE)
	{
		uint8_t field;
		uint16_t token;
		float value;
		if (len != 8u)
			return JM_ERR_LENGTH;
		field = pl[1];
		token = jm_rd_u16(&pl[2]);
		value = jm_rd_f32(&pl[4]);
		if (token == 0u || !app_profile_field_valid(field, value))
			return JM_ERR_OUT_OF_RANGE;
		primask = __get_PRIMASK();
		__disable_irq();
		if (!s_profile_stage_open || s_profile_stage_token != token)
		{
			s_profile_stage = s_profile_active;
			s_profile_stage_mask = 0u;
			s_profile_stage_token = token;
			s_profile_stage_open = 1u;
		}
		s_profile_stage.value[field] = value;
		s_profile_stage_mask |= (uint16_t)(1u << (field - 1u));
		__set_PRIMASK(primask);
		out[0] = op;
		out[1] = field;
		jm_wr_u16(&out[2], token);
		*out_len = 4u;
		return JM_ERR_OK;
	}
	if (op == JM_PROFILE_CFG_COMMIT)
	{
		uint16_t token;
		uint16_t rev;
		if (len != 3u)
			return JM_ERR_LENGTH;
		token = jm_rd_u16(&pl[1]);
		primask = __get_PRIMASK();
		__disable_irq();
		if (token == 0u || !s_profile_stage_open || token != s_profile_stage_token)
		{
			__set_PRIMASK(primask);
			return JM_ERR_STATE_DENY;
		}
		if (!s_profile_pp_valid && (s_profile_stage_mask & 0x000Fu) != 0u &&
		    (s_profile_stage_mask & 0x000Fu) != 0x000Fu)
		{
			__set_PRIMASK(primask);
			return JM_ERR_OUT_OF_RANGE;
		}
		s_profile_active = s_profile_stage;
		if ((s_profile_stage_mask & 0x000Fu) == 0x000Fu)
			s_profile_pp_valid = 1u;
		s_profile_revision++;
		if (s_profile_revision == 0u)
			s_profile_revision = 1u;
		rev = s_profile_revision;
		s_profile_stage_open = 0u;
		s_profile_stage_mask = 0u;
		s_pp_last_seq_valid = 0u;
		__set_PRIMASK(primask);
		out[0] = op;
		jm_wr_u16(&out[1], rev);
		jm_wr_u16(&out[3], token);
		*out_len = 5u;
		return JM_ERR_OK;
	}
	if (op == JM_PROFILE_CFG_READ)
	{
		uint8_t field;
		float value;
		uint16_t rev;
		if (len != 2u)
			return JM_ERR_LENGTH;
		field = pl[1];
		if (field < JM_PROFILE_PP_VEL || field > JM_PROFILE_FIELD_MAX)
			return JM_ERR_BAD_PARAM_ID;
		primask = __get_PRIMASK();
		__disable_irq();
		if (field <= JM_PROFILE_PP_JERK && !s_profile_pp_valid)
		{
			__set_PRIMASK(primask);
			return JM_ERR_NOT_FOUND;
		}
		value = s_profile_active.value[field];
		rev = s_profile_revision;
		__set_PRIMASK(primask);
		out[0] = op;
		out[1] = field;
		jm_wr_u16(&out[2], rev);
		jm_wr_f32(&out[4], value);
		*out_len = 8u;
		return JM_ERR_OK;
	}
	if (op == JM_PROFILE_CFG_STATUS)
	{
		uint16_t rev;
		uint8_t valid;
		if (len != 1u)
			return JM_ERR_LENGTH;
		primask = __get_PRIMASK();
		__disable_irq();
		rev = s_profile_revision;
		valid = s_profile_pp_valid;
		__set_PRIMASK(primask);
		out[0] = op;
		jm_wr_u16(&out[1], rev);
		out[3] = valid;
		*out_len = 4u;
		return JM_ERR_OK;
	}
	if (op == JM_PROFILE_CFG_ABORT)
	{
		uint16_t token;
		if (len != 3u)
			return JM_ERR_LENGTH;
		token = jm_rd_u16(&pl[1]);
		primask = __get_PRIMASK();
		__disable_irq();
		if (token != 0u && s_profile_stage_open && token == s_profile_stage_token)
		{
			s_profile_stage_open = 0u;
			s_profile_stage_mask = 0u;
		}
		__set_PRIMASK(primask);
		out[0] = op;
		jm_wr_u16(&out[1], token);
		out[3] = 0u;
		*out_len = 4u;
		return JM_ERR_OK;
	}
	return JM_ERR_OUT_OF_RANGE;
}

/** @brief 使能前读取当前标定标志，解除已恢复的未标定事件，保留其他使能限制。 */
static jm_err_e app_enable_calibration_check(void)
{
	if (motor_info_storage_get()->blocks.motor_calib.is_calibrated != 1u)
	{
#if defined(JM_PROTO_HAS_FAULT_MANAGER)
		fault_mgr_report(FAULT_NOT_CALIB, 0.0f);
#endif
		return JM_ERR_STATE_DENY;
	}
#if defined(JM_PROTO_HAS_FAULT_MANAGER)
	/* 先前 ENABLE 失败留下的 DENY 记录须解除，否则写成 1 后仍无法使能。
	 * L7 自动置位和主机单写/批量/导入共享此入口，不清除其他故障和历史。 */
	fault_mgr_resolve(FAULT_NOT_CALIB);
	if (fault_mgr_deny_enable() != 0u)
		return JM_ERR_STATE_DENY;
#endif
	return JM_ERR_OK;
}

/** @brief 校验模式载荷及运行条件，解码目标并提交控制命令。 */
static jm_err_e app_set_mode(uint8_t cmd, const uint8_t *pl, uint16_t len)
{
	motor_cmd_t *mc = app_motor_cmd();
	motor_cmd_t next;
	jm_err_e ret = JM_ERR_OK;
	uint32_t primask;
	uint8_t pp_short = 0u;
	uint8_t pp_short_seq = 0u;

	if (!app_mode_is_supported(cmd))
		return JM_ERR_NOT_SUPPORTED;
	primask = __get_PRIMASK();
	__disable_irq();
	/* 周期会话激活后，其他运动模式必须先 STOP 退出，避免双目标并行。 */
	if (motor_cyclic_is_active(&motor_loop_get()->cyclic_link) &&
	    cmd >= JM_CMD_OPEN_LOOP && cmd <= JM_CMD_TEST_VELOCITY_LOOP &&
	    cmd != motor_loop_get()->cyclic_link.mode)
	{
		ret = JM_ERR_BUSY;
		goto done;
	}
	if (cmd == JM_CMD_HOMING)
	{
		if (pl == NULL || len != 1u)
		{
			ret = JM_ERR_LENGTH;
			goto done;
		}
		if (pl[0] != 0u)
		{
			ret = JM_ERR_NOT_SUPPORTED;
			goto done;
		}
	}
	if (motor_loop_get()->position_config_busy && cmd != JM_CMD_IDLE &&
		cmd != JM_CMD_ESTOP && cmd != JM_CMD_DISABLE && cmd != JM_CMD_STOP)
	{
		ret = JM_ERR_BUSY;
		goto done;
	}
	if (motor_loop_position_required((ctrl_mode_e)cmd) && !motor_loop_get()->position.valid)
	{
		ret = JM_ERR_STATE_DENY;
		goto done;
	}
#if (JM_ENABLE_BODE_SWEEP == 1)
	if (cmd != JM_CMD_TEST_SWEEP_FREQ && motor_sweep_is_active(&motor_loop_get()->sys.motor))
		motor_sweep_abort(&motor_loop_get()->sys.motor);
#endif

	/* 双通道临界区: 保护 motor_cmd 字段写入 + 状态机切换的原子性,
	 * 防止 UART(通信线程) 和 CAN(ISR) 并发调用 app_set_mode 导致状态混乱。
	 * 用 __get_PRIMASK/__set_PRIMASK 保持中断原有使能状态。*/
	/* ---- 运动模式命令(0x10~0x7B)需在 READY/RUN 态 ----
	 * 前置校验: 状态机在 IDLE/FAULT/CALIB 等状态会静默忽略运动命令,
	 * 若在载荷解析后才校验, 解析写入的副作用(load_sim 直写等)已发生,
	 * 违背"校验失败不提交"契约。与虚拟引擎行为一致, 回 NACK(STATE_DENY)。 */
	if (motor_loop_get()->position_config_busy && cmd != JM_CMD_IDLE &&
		cmd != JM_CMD_ESTOP && cmd != JM_CMD_DISABLE && cmd != JM_CMD_STOP)
	{
		ret = JM_ERR_BUSY;
		goto done;
	}
	if (motor_loop_position_required((ctrl_mode_e)cmd) && !motor_loop_get()->position.valid)
	{
		ret = JM_ERR_STATE_DENY;
		goto done;
	}
	if (cmd >= JM_CMD_OPEN_LOOP && cmd <= JM_CMD_TEST_VELOCITY_LOOP)
	{
		top_fsm_e top = motor_loop_get()->sys.top_state;
		if (top != TOP_FSM_READY && top != TOP_FSM_RUN)
		{
			ret = JM_ERR_STATE_DENY;
			goto done;
		}
	}

	next = *mc;

	switch (cmd)
	{
		/* ---- 系统控制 0x00~0x06: 无载荷, 仅切状态 ---- */
		case JM_CMD_IDLE:
		case JM_CMD_ESTOP:
		case JM_CMD_DISABLE:
		case JM_CMD_STOP:
			if (s_pid_debug.active)
				app_pid_debug_abort();
			/* STOP 需要保留周期运行态完成渐停；其余立即清空会话。 */
			if (cmd != JM_CMD_STOP)
			{
				motor_cyclic_abort(&motor_loop_get()->cyclic_link, &motor_loop_get()->sys);
				transition_mgr_cancel_stop(&motor_loop_get()->sys.trans_mgr);
			}
			else
			{
				if (motor_loop_get()->sys.top_state != TOP_FSM_RUN)
					motor_cyclic_abort(&motor_loop_get()->cyclic_link, &motor_loop_get()->sys);
				else
					motor_cyclic_stop(&motor_loop_get()->cyclic_link, &motor_loop_get()->sys);
			}
			break;

		/* ---- 上使能 0x04: FAULT/SAFETY/CALIB/CONFIG/BOOTLOADER 态被状态机
		 * 静默忽略(须先清障/等标定完成), 显式拒绝避免假 ACK 误导 ---- */
		case JM_CMD_ENABLE:
		{
			top_fsm_e top = motor_loop_get()->sys.top_state;
			if (top != TOP_FSM_IDLE && top != TOP_FSM_READY && top != TOP_FSM_RUN)
			{
				ret = (top == TOP_FSM_FAULT || top == TOP_FSM_SAFETY) ? JM_ERR_FAULT_STATE : JM_ERR_STATE_DENY;
				goto done;
			}
			ret = app_enable_calibration_check();
			if (ret != JM_ERR_OK)
				goto done;
			break;
		}

		/* DEBUG 会话必须跨越上使能并保持到 RUN，才能实际验证 PID。
		 * HOLD/BRAKE 只改变运动状态，也不退出调试来源。 */
		case JM_CMD_HOLD:
		case JM_CMD_BRAKE:
			motor_cyclic_abort(&motor_loop_get()->cyclic_link, &motor_loop_get()->sys);
			break;

		/* ---- 开环电压 {ud,uq}: 下游用 cmd.torque 作开环电压目标 ---- */
		case JM_CMD_OPEN_LOOP:
			if (len < 8)
			{
				ret = JM_ERR_LENGTH;
				goto done;
			}
			next.id = jm_rd_f32(&pl[0]);     /* ud(暂存, 预留) */
			next.torque = jm_rd_f32(&pl[4]); /* uq -> 开环电压 */
			break;

		/* ---- 电流环 {id,iq} ---- */
		case JM_CMD_CURRENT:
		case JM_CMD_FIELD_WEAKENING:
			if (len < 8)
			{
				ret = JM_ERR_LENGTH;
				goto done;
			}
			next.id = jm_rd_f32(&pl[0]);
			next.iq = jm_rd_f32(&pl[4]);
			break;

		/* ---- 力矩环 {torque} ---- */
		case JM_CMD_TORQUE:
		case JM_CMD_FORCE_CONTROL:
		case JM_CMD_CONSTANT_FORCE:
			if (len < 4)
			{
				ret = JM_ERR_LENGTH;
				goto done;
			}
			next.torque = jm_rd_f32(&pl[0]);
			break;

		/* ---- MIT/阻抗 {pos,vel,kp,kd,tff}: CAN 层已解压成 5*f32 ---- */
		case JM_CMD_MIT:
		case JM_CMD_IMPEDANCE:
			if (len < 20)
			{
				ret = JM_ERR_LENGTH;
				goto done;
			}
			next.pos = jm_rd_f32(&pl[0]);
			next.vel = jm_rd_f32(&pl[4]);
			next.kp = jm_rd_f32(&pl[8]);
			next.kd = jm_rd_f32(&pl[12]);
			next.torque_ff = jm_rd_f32(&pl[16]);
			break;

		/* ---- 速度环 {vel} ---- */
		case JM_CMD_VELOCITY:
		case JM_CMD_SENSORLESS:
			if (len < 4)
			{
				ret = JM_ERR_LENGTH;
				goto done;
			}
			next.vel = jm_rd_f32(&pl[0]);
			break;

		/* ---- 位置环 {pos} ---- */
		case JM_CMD_POSITION:
			if (len < 4)
			{
				ret = JM_ERR_LENGTH;
				goto done;
			}
			next.pos = jm_rd_f32(&pl[0]);
			break;

		/* ---- 位置+速度前馈 {pos,vel_ff} ---- */
		case JM_CMD_POSITION_VELOCITY:
			if (len < 8)
			{
				ret = JM_ERR_LENGTH;
				goto done;
			}
			next.pos = jm_rd_f32(&pl[0]);
			next.vel = jm_rd_f32(&pl[4]); /* 作速度前馈 */
			break;

		/* ---- 位置+力矩限幅 {pos,tq_lim} ---- */
		case JM_CMD_POSITION_TORQUE:
			if (len < 8)
			{
				ret = JM_ERR_LENGTH;
				goto done;
			}
			next.pos = jm_rd_f32(&pl[0]);
			next.torque = jm_rd_f32(&pl[4]);
			break;

		/* ---- 速度+力矩限幅 {vel,tq_lim} ---- */
		case JM_CMD_VELOCITY_TORQUE:
			if (len < 8)
			{
				ret = JM_ERR_LENGTH;
				goto done;
			}
			next.vel = jm_rd_f32(&pl[0]);
			next.torque = jm_rd_f32(&pl[4]);
			break;

		/* ---- CSP/CSV/CST 周期同步：首帧走状态机，后续串口/CAN 帧由快路径消费 ---- */
		case JM_CMD_ETHERCAT_CSP:
		case JM_CMD_ETHERCAT_CSV:
		case JM_CMD_ETHERCAT_CST:
		{
			motor_loop_t *loop = motor_loop_get();
			float value;
			if (pl == NULL || (len != 4u && len != 8u))
			{
				ret = JM_ERR_LENGTH;
				goto done;
			}
			value = jm_rd_f32(&pl[0]);
			if (!motor_cyclic_payload_valid(cmd, pl, len))
			{
				ret = JM_ERR_OUT_OF_RANGE;
				goto done;
			}
			if (cmd == JM_CMD_ETHERCAT_CSP &&
			    (loop->cyclic_link.need_handshake || !motor_cyclic_is_active(&loop->cyclic_link)) &&
			    fabsf(value - loop->sys.motor.fb.pos) > MOTOR_CSP_START_TOL_RAD)
			{
				ret = JM_ERR_OUT_OF_RANGE; /* 首帧必须从当前位置附近开始 */
				goto done;
			}
			if (cmd == JM_CMD_ETHERCAT_CSP)
				next.pos = value;
			else if (cmd == JM_CMD_ETHERCAT_CSV)
				next.vel = value;
			else
				next.torque = value;
			if (loop->cyclic_link.state == MOTOR_CYCLIC_STOPPING ||
			    loop->cyclic_link.state == MOTOR_CYCLIC_STALE || loop->sys.trans_mgr.stop_pending)
			{
				ret = JM_ERR_BUSY;
				goto done;
			}
			/* 保留快路径已写入的最新目标，避免用排队首帧覆盖。 */
			if (!loop->cyclic_link.need_handshake)
				(void)motor_cyclic_publish(&loop->cyclic_link, cmd, pl, len, HAL_GetTick());
			if (loop->cyclic_link.state == MOTOR_CYCLIC_STALE)
			{ ret = JM_ERR_BUSY; goto done; }
			if (loop->cyclic_link.need_handshake)
				motor_cyclic_begin(&loop->cyclic_link, &loop->sys, cmd, HAL_GetTick());
			break;
		}

		case JM_CMD_PVT:
		{
			motor_loop_t *loop = motor_loop_get();
			motor_cyclic_link_t *link = &loop->cyclic_link;
			motor_pvt_point_t point;
			uint8_t first = !motor_cyclic_is_active(link);
			uint8_t error;
			if (pl == NULL || len != 12u) { ret = JM_ERR_LENGTH; goto done; }
			point.pos = jm_rd_f32(pl);
			point.vel = jm_rd_f32(pl + 4);
			point.dt_ms = jm_rd_u16(pl + 8);
			point.seq = pl[10];
			point.flags = pl[11];
			if (!app_float_is_finite(point.pos) || !app_float_is_finite(point.vel) ||
			    (point.flags & ~(MOTOR_PVT_START | MOTOR_PVT_END | MOTOR_PVT_PRELOAD)) ||
			    fabsf(point.vel) > motor_mode_output_max_speed(loop->sys.motor.param) ||
			    ((point.flags & MOTOR_PVT_END) && point.vel != 0.0f) ||
			    (first ? ((point.flags != MOTOR_PVT_START && point.flags != (MOTOR_PVT_START | MOTOR_PVT_PRELOAD)) || point.seq != 0u || point.dt_ms != 0u ||
			              fabsf(loop->sys.motor.fb.vel) > MOTOR_PVT_START_MAX_SPEED ||
			              fabsf(point.pos - loop->sys.motor.fb.pos) > MOTOR_CSP_START_TOL_RAD) :
			             (point.dt_ms == 0u || (point.flags & MOTOR_PVT_PRELOAD))))
			{ ret = JM_ERR_OUT_OF_RANGE; goto done; }
			if (!first && ((point.flags & MOTOR_PVT_START) || link->state == MOTOR_CYCLIC_STOPPING))
			{ ret = JM_ERR_BUSY; goto done; }
			if (!motor_cyclic_pvt_segment_valid(link, &point, motor_mode_output_max_speed(loop->sys.motor.param)))
			{ ret = JM_ERR_OUT_OF_RANGE; goto done; }
			if (first)
			{
				/* The requested anchor checks freshness/coordinates. Start at
				 * measured position so quantization or a late feedback sample
				 * cannot introduce a position step before the first segment. */
				point.pos = loop->sys.motor.fb.pos;
				motor_cyclic_begin(link, &loop->sys, cmd, HAL_GetTick());
			}
			error = motor_cyclic_pvt_push(link, &point, HAL_GetTick());
			if (error)
			{
				motor_cyclic_stop(link, &loop->sys);
				if (!transition_mgr_on_stop(&loop->sys.trans_mgr, &loop->sys))
					top_fsm_switch(&loop->sys, TOP_FSM_READY);
				ret = error == 2u ? JM_ERR_BUSY : JM_ERR_OUT_OF_RANGE;
				goto done;
			}
			if (!first) goto done; /* append only; never restart mode transition */
			next.pos = point.pos;
			break;
		}

		/* 回零 {method:u8}: method=0 返回已有输出轴坐标 0，不改变 device_zero。
		 * 复用 PP 轨迹；速度取 motor_info PID169，加减速取已提交 PP 配置，
		 * 尚未配置 PP 时默认 1 rad/s²。索引/限位/硬停止找原点暂不支持。 */
		case JM_CMD_HOMING:
		{
			const motor_info_t *info = motor_info_storage_get();
			float speed, max_speed;
			if (info == NULL)
			{ ret = JM_ERR_STORAGE_NOT_INIT; goto done; }
			speed = info->blocks.advanced.homing_speed;
			max_speed = motor_mode_output_max_speed(motor_loop_get()->sys.motor.param);
			if (!app_float_is_finite(speed) || speed <= 0.0f ||
			    !app_float_is_finite(max_speed) || max_speed <= 0.0f)
			{ ret = JM_ERR_OUT_OF_RANGE; goto done; }
			next.pos = 0.0f;
			next.vel = (speed < max_speed) ? speed : max_speed;
			next.acc = s_profile_pp_valid ? s_profile_active.value[JM_PROFILE_PP_ACC] : 1.0f;
			next.dec = s_profile_pp_valid ? s_profile_active.value[JM_PROFILE_PP_DEC] : 1.0f;
			if (!app_float_is_finite(next.acc) || next.acc <= 0.0f ||
			    !app_float_is_finite(next.dec) || next.dec <= 0.0f)
			{ ret = JM_ERR_OUT_OF_RANGE; goto done; }
			next.jerk = 0.0f;
			next.pp_flags = 0u; /* 固定绝对零点 + 梯形，不能继承旧相对位移标志 */
			next.pp_seq++;
			next.vel_ff = next.torque = next.torque_ff = 0.0f;
			break;
		}

		/* PP: 8B 控制帧引用已提交的 0x5F 配置，UART/CAN 语义一致。 */
		case JM_CMD_PP:
		{
			uint8_t flags;
			uint16_t rev;
			if (len != JM_PP_PAYLOAD_LEN)
			{ ret = JM_ERR_LENGTH; goto done; }
			flags = pl[0];
			next.pos = jm_rd_f32(&pl[1]);
			rev = jm_rd_u16(&pl[5]);
			pp_short_seq = pl[7];
			if (!s_profile_pp_valid || rev == 0u || rev != s_profile_revision ||
			    pp_short_seq == 0u)
			{ ret = JM_ERR_STATE_DENY; goto done; }
			if (s_pp_last_seq_valid && pp_short_seq == s_pp_last_seq)
			{
				ret = (flags == s_pp_last_flags && next.pos == s_pp_last_pos)
				    ? JM_ERR_OK : JM_ERR_OUT_OF_RANGE;
				goto done; /* 重试同一相对位移不可再次规划 */
			}
			next.vel = s_profile_active.value[JM_PROFILE_PP_VEL];
			next.acc = s_profile_active.value[JM_PROFILE_PP_ACC];
			next.dec = s_profile_active.value[JM_PROFILE_PP_DEC];
			next.jerk = s_profile_active.value[JM_PROFILE_PP_JERK];
			pp_short = 1u;
			if ((flags & (uint8_t)~JM_PP_FLAG_MASK) != 0u ||
			    !app_float_is_finite(next.pos) || !app_float_is_finite(next.vel) ||
			    !app_float_is_finite(next.acc) || !app_float_is_finite(next.dec) ||
			    !app_float_is_finite(next.jerk) || next.vel <= 0.0f ||
			    next.acc <= 0.0f || next.dec <= 0.0f ||
			    ((flags & JM_PP_FLAG_S_CURVE) != 0u && next.jerk <= 0.0f))
			{ ret = JM_ERR_OUT_OF_RANGE; goto done; }
			next.pp_flags = flags;
			next.pp_seq++;
			break;
		}

		/* PV: 8B 用已配置 dec/电流上限；12/13B 旧格式保持；16B 增限值。 */
		case JM_CMD_PV:
			if (len != 8u && len != 12u && len != 13u && len != 16u)
			{ ret = JM_ERR_LENGTH; goto done; }
			next.vel = jm_rd_f32(&pl[0]);
			next.acc = jm_rd_f32(&pl[4]);
			next.dec = (len >= 12u) ? jm_rd_f32(&pl[8]) :
			           ((s_profile_active.value[JM_PROFILE_PV_DEC] > 0.0f) ?
			             s_profile_active.value[JM_PROFILE_PV_DEC] : next.acc);
			next.pv_current_lim = (len == 16u) ? jm_rd_f32(&pl[12]) :
			                      ((len == 8u) ? s_profile_active.value[JM_PROFILE_PV_CURRENT] : 0.0f);
			next.pv_curve = (len == 13u) ? pl[12] : MOTOR_PV_CURVE_TRAPEZOID;
			if (!app_float_is_finite(next.vel) || !app_float_is_finite(next.acc) ||
			    !app_float_is_finite(next.dec) || !app_float_is_finite(next.pv_current_lim) ||
			    next.pv_current_lim < 0.0f || next.acc <= 0.0f ||
			    next.dec <= 0.0f || next.pv_curve != MOTOR_PV_CURVE_TRAPEZOID)
			{ ret = JM_ERR_OUT_OF_RANGE; goto done; }
			break;

		/* PT: 8B(torque,slope)、12B(+current_lim)、16B(+vel_lim) */
		case JM_CMD_PT:
			if (len != 8u && len != 12u && len != 16u)
			{ ret = JM_ERR_LENGTH; goto done; }
			next.torque = jm_rd_f32(&pl[0]);
			next.pt_slope = jm_rd_f32(&pl[4]);
			next.pt_current_lim = (len >= 12u) ? jm_rd_f32(&pl[8]) :
			                          s_profile_active.value[JM_PROFILE_PT_CURRENT];
			next.pt_vel_lim = (len == 16u) ? jm_rd_f32(&pl[12]) :
			                      ((len == 8u) ? s_profile_active.value[JM_PROFILE_PT_VEL] : 0.0f);
			if (!app_float_is_finite(next.torque) || !app_float_is_finite(next.pt_slope) ||
			    !app_float_is_finite(next.pt_current_lim) || !app_float_is_finite(next.pt_vel_lim) ||
			    next.pt_current_lim < 0.0f || next.pt_vel_lim < 0.0f || next.pt_slope <= 0.0f)
			{ ret = JM_ERR_OUT_OF_RANGE; goto done; }
			break;

		/* JOG: dir:i8 + speed:f32，扩展可在线更新 acc/dec */
		case JM_CMD_JOG:
		{
			int8_t dir;
			float speed, acc = 0.0f, dec = 0.0f;
			if (len != JM_JOG_PAYLOAD_LEN && len != JM_JOG_EXT_PAYLOAD_LEN)
			{ ret = JM_ERR_LENGTH; goto done; }
			dir = (int8_t)pl[0];
			speed = jm_rd_f32(&pl[1]);
			if (len == JM_JOG_EXT_PAYLOAD_LEN)
			{
				acc = jm_rd_f32(&pl[5]);
				dec = jm_rd_f32(&pl[9]);
			}
			if (dir < -1 || dir > 1 || !app_float_is_finite(speed) ||
			    !app_float_is_finite(acc) || !app_float_is_finite(dec) || speed < 0.0f)
			{ ret = JM_ERR_OUT_OF_RANGE; goto done; }
			next.vel = (float)dir * speed;
			if (len == JM_JOG_PAYLOAD_LEN)
			{
				if (s_profile_active.value[JM_PROFILE_JOG_ACC] > 0.0f)
					next.jog_acc = s_profile_active.value[JM_PROFILE_JOG_ACC];
				if (s_profile_active.value[JM_PROFILE_JOG_DEC] > 0.0f)
					next.jog_dec = s_profile_active.value[JM_PROFILE_JOG_DEC];
			}
			if (acc > 0.0f) next.jog_acc = acc;
			if (dec > 0.0f) next.jog_dec = dec;
			break;
		}

		/* ---- 占空比 {duty}: 下游用 cmd.torque 作占空比目标 ---- */
		case JM_CMD_DUTY_CYCLE:
			if (len < 4)
			{
				ret = JM_ERR_LENGTH;
				goto done;
			}
			next.torque = jm_rd_f32(&pl[0]);
			break;

		/* ---- 零力模式 0x36: 无载荷, 电流环闭环 id=iq=0 ---- */
		case JM_CMD_ZERO_FORCE:
			break;

		/* ---- 被动恒转矩 0x60 {t_set:f32}: 制动转矩幅值, 方向跟随转速 ----
		 * 载荷写入 motor_ctrl_t.load_sim(独立于 motor_cmd_t 的模式专用指令),
		 * 已在临界区内, 直写满足单生产者单消费者无锁约定 */
		case JM_CMD_PASSIVE_TORQUE:
		{
			motor_ctrl_t *ctrl = &motor_loop_get()->sys.motor;
			float t_set;
			float peak_t;
			if (len < 4)
			{
				ret = JM_ERR_LENGTH;
				goto done;
			}
			t_set = jm_rd_f32(&pl[0]);
			peak_t = motor_mode_output_peak_torque(ctrl->param);
			if (!app_float_is_finite(t_set) || t_set < 0.0f || t_set > peak_t)
			{
				ret = JM_ERR_OUT_OF_RANGE;
				goto done;
			}
			ctrl->load_sim.t_set = t_set;
			break;
		}

		/* 标定启动: payload[0]=子模式；L5.1 payload[1]=方案(旧单字节默认3)。 */
		case JM_CMD_CALIB_LEVEL1:
		case JM_CMD_CALIB_LEVEL2:
		case JM_CMD_CALIB_LEVEL3:
		case JM_CMD_CALIB_LEVEL4:
		case JM_CMD_CALIB_LEVEL5:
		case JM_CMD_CALIB_LEVEL6:
		case JM_CMD_CALIB_LEVEL7:
		{
			if (len < 1)
			{
				ret = JM_ERR_LENGTH;
				goto done;
			}
			/* 速率限制: 0x90~0x96 CALIB 2s 间隔 (防并发启动) */
			if (!JM_RATE_CHECK(&s_last_tick_calib, JM_RATE_MIN_INTERVAL_CALIB_MS))
			{
				ret = JM_ERR_RATE_LIMIT;
				goto done;
			}

			uint8_t level = cmd - JM_CMD_CALIB_LEVEL1 + 1;
			uint8_t submode = pl[0];
			uint8_t method = 0u;
#if defined(USE_DEV_FLASH)
			/* Do not overwrite an unreviewed candidate, even from another client. */
			if (cogging_comp_review_pending()) { ret = JM_ERR_BUSY; goto done; }
#endif
			if (level == CALIB_LEVEL5_NONLINEAR && submode == CALIB_L5_COGGING)
			{
				method = len >= 2u ? pl[1] : CALIB_COG_VELOCITY;
				if (method < CALIB_COG_POSITION_CRAWL || method > CALIB_COG_VELOCITY)
				{ ret = JM_ERR_OUT_OF_RANGE; goto done; }
#if !CALIB_CFG_L5_COG_STATIC_ENABLE
				if (method == CALIB_COG_STATIC_POINT) { ret = JM_ERR_NOT_SUPPORTED; goto done; }
#endif
			}
			if (!calib_mgr_start_method(level, submode, method))
			{
				/* 区分失败原因：已在标定中 → BUSY，前置依赖未完成 → STATE_DENY，
				 * 其余（submode 越界/不支持）→ OUT_OF_RANGE */
				calib_status_t st = calib_mgr_get_status();
				if (st.state == CALIB_STATE_RUNNING)
				{
					ret = JM_ERR_CALIB_BUSY;
					goto done;
				} /* NACK(0x0A) 已在标定中 */
				if (st.fail_reason == CALIB_FAIL_DEP_NOT_MET)
				{
					ret = JM_ERR_STATE_DENY;
					goto done;
				} /* NACK(0x03) 前置标定未完成 */
				ret = JM_ERR_OUT_OF_RANGE; /* NACK(0x02) submode 不合法 */
				goto done;
			}
			break; /* 继续走 motor_loop_set_cmd 进入 CALIB 态 */
		}

		/* ---- 标定进度查询 0x97: 由 jm_proto.c dispatch 直接返回 8 字节详细状态 ACK,
	 *       不进入本函数, 此处不再处理 ---- */

		/* ---- 标定中止 0x98: 不切状态，直接返回 ---- */
		case JM_CMD_CALIB_ABORT:
		{
			calib_mgr_abort();
#if defined(USE_DEV_FLASH)
			(void)cogging_comp_review_prepare(0u);
#endif
			ret = JM_ERR_OK; /* ACK */
			goto done;
		}

		/* ---- 保存配置 0xB3: 与 0xE4 PARAM_SAVE 等价, 调用 app_param_save 写 Flash ---- */
		case JM_CMD_SAVE_CONFIG:
		{
			ret = app_param_save();
			goto done;
		}

		/* ---- 进入 Bootloader 0xB2: {magic:u32=0xB00710AD} 防误触(原不校验的隐患已修)
		 *      校验通过后走 motor_loop_set_cmd, 状态机 IDLE→BOOTLOADER ---- */
		case JM_CMD_ENTER_BOOTLOADER:
		{
			if (len < 4u || jm_rd_u32(&pl[0]) != JM_MAGIC_BOOTLOADER)
			{
				ret = JM_ERR_UNAUTHORIZED;
				goto done;
			}
			break;
		}

		/* ---- 其余模式(力控/轨迹/特殊/测试/诊断): 暂仅切状态 ----
		 * 这些模式的载荷由各自 run_*_control 处理逻辑后续接管; 当前先保证
		 * 模式切换可达。无法识别的码不在 0x00~0xB8 段(dispatch 已过滤)。*/
		default:
			break;
	}

	if (!app_float_is_finite(next.pos) || !app_float_is_finite(next.vel) || !app_float_is_finite(next.torque) || !app_float_is_finite(next.id) || !app_float_is_finite(next.iq) || !app_float_is_finite(next.kp) || !app_float_is_finite(next.kd) || !app_float_is_finite(next.torque_ff) || !app_float_is_finite(next.vel_ff))
	{
		ret = JM_ERR_OUT_OF_RANGE;
		goto done;
	}
	*mc = next;
	motor_loop_set_cmd((ctrl_mode_e)cmd);
	if ((cmd == JM_CMD_PVT || cmd == JM_CMD_ETHERCAT_CSP || cmd == JM_CMD_ETHERCAT_CSV || cmd == JM_CMD_ETHERCAT_CST) &&
	    (motor_loop_get()->sys.top_state != TOP_FSM_RUN || motor_loop_get()->sys.ctrl_mode != (ctrl_mode_e)cmd))
	{
		motor_cyclic_abort(&motor_loop_get()->cyclic_link, &motor_loop_get()->sys);
		ret = JM_ERR_STATE_DENY;
		goto done;
	}
	if (cmd == JM_CMD_HOMING)
		s_pp_last_seq_valid = 0u; /* 回零占用 PP 规划器后，旧 PP 重发不能吞掉模式接管 */
	if (cmd == JM_CMD_PP)
	{
		s_pp_last_seq_valid = pp_short;
		if (pp_short)
		{
			s_pp_last_seq = pp_short_seq;
			s_pp_last_flags = next.pp_flags;
			s_pp_last_pos = next.pos;
		}
	}
	if (cmd == JM_CMD_JOG)
	{
		motor_ctrl_t *ctrl = &motor_loop_get()->sys.motor;
		float ticks = (ctrl->dt > 0.0f) ?
		              ((float)JM_JOG_WATCHDOG_MS * 0.001f / ctrl->dt) : 0.0f;
		ctrl->jog_keepalive_ticks = (next.vel != 0.0f && ticks >= 1.0f && ticks < 1000000.0f)
		                            ? (uint32_t)ticks : 0u;
	}
	ret = JM_ERR_OK;

done:
	if (ret != JM_ERR_OK && motor_loop_get()->cyclic_link.need_handshake &&
	    motor_loop_get()->cyclic_link.mode == cmd)
		motor_cyclic_abort(&motor_loop_get()->cyclic_link, &motor_loop_get()->sys);
	__set_PRIMASK(primask);
	return ret;
}

/* ============================================================================
 *  1b) PID 理论估计: CMD 0xA0  ->  pid_autotune
 *      基于辨识参数(R/L)用零极点对消法计算三环PID, 写入 ControlParam_t,
 *      按 ring_select 自动设 source=AUTOTUNE 并 reload。仅 IDLE 态可执行。
 * ==========================================================================*/
/** @brief 按环选择执行理论整定，并将对应 PID 来源切为 AUTOTUNE。 */
static jm_err_e app_pid_autotune(uint8_t ring_select, float cur_bw, float vel_bw, float pos_bw,
                                 uint8_t *out_fail_reason)
{
	if (out_fail_reason != NULL)
	{
		*out_fail_reason = 0;
	}

	/* 速率限制: 0xA0 PID_AUTOTUNE 复用 CALIB 间隔 (2s, 防并发启动) */
	if (!JM_RATE_CHECK(&s_last_tick_calib, JM_RATE_MIN_INTERVAL_CALIB_MS))
		return JM_ERR_RATE_LIMIT;

	/* 状态检查: 仅 IDLE 态允许(并发安全) */
	if (motor_loop_get()->sys.top_state != TOP_FSM_IDLE)
	{
		if (out_fail_reason != NULL)
		{
			*out_fail_reason = 2; /* 非 IDLE 态 */
		}
		return JM_ERR_STATE_DENY;
	}

	/* ring_mask 范围检查: bit0=电流 bit1=速度 bit2=位置, 0=空选无效, >0x07=越界 */
	if (ring_select == 0 || ring_select > 0x07)
	{
		if (out_fail_reason != NULL)
		{
			*out_fail_reason = 3; /* 参数无效 */
		}
		return JM_ERR_OUT_OF_RANGE;
	}

	/* 事务性计算并写入 ControlParam_t（按 ring_mask 仅计算所选环）*/
#if defined(USE_DEV_FLASH)
	motor_info_t *info = motor_info_storage_get();
#else
	motor_info_t *info = NULL; /* 未启用 Flash 存储: autotune 无法获取辨识参数, 返回参数无效 */
#endif
	int ret = motor_pid_autotune_apply(info, ring_select, cur_bw, vel_bw, pos_bw);
	if (ret != 0)
	{
		if (out_fail_reason != NULL)
		{
			*out_fail_reason = (ret == -2) ? 1 : 3; /* 1=辨识未就绪, 3=参数无效 */
		}
		return JM_ERR_STATE_DENY;
	}

	/* 按 ring_mask 自动设 source=AUTOTUNE (位掩码: bit0=电流 bit1=速度 bit2=位置) */
	if (ring_select & 0x01)
	{
		motor_pid_set_source(PID_RING_CURRENT, PID_SOURCE_AUTOTUNE);
	}
	if (ring_select & 0x02)
	{
		motor_pid_set_source(PID_RING_VELOCITY, PID_SOURCE_AUTOTUNE);
	}
	if (ring_select & 0x04)
	{
		motor_pid_set_source(PID_RING_POSITION, PID_SOURCE_AUTOTUNE);
	}

	/* 立即 reload 到运行期 */
	motor_pid_reload();

	/* 不自动保存 Flash, 由上位机显式发 0xEA 固化 */
	return JM_ERR_OK;
}

/* ============================================================================
 *  1c) PID 来源切换: CMD 0xA1  ->  pid_source_set
 *      独立设置某环参数来源(默认/Flash/理论估计/调试), 立即 reload。
 *      IDLE/READY 态可执行；READY 态 PWM 为零且控制器每拍复位，可安全 reload。
 *      source=3(DEBUG) 不持久化到 pid_source_mask, 重启自动消失。
 * ==========================================================================*/
/** @brief 校验运行状态和来源选择，更新指定 PID 环来源并重新加载。 */
static jm_err_e app_pid_source_set(uint8_t ring_select, uint8_t source)
{
	/* RUN/CALIB/FAULT 等状态禁止切换；READY 态 PWM 为零，可安全 reload。 */
	top_fsm_e top_state = motor_loop_get()->sys.top_state;
	if (top_state != TOP_FSM_IDLE && top_state != TOP_FSM_READY)
	{
		return JM_ERR_STATE_DENY;
	}

	/* 参数范围检查: ring_select 0=电流 1=速度 2=位置, source 0~3 */
	if (ring_select > 2 || source > (uint8_t)PID_SOURCE_DEBUG)
	{
		return JM_ERR_OUT_OF_RANGE;
	}

	if (source == (uint8_t)PID_SOURCE_DEBUG)
		app_pid_debug_begin();
	/* 调用 PidManager API 设置 source */
	motor_pid_set_source((pid_ring_e)ring_select, (pid_source_e)source);
	app_pid_debug_touch();

	/* 同步写入 Flash 持久化字段 pid_source_mask（RAM，由 0xEA 固化）
	 * DEBUG 不持久化: 重启自动回 DEFAULT/FLASH/AUTOTUNE */
	if (source != (uint8_t)PID_SOURCE_DEBUG)
	{
#if defined(USE_DEV_FLASH)
		motor_info_t *info = motor_info_storage_get();
		uint32_t mask = info->blocks.control.pid_source_mask;
		mask = pid_source_to_mask(mask, (pid_ring_e)ring_select, (pid_source_e)source);
		info->blocks.control.pid_source_mask = mask;
#endif
		/* 未启用 Flash: source 切换仅影响 RAM 中的运行期 profile, 不持久化 */
	}

	/* 立即 reload 生效 */
	motor_pid_reload();
	if (source != (uint8_t)PID_SOURCE_DEBUG && motor_pid_get_source(PID_RING_CURRENT) != PID_SOURCE_DEBUG && motor_pid_get_source(PID_RING_VELOCITY) != PID_SOURCE_DEBUG && motor_pid_get_source(PID_RING_POSITION) != PID_SOURCE_DEBUG)
	{
		motor_observer_trace_stop();
		s_pid_debug.active = 0u; /* 用户主动退出 DEBUG，不触发超时回滚 */
	}

	return JM_ERR_OK;
}

/* ----------------------------------------------------------------------------
 *  1d) PID 来源查询: CMD 0xA2  ->  pid_source_get
 *      返回三环当前 source 状态 (3字节: cur/vel/pos)
 * ==========================================================================*/
/** @brief 读取电流、速度和位置三环的当前 PID 来源。 */
static jm_err_e app_pid_source_get(uint8_t *out_cur, uint8_t *out_vel, uint8_t *out_pos)
{
	if (out_cur == NULL || out_vel == NULL || out_pos == NULL)
	{
		return JM_ERR_OUT_OF_RANGE;
	}
	app_pid_debug_touch();
	*out_cur = (uint8_t)motor_pid_get_source(PID_RING_CURRENT);
	*out_vel = (uint8_t)motor_pid_get_source(PID_RING_VELOCITY);
	*out_pos = (uint8_t)motor_pid_get_source(PID_RING_POSITION);
	return JM_ERR_OK;
}

/* ----------------------------------------------------------------------------
 *  1c-2) 缓启动渐变配置读写: CMD 0xA3 -> smooth_cfg_set / CMD 0xA4 -> smooth_cfg_get
 *      写: 运行时 smooth_cfg 立即生效(下次渐变启动用新值) + 镜像 motor_info(0xEA固化)。
 *      读: 返回运行时实际生效值。参数 ID 见 jm_cmd_def.h JM_SMOOTH_PID_*。
 * ==========================================================================*/

/* param_id → motor_info softstart PID 映射（镜像写用）
 * v1.12: thresh×6/fallback 参数已从 motor_info 删除, 仅保留 0x00~0x06 七项 */
static const uint16_t s_smooth_pid_to_info[7] = {
	MOTOR_INFO_PID_SOFTSTART_ENABLE,		 /* 0x00 */
	MOTOR_INFO_PID_SOFTSTART_SHAPE,			 /* 0x01 */
	MOTOR_INFO_PID_SOFTSTART_DURATION,		 /* 0x02 */
	MOTOR_INFO_PID_SOFTSTART_POS_RATE,		 /* 0x03 */
	MOTOR_INFO_PID_SOFTSTART_VEL_RATE,		 /* 0x04 */
	MOTOR_INFO_PID_SOFTSTART_TORQUE_RATE,	 /* 0x05 */
	MOTOR_INFO_PID_SOFTSTART_CURRENT_RATE	 /* 0x06 */
};

/** @brief 按参数 ID 解码并更新参考平滑配置。 */
static jm_err_e app_smooth_cfg_set(uint8_t param_id, const uint8_t value4[4])
{
	/* v1.12: softstart thresh(0x07~0x0C)/fallback(0x0D) 已从 motor_info 删除,
	 * 写入返回 BAD_PARAM_ID; 运行时阈值回落编译期默认。 */
	if (value4 == NULL || param_id > JM_SMOOTH_PID_CURRENT_RATE)
		return JM_ERR_BAD_PARAM_ID;

	uint32_t u32;
	float f32;
	memcpy(&u32, value4, 4);
	memcpy(&f32, value4, 4);

	/* 值校验 */
	switch (param_id)
	{
		case JM_SMOOTH_PID_ENABLE:
		case JM_SMOOTH_PID_SHAPE:
			if (u32 > 1u)
				return JM_ERR_OUT_OF_RANGE;
			break;
		case JM_SMOOTH_PID_DURATION:
			if (u32 == 0u || u32 > 1000000u)
				return JM_ERR_OUT_OF_RANGE;
			break;
		default: /* rate 字段: f32 非负有限值 */
			if (!isfinite(f32) || f32 < 0.0f)
				return JM_ERR_OUT_OF_RANGE;
			break;
	}

	/* 镜像写 motor_info（含范围校验）+ 置 valid 标志 */
#if defined(USE_DEV_FLASH)
	if (motor_info_dispatch_write(s_smooth_pid_to_info[param_id],
								  motor_info_storage_get(), value4, 4) != 0)
		return JM_ERR_OUT_OF_RANGE;
	motor_info_storage_get()->blocks.advanced.softstart_valid = 1u;
	/* 从镜像全量应用到运行时（与启动加载同一函数，保证语义一致） */
	transition_mgr_apply_softstart(&motor_loop_get()->sys.trans_mgr,
									motor_info_storage_get());
#else
	/* 无持久化设备：仅写运行时主数据 */
	ref_smooth_cfg_t *cfg = &motor_loop_get()->sys.trans_mgr.smooth_cfg;
	switch (param_id)
	{
		case JM_SMOOTH_PID_ENABLE:
			cfg->enable = (u32 != 0u);
			break;
		case JM_SMOOTH_PID_SHAPE:
			cfg->shape = (u32 != 0u) ? TRANSITION_SHAPE_SCURVE : TRANSITION_SHAPE_LINEAR;
			break;
		case JM_SMOOTH_PID_DURATION:
			cfg->smooth_duration = u32;
			break;
		case JM_SMOOTH_PID_POS_RATE:
			cfg->pos_rate = f32;
			break;
		case JM_SMOOTH_PID_VEL_RATE:
			cfg->vel_rate = f32;
			break;
		case JM_SMOOTH_PID_TORQUE_RATE:
			cfg->torque_rate = f32;
			break;
		case JM_SMOOTH_PID_CURRENT_RATE:
			cfg->current_rate = f32;
			break;
		default:
			return JM_ERR_BAD_PARAM_ID;
	}
#endif
	return JM_ERR_OK;
}

/** @brief 按参数 ID 返回当前参考平滑配置的小端值及长度。 */
static jm_err_e app_smooth_cfg_get(uint8_t param_id, uint8_t *out_value, uint16_t *out_len)
{
	if (out_value == NULL || out_len == NULL)
		return JM_ERR_OUT_OF_RANGE;

	const ref_smooth_cfg_t *cfg = &motor_loop_get()->sys.trans_mgr.smooth_cfg;

	if (param_id == JM_SMOOTH_PID_ALL)
	{
		/* 整块 52B: enable+shape+rsv2+duration+rate[4]+thresh[6]+fallback */
		uint8_t *p = out_value;
		p[0] = cfg->enable ? 1u : 0u;
		p[1] = (cfg->shape == TRANSITION_SHAPE_SCURVE) ? 1u : 0u;
		p[2] = 0u;
		p[3] = 0u;
		p += 4;
		memcpy(p, &cfg->smooth_duration, 4);
		p += 4;
		memcpy(p, &cfg->pos_rate, 4);
		p += 4;
		memcpy(p, &cfg->vel_rate, 4);
		p += 4;
		memcpy(p, &cfg->torque_rate, 4);
		p += 4;
		memcpy(p, &cfg->current_rate, 4);
		p += 4;
		memcpy(p, &cfg->pos_thresh, 4);
		p += 4;
		memcpy(p, &cfg->vel_thresh, 4);
		p += 4;
		memcpy(p, &cfg->torque_thresh, 4);
		p += 4;
		memcpy(p, &cfg->current_thresh, 4);
		p += 4;
		memcpy(p, &cfg->voltage_thresh, 4);
		p += 4;
		memcpy(p, &cfg->duty_thresh, 4);
		p += 4;
		memcpy(p, &g_run_state_trans_count, 4);
		*out_len = 52u;
		return JM_ERR_OK;
	}

	if (param_id > JM_SMOOTH_PID_MODE_SW_FALLBACK)
		return JM_ERR_BAD_PARAM_ID;

	uint32_t u32;
	float f32;
	switch (param_id)
	{
		case JM_SMOOTH_PID_ENABLE:
			u32 = cfg->enable ? 1u : 0u;
			memcpy(out_value, &u32, 4);
			break;
		case JM_SMOOTH_PID_SHAPE:
			u32 = (cfg->shape == TRANSITION_SHAPE_SCURVE) ? 1u : 0u;
			memcpy(out_value, &u32, 4);
			break;
		case JM_SMOOTH_PID_DURATION:
			memcpy(out_value, &cfg->smooth_duration, 4);
			break;
		case JM_SMOOTH_PID_POS_RATE:
			f32 = cfg->pos_rate;
			memcpy(out_value, &f32, 4);
			break;
		case JM_SMOOTH_PID_VEL_RATE:
			f32 = cfg->vel_rate;
			memcpy(out_value, &f32, 4);
			break;
		case JM_SMOOTH_PID_TORQUE_RATE:
			f32 = cfg->torque_rate;
			memcpy(out_value, &f32, 4);
			break;
		case JM_SMOOTH_PID_CURRENT_RATE:
			f32 = cfg->current_rate;
			memcpy(out_value, &f32, 4);
			break;
		case JM_SMOOTH_PID_POS_THRESH:
			f32 = cfg->pos_thresh;
			memcpy(out_value, &f32, 4);
			break;
		case JM_SMOOTH_PID_VEL_THRESH:
			f32 = cfg->vel_thresh;
			memcpy(out_value, &f32, 4);
			break;
		case JM_SMOOTH_PID_TORQUE_THRESH:
			f32 = cfg->torque_thresh;
			memcpy(out_value, &f32, 4);
			break;
		case JM_SMOOTH_PID_CURRENT_THRESH:
			f32 = cfg->current_thresh;
			memcpy(out_value, &f32, 4);
			break;
		case JM_SMOOTH_PID_VOLTAGE_THRESH:
			f32 = cfg->voltage_thresh;
			memcpy(out_value, &f32, 4);
			break;
		case JM_SMOOTH_PID_DUTY_THRESH:
			f32 = cfg->duty_thresh;
			memcpy(out_value, &f32, 4);
			break;
		case JM_SMOOTH_PID_MODE_SW_FALLBACK:
			memcpy(out_value, &g_run_state_trans_count, 4);
			break;
		default:
			return JM_ERR_BAD_PARAM_ID;
	}
	*out_len = 4u;
	return JM_ERR_OK;
}

/* ----------------------------------------------------------------------------
 *  1e) PID 参数实时写: CMD 0xA5  ->  pid_param_set
 *      仅 DEBUG source 下允许写, 直接写 s_motor_pid_profiles, ISR 下一拍生效。
 *      ring: 0=D轴 1=Q轴 2=速度 3=位置
 *      param_type: 1=kp 2=ki 3=kd 4=output_limit 5=integral_limit 6=output_filter_alpha 7=flags
 * ==========================================================================*/
/** @brief 按 PID 环选择允许的输出上限，电流/速度/位置环分别为 V/A/rad/s。 */
static float app_pid_output_limit(uint8_t ring)
{
	const motor_param_t *p = &usr.motor_param[M1];
	if (ring <= 1u)
		return p->motor_base.rated_voltage;
	if (ring == 2u)
		return p->motor_base.peak_current;
	/* The position PID emits motor-side velocity after boundary conversion. */
	return p->motor_base.max_speed;
}

/** @brief 复位指定 PID 环的运行状态，避免修改参数后沿用旧积分。 */
static void app_pid_reset_runtime(uint8_t ring)
{
	uint32_t primask = __get_PRIMASK();
	__disable_irq();
	if (ring == 0u)
		motor_pid_profile_reset_state(&motor_loop_get()->current.pid_id);
	else if (ring == 1u)
		motor_pid_profile_reset_state(&motor_loop_get()->current.pid_iq);
	else if (ring == 2u)
	{
		motor_pid_profile_reset_state(&motor_loop_get()->cascade.pid_vel);
		cascade_control_reset_torque_speed(&motor_loop_get()->cascade);
	}
	else
		motor_pid_profile_reset_state(&motor_loop_get()->cascade.pid_pos);
	__set_PRIMASK(primask);
}

/** @brief 在允许的运行状态更新单项或整批 PID 参数，并同步控制配置。 */
static jm_err_e app_pid_param_set(uint8_t ring, uint8_t param_type,
                                  const uint8_t *value, uint16_t value_len)
{
	if (value == NULL || ring > 3u)
	{
		return JM_ERR_OUT_OF_RANGE;
	}

	/* 检查对应环是否处于 DEBUG 模式 */
	pid_ring_e src_ring;
	if (ring <= 1)
		src_ring = PID_RING_CURRENT; /* D轴/Q轴 → 电流环 */
	else if (ring == 2)
		src_ring = PID_RING_VELOCITY;
	else
		src_ring = PID_RING_POSITION;

	if (motor_pid_get_source(src_ring) != PID_SOURCE_DEBUG)
	{
		return JM_ERR_STATE_DENY;
	}

	if (param_type == 0u)
	{
		if (motor_pid_profile_apply_batch(ring, value, value_len,
		                                  app_pid_output_limit(ring))
		    != 0)
			return JM_ERR_OUT_OF_RANGE;
	}
	else
	{
		uint8_t entry[6];
		if (param_type > 7u || value_len != 4u)
			return JM_ERR_OUT_OF_RANGE;
		entry[0] = 1u;
		entry[1] = param_type;
		memcpy(&entry[2], value, 4u);
		if (motor_pid_profile_apply_batch(ring, entry, sizeof(entry),
		                                  app_pid_output_limit(ring))
		    != 0)
			return JM_ERR_OUT_OF_RANGE;
	}
	app_pid_debug_touch();
	app_pid_reset_runtime(ring);
	return JM_ERR_OK;
}

/* ----------------------------------------------------------------------------
 *  1f) PID 参数实时读: CMD 0xA6  ->  pid_param_get
 *      随时可读, 返回当前 profile 中的值 (4字节)。
 * ==========================================================================*/
/** @brief 按环和字段类型读取当前 PID 配置的小端值。 */
static jm_err_e app_pid_param_get(uint8_t ring, uint8_t param_type, uint8_t *out_value4)
{
	if (out_value4 == NULL || ring > 3 || param_type < 1 || param_type > 7)
	{
		return JM_ERR_OUT_OF_RANGE;
	}

	if (motor_pid_profile_get_param(ring, param_type, out_value4) != 0)
	{
		return JM_ERR_OUT_OF_RANGE;
	}

	return JM_ERR_OK;
}

/* ============================================================================
 *  2) 反馈/状态: CMD 0xC0~0xC8 / 0xD2  ->  get_feedback
 *     从运行时快照 usr.motor_state[M1] 单向读取, 不触碰控制层内部结构。
 * ==========================================================================*/
/** @brief 读取实时反馈(供绑定层主动上报遥测复用, 与 ops.get_feedback 同源) */
jm_err_e jm_app_get_feedback(jm_feedback_t *fb)
{
	const motor_state_t *m = &usr.motor_state[M1];
	motor_observer_snapshot_t obs;
	int obs_ok;

	if (fb == NULL)
	{
		return JM_ERR_STATE_DENY;
	}

	obs_ok = motor_observer_snapshot_read(&obs);
	/* 控制目标、dq与三相电流必须同拍，不能在快照读取后混读实时 DataHub。 */
	if (obs_ok == 0)
	{
		fb->pos = obs.pos;
		fb->vel = obs.vel;
		fb->pos_ref = obs.pos_ref;
		fb->vel_ref = obs.vel_ref;
		fb->id = obs.id;
		fb->iq = obs.iq;
		fb->id_ref = obs.id_ref;
		fb->iq_ref = obs.iq_ref;
		fb->ia = obs.ia;
		fb->ib = obs.ib;
		fb->ic = obs.ic;
	}
	else
	{
		/* 启动早期或快照重试失败时，也不能被发布中断拆开三相读取。 */
		uint32_t primask = __get_PRIMASK();
		__disable_irq();
		fb->pos = m->motion.position_rad;
		fb->vel = m->motion.velocity_rad_s;
		fb->pos_ref = m->setpoint.pos_rad;
		fb->vel_ref = m->setpoint.velocity_rad_s;
		fb->id = m->electrical.id_meas;
		fb->iq = m->electrical.iq_meas;
		fb->id_ref = m->setpoint.current_id;
		fb->iq_ref = m->setpoint.current_iq;
		fb->ia = m->electrical.ia;
		fb->ib = m->electrical.ib;
		fb->ic = m->electrical.ic;
		__set_PRIMASK(primask);
	}
	fb->torque = m->power.torque_est; /* 输出端力矩 Nm(估算) */
	fb->vbus = m->power.v_bus;              /* 母线电压 V */
	fb->ibus = m->power.i_bus;              /* 母线电流 A */
#if (MOTOR_LOOP_ENABLE_DEV_DRIVER) && defined(USE_DEV_POWER_MONITOR)
	/* 合成电流遥测单独平滑；DataHub 快速值仍供故障检测使用。
	 * READ_BUS 和周期遥测共用本反馈，电流与功率始终来自同一估算。 */
	if (dev_power_monitor_has_channel(PM_CH_IBUS_SYNTH))
		fb->ibus = dev_power_monitor.ibus_telemetry;
#endif
	fb->temp_fet = m->thermal.temp_fet;     /* 功率管温度 ℃ */
	fb->temp_motor = m->thermal.temp_motor; /* 电机温度 ℃ */
	fb->multiturn = m->motion.multiturn;    /* 多圈计数(整圈,带符号) -> UI"多圈计数" */
	fb->single = m->motion.single_turn_rad; /* 单圈机械角 rad [0,2π) -> UI"机械角度"(转°)/电角度计算源 */
	/* 返回锁存故障，避免瞬态条件消失后 FAULT 状态仍在但上位机显示无故障。 */
	fb->fault_mask = m->fault.fault_latched;
	fb->warn_mask = m->fault.warn_mask; /* 警告掩码 */
	fb->top_fsm = (uint8_t)m->top_state;
	fb->run_state = (uint8_t)m->run_state;
	fb->ctrl_mode = (uint8_t)m->ctrl_mode;
	fb->enable = m->enable_motor ? 1u : 0u;
	return JM_ERR_OK;
}

/** @brief 从公共反馈入口取得协议所需实时状态。 */
static jm_err_e app_get_feedback(jm_feedback_t *fb)
{
	return jm_app_get_feedback(fb);
}

/* ============================================================================
 *  3) 参数读写: CMD 0xE0~0xE5  ->  param_read / param_write / param_save / param_reset
 *     param_id 与 joint_motor_param_index.csv 一一对应。用偏移表把 param_id 映射到
 *     motor_param_t 内的字段(类型+偏移+字节数), 读写直接按内存小端拷贝。
 *     (Cortex-M 小端, 与协议小端一致, 无需逐字段转换。)
 * ==========================================================================*/

typedef struct
{
	uint16_t offset; /* 字段在 motor_param_t 内的字节偏移 */
	uint8_t type;    /* jm_param_type_e */
	uint8_t size;    /* 字段字节数 */
} param_desc_t;

/* 子结构字段 -> 全局偏移; size 由类型决定, 避免与 type 不一致 */
#define PT_SZ(t) ((t) == JM_PT_U8 || (t) == JM_PT_I8 ? 1 : (t) == JM_PT_U16 || (t) == JM_PT_I16 ? 2  \
	                                                   : (t) == JM_PT_STR                       ? 16 \
	                                                                                            : 4)

#define PARAM_ENT(grp, subtype, field, ptype)                                \
	{                                                                        \
		(uint16_t)(offsetof(motor_param_t, grp) + offsetof(subtype, field)), \
		(uint8_t)(ptype), (uint8_t)PT_SZ(ptype)}

/* 索引即 param_id(0~89), 顺序严格对齐 joint_motor_param_index.csv。 */
static const param_desc_t s_param_tbl[MOTOR_PARAM_PARAM_COUNT] = {
	/* 0~1 实例标识 */
	PARAM_ENT(motor_instance, motor_instance_t, motor_id, JM_PT_U8),
	PARAM_ENT(motor_instance, motor_instance_t, motor_name, JM_PT_STR),
	/* 2~19 电机本体 */
	PARAM_ENT(motor_base, motor_base_t, r, JM_PT_F32),
	PARAM_ENT(motor_base, motor_base_t, ld, JM_PT_F32),
	PARAM_ENT(motor_base, motor_base_t, lq, JM_PT_F32),
	PARAM_ENT(motor_base, motor_base_t, flux, JM_PT_F32),
	PARAM_ENT(motor_base, motor_base_t, kt, JM_PT_F32),
	PARAM_ENT(motor_base, motor_base_t, pole_pairs, JM_PT_U8),
	PARAM_ENT(motor_base, motor_base_t, rated_current, JM_PT_F32),
	PARAM_ENT(motor_base, motor_base_t, peak_current, JM_PT_F32),
	PARAM_ENT(motor_base, motor_base_t, max_speed, JM_PT_F32),
	PARAM_ENT(motor_base, motor_base_t, dead_time_ns, JM_PT_F32),
	PARAM_ENT(motor_base, motor_base_t, rated_voltage, JM_PT_F32),
	PARAM_ENT(motor_base, motor_base_t, rated_speed_rpm, JM_PT_F32),
	PARAM_ENT(motor_base, motor_base_t, rated_torque, JM_PT_F32),
	PARAM_ENT(motor_base, motor_base_t, peak_torque, JM_PT_F32),
	PARAM_ENT(motor_base, motor_base_t, inertia, JM_PT_F32),
	PARAM_ENT(motor_base, motor_base_t, ke, JM_PT_F32),
	PARAM_ENT(motor_base, motor_base_t, pwm_freq_hz, JM_PT_U32),
	PARAM_ENT(motor_base, motor_base_t, foc_freq_hz, JM_PT_U32),
	/* 20~23 减速器 */
	PARAM_ENT(gearbox_param, gearbox_param_t, gear_ratio, JM_PT_F32),
	PARAM_ENT(gearbox_param, gearbox_param_t, gear_efficiency, JM_PT_F32),
	PARAM_ENT(gearbox_param, gearbox_param_t, output_torque_const, JM_PT_F32),
	PARAM_ENT(gearbox_param, gearbox_param_t, gear_backlash, JM_PT_F32),
	/* 24~31 编码器 */
	PARAM_ENT(encoder_param, encoder_param_t, enc_lines, JM_PT_U32),
	PARAM_ENT(encoder_param, encoder_param_t, enc_direction, JM_PT_I8),
	PARAM_ENT(encoder_param, encoder_param_t, enc_offset, JM_PT_F32),
	PARAM_ENT(encoder_param, encoder_param_t, elec_angle_bias, JM_PT_F32),
	PARAM_ENT(encoder_param, encoder_param_t, pos_filter_alpha, JM_PT_F32),
	PARAM_ENT(encoder_param, encoder_param_t, enc_type, JM_PT_U8),
	PARAM_ENT(encoder_param, encoder_param_t, enc_auto_calib, JM_PT_U8),
	PARAM_ENT(encoder_param, encoder_param_t, speed_obs_gain, JM_PT_F32),
	/* 32~35 位置限位 */
	PARAM_ENT(position_limit, position_limit_t, multiturn_enable, JM_PT_U8),
	PARAM_ENT(position_limit, position_limit_t, pos_min_limit, JM_PT_F32),
	PARAM_ENT(position_limit, position_limit_t, pos_max_limit, JM_PT_F32),
	PARAM_ENT(position_limit, position_limit_t, limit_sw_enable, JM_PT_U8),
	/* 36~40 回零 */
	PARAM_ENT(homing_param, homing_param_t, homing_method, JM_PT_U8),
	PARAM_ENT(homing_param, homing_param_t, homing_speed_fast, JM_PT_F32),
	PARAM_ENT(homing_param, homing_param_t, homing_speed_slow, JM_PT_F32),
	PARAM_ENT(homing_param, homing_param_t, homing_offset, JM_PT_F32),
	PARAM_ENT(homing_param, homing_param_t, homing_current, JM_PT_F32),
	/* 41~55 电流环 */
	PARAM_ENT(current_loop, current_loop_t, current_kp_d, JM_PT_F32),
	PARAM_ENT(current_loop, current_loop_t, current_ki_d, JM_PT_F32),
	PARAM_ENT(current_loop, current_loop_t, current_kp_q, JM_PT_F32),
	PARAM_ENT(current_loop, current_loop_t, current_ki_q, JM_PT_F32),
	PARAM_ENT(current_loop, current_loop_t, current_integral_limit, JM_PT_F32),
	PARAM_ENT(current_loop, current_loop_t, decoupling_gain, JM_PT_F32),
	PARAM_ENT(current_loop, current_loop_t, deadtime_comp_v, JM_PT_F32),
	PARAM_ENT(current_loop, current_loop_t, pwm_max_duty, JM_PT_F32),
	PARAM_ENT(current_loop, current_loop_t, current_bandwidth_hz, JM_PT_F32),
	PARAM_ENT(current_loop, current_loop_t, current_filter_alpha, JM_PT_F32),
	PARAM_ENT(current_loop, current_loop_t, d_feedforward_gain, JM_PT_F32),
	PARAM_ENT(current_loop, current_loop_t, q_feedforward_gain, JM_PT_F32),
	PARAM_ENT(current_loop, current_loop_t, decouple_algo, JM_PT_U8),
	PARAM_ENT(current_loop, current_loop_t, bemf_ff_enable, JM_PT_U8),
	PARAM_ENT(current_loop, current_loop_t, deadtime_comp_enable, JM_PT_U8),
	/* 57~72 位置速度环 */
	PARAM_ENT(position_loop, position_loop_t, speed_kp, JM_PT_F32),
	PARAM_ENT(position_loop, position_loop_t, speed_ki, JM_PT_F32),
	PARAM_ENT(position_loop, position_loop_t, speed_integral_limit, JM_PT_F32),
	PARAM_ENT(position_loop, position_loop_t, velocity_ff_gain, JM_PT_F32),
	PARAM_ENT(position_loop, position_loop_t, accel_ff_gain, JM_PT_F32),
	PARAM_ENT(position_loop, position_loop_t, position_kp, JM_PT_F32),
	PARAM_ENT(position_loop, position_loop_t, position_integral_limit, JM_PT_F32),
	PARAM_ENT(position_loop, position_loop_t, friction_coulomb, JM_PT_F32),
	PARAM_ENT(position_loop, position_loop_t, friction_viscous, JM_PT_F32),
	PARAM_ENT(position_loop, position_loop_t, notch_freq_hz, JM_PT_F32),
	PARAM_ENT(position_loop, position_loop_t, notch_width_hz, JM_PT_F32),
	PARAM_ENT(position_loop, position_loop_t, notch_depth_db, JM_PT_F32),
	PARAM_ENT(position_loop, position_loop_t, notch_enable, JM_PT_U8),
	PARAM_ENT(position_loop, position_loop_t, speed_bandwidth_hz, JM_PT_F32),
	PARAM_ENT(position_loop, position_loop_t, speed_filter_alpha, JM_PT_F32),
	PARAM_ENT(position_loop, position_loop_t, position_bandwidth_hz, JM_PT_F32),
	/* 72~74 阻抗控制 */
	PARAM_ENT(impedance_ctrl, impedance_ctrl_t, impedance_kp, JM_PT_F32),
	PARAM_ENT(impedance_ctrl, impedance_ctrl_t, impedance_kd, JM_PT_F32),
	PARAM_ENT(impedance_ctrl, impedance_ctrl_t, iq_max, JM_PT_F32),
	/* 75~77 热模型 */
	PARAM_ENT(thermal_model, thermal_model_t, thermal_resistance, JM_PT_F32),
	PARAM_ENT(thermal_model, thermal_model_t, thermal_time_const, JM_PT_F32),
	PARAM_ENT(thermal_model, thermal_model_t, derating_temp_start, JM_PT_F32),
	/* 78~83 保护(旧 83/84 过温/欠温参数已删除, 温度保护迁移至 FaultParam 块) */
	PARAM_ENT(protection_param, protection_param_t, protect_over_current, JM_PT_F32),
	PARAM_ENT(protection_param, protection_param_t, protect_over_voltage, JM_PT_F32),
	PARAM_ENT(protection_param, protection_param_t, protect_under_voltage, JM_PT_F32),
	PARAM_ENT(protection_param, protection_param_t, protect_over_speed, JM_PT_F32),
	PARAM_ENT(protection_param, protection_param_t, protect_pos_error, JM_PT_I32),
	PARAM_ENT(protection_param, protection_param_t, protect_enable, JM_PT_U32),
	/* 84 负载模拟 */
	PARAM_ENT(load_sim_param, load_sim_param_t, load_sim_dead_zone_rad_s, JM_PT_F32),
	/* 85~89 只读诊断，不属于 motor_info 掉电配置。 */
	PARAM_ENT(cogging_diag, cogging_diagnostics_t, cogging_comp_crc32, JM_PT_U32),
	PARAM_ENT(cogging_diag, cogging_diagnostics_t, cogging_comp_mode, JM_PT_U32),
	PARAM_ENT(cogging_diag, cogging_diagnostics_t, cogging_comp_rms_ma, JM_PT_U32),
	PARAM_ENT(cogging_diag, cogging_diagnostics_t, cogging_comp_asym_ma, JM_PT_U32),
	PARAM_ENT(cogging_diag, cogging_diagnostics_t, cogging_comp_status, JM_PT_U32),
};

static bool app_param_readonly(uint16_t pid)
{
	return pid >= MOTOR_PARAM_PID_COGGING_COMP_CRC32 && pid <= MOTOR_PARAM_PID_COGGING_COMP_STATUS;
}

/** @brief 按运行参数 ID 读取类型、长度及小端字段值。 */
static jm_err_e app_param_read(uint16_t param_id, uint8_t *value,
                               uint8_t *out_type, uint8_t *out_len)
{
	const param_desc_t *d;
	const uint8_t *base = (const uint8_t *)&usr.motor_param[M1];

	if (param_id >= MOTOR_PARAM_PARAM_COUNT)
	{
		return JM_ERR_BAD_PARAM_ID;
	}
	if (app_param_readonly(param_id)) motor_profile_sync_cogging_diagnostics(&usr.motor_param[M1]);
	d = &s_param_tbl[param_id];
	memcpy(value, base + d->offset, d->size); /* 内存即小端, 直接拷出 */
	*out_type = d->type;
	*out_len = d->size;
	return JM_ERR_OK;
}

/** @brief 取得用于事务校验的运行参数副本。 */
static void app_param_snapshot(motor_param_t *shadow)
{
	uint32_t primask = __get_PRIMASK();
	__disable_irq();
	memcpy(shadow, &usr.motor_param[M1], sizeof(*shadow));
	__set_PRIMASK(primask);
}

/** @brief 校验候选运行参数后在临界区提交，并同步控制配置。 */
static jm_err_e app_param_commit(const motor_param_t *shadow)
{
	motor_loop_t *m = motor_loop_get();
	const motor_param_t *old = &usr.motor_param[M1];
	bool enc_changed, coord_changed, eff_changed;
	float zero;
	uint32_t primask = __get_PRIMASK();
	__disable_irq();
	enc_changed = shadow->encoder_param.enc_offset != old->encoder_param.enc_offset ||
		shadow->encoder_param.enc_direction != old->encoder_param.enc_direction;
	coord_changed = enc_changed || shadow->gearbox_param.gear_ratio != old->gearbox_param.gear_ratio;
	eff_changed = shadow->gearbox_param.gear_efficiency != old->gearbox_param.gear_efficiency;
	zero = m->position.zero;
	if (shadow->gearbox_param.gear_ratio != old->gearbox_param.gear_ratio)
	{
		zero *= m->position.gear_ratio / shadow->gearbox_param.gear_ratio;
		if (m->position.configured && !app_float_is_finite(zero))
		{
			__set_PRIMASK(primask);
			return JM_ERR_OUT_OF_RANGE;
		}
	}
	if (m->position_config_busy)
	{
		__set_PRIMASK(primask);
		return JM_ERR_BUSY;
	}
	if (coord_changed || eff_changed)
	{
		jm_err_e e = app_position_idle_check();
		if (e != JM_ERR_OK)
		{
			__set_PRIMASK(primask);
			return e;
		}
	}
	memcpy(&usr.motor_param[M1], shadow, sizeof(*shadow));
#if defined(USE_DEV_FLASH)
	if (coord_changed || eff_changed)
	{
		motor_info_t *info = motor_info_storage_get();
		info->blocks.motor_calib.gear_ratio = shadow->gearbox_param.gear_ratio;
		info->blocks.motor_calib.gear_efficiency = shadow->gearbox_param.gear_efficiency;
		info->blocks.motor_calib.enc_offset = shadow->encoder_param.enc_offset;
		info->blocks.motor_calib.enc_direction = shadow->encoder_param.enc_direction;
		info->blocks.device.device_zero = zero;
	}
#endif
	if (enc_changed)
	{
		int8_t dir = shadow->encoder_param.enc_direction ? shadow->encoder_param.enc_direction : 1;
		if (m->motor.encoder.set_offset != NULL)
			m->motor.encoder.set_offset(&m->motor.encoder, shadow->encoder_param.enc_offset);
		if (m->motor.encoder.set_dir != NULL)
			m->motor.encoder.set_dir(&m->motor.encoder, dir);
		m->position.ready = false;
	}
	if (coord_changed)
	{
		bool saved = m->position.saved && shadow->gearbox_param.gear_ratio == m->position.gear_ratio;
		motor_loop_position_reload(shadow->gearbox_param.gear_ratio, zero, m->position.zero_reference, saved);
#if defined(USE_DEV_FLASH)
		motor_info_storage_get()->blocks.device.device_zero = m->position.zero;
#endif
		s_pp_last_seq_valid = 0u;
	}
	__set_PRIMASK(primask);
	return JM_ERR_OK;
}

/** @brief 校验单项参数类型及长度，在候选副本上修改后提交。 */
static jm_err_e app_param_write(uint16_t param_id, const uint8_t *value, uint8_t len)
{
	const param_desc_t *d;
	motor_param_t shadow;
	uint8_t *base;

	/* 速率限制: 0xE1 PARAM_WRITE 100ms 间隔 */
	if (!JM_RATE_CHECK(&s_last_tick_param_write, JM_RATE_MIN_INTERVAL_PARAM_WRITE_MS))
		return JM_ERR_RATE_LIMIT;
	/* 鉴权: 量产期启用时, 前 4 字节为令牌 */
	if (!JM_AUTH_CHECK(value, len))
		return JM_ERR_UNAUTHORIZED;
	JM_AUTH_SKIP(value, len); /* 鉴权通过, 跳过令牌 */

	if (param_id >= MOTOR_PARAM_PARAM_COUNT)
	{
		return JM_ERR_BAD_PARAM_ID;
	}
	if (app_param_readonly(param_id)) return JM_ERR_READ_ONLY;
	d = &s_param_tbl[param_id];
	app_param_snapshot(&shadow);
	base = (uint8_t *)&shadow;
	/* 字符串允许短于 16(截断存入), 其余类型长度须精确匹配 */
	if (d->type == JM_PT_STR)
	{
		if (len == 0u || len > d->size)
			return JM_ERR_LENGTH;
		memset(base + d->offset, 0, d->size);
		memcpy(base + d->offset, value, len);
	}
	else
	{
		if (len != d->size)
			return JM_ERR_LENGTH;
		memcpy(base + d->offset, value, len);
	}
	if (motor_param_validate(&shadow) != 0)
		return JM_ERR_OUT_OF_RANGE;
	return app_param_commit(&shadow);
}

/* 默认参数持久化: 弱实现, 仅做范围校验, 不落 Flash。
 * 接入 Flash 驱动后在驱动层提供同名强符号即可覆盖。*/
#if defined(__GNUC__) || defined(__clang__)
__attribute__((weak))
#elif defined(__CC_ARM) || defined(__ARMCC_VERSION)
__weak
#endif
/** @brief 参数持久化钩子(可由 Flash 驱动层实现以提供真正掉电保存) */
int jm_app_param_storage_save(const motor_param_t *cfg)
{
	return motor_param_validate(cfg); /* 0=全部通过, 否则首个越界 param_id(>0) */
}

/** @brief 校验当前运行参数并调用持久化钩子，存储失败映射为协议错误。 */
static jm_err_e app_param_save(void)
{
	/* 速率限制: 0xE4 PARAM_SAVE 1s 间隔 (防 Flash 频繁擦写) */
	if (!JM_RATE_CHECK(&s_last_tick_param_save, JM_RATE_MIN_INTERVAL_PARAM_SAVE_MS))
		return JM_ERR_RATE_LIMIT;

	int rc = jm_app_param_storage_save(&usr.motor_param[M1]);
	if (rc == 0)
	{
		return JM_ERR_OK;
	}
	/* 校验越界(>0) -> 越界; 负值(如 -EINVAL) 或写失败 -> Flash 失败 */
	return (rc > 0) ? JM_ERR_OUT_OF_RANGE : JM_ERR_FLASH;
}

/** @brief 恢复指定运行参数或全部参数的默认值，并提交候选配置。 */
static jm_err_e app_param_reset(uint16_t param_id)
{
	motor_param_t def;
	motor_param_t shadow;

	/* 0xFFFF: 全部恢复默认 */
	if (param_id == 0xFFFFu)
	{
		motor_param_init(&def);
		motor_profile_apply_param(&def);
		return app_param_commit(&def);
	}
	if (param_id >= MOTOR_PARAM_PARAM_COUNT)
	{
		return JM_ERR_BAD_PARAM_ID;
	}
	if (app_param_readonly(param_id)) return JM_ERR_READ_ONLY;
	/* 单参数恢复: 取默认实例对应字段覆盖当前值 */
	if (motor_param_init(&def) != 0)
	{
		return JM_ERR_FLASH;
	}
	motor_profile_apply_param(&def);
	app_param_snapshot(&shadow);
	{
		const param_desc_t *d = &s_param_tbl[param_id];
		uint8_t *dst = (uint8_t *)&shadow + d->offset;
		const uint8_t *src = (const uint8_t *)&def + d->offset;
		memcpy(dst, src, d->size);
	}
	return app_param_commit(&shadow);
}

/* ---- 批量读参数 0xE2: 复用 s_param_tbl, 按 [type:u8][value] 顺序打包 ----
 * 应答体布局: [start_id:u16][count:u8][[type:u8][value]...] (count 为实际读到的个数,
 * 越界或超单帧容量时截断; 主机据每个 type 的字节数顺序解析至帧尾)。*/
/** @brief 按连续运行参数 ID 打包类型及字段值，容量不足时截断读取。 */
static jm_err_e app_param_read_bulk(uint16_t start_id, uint16_t count,
                                    uint8_t *out, uint16_t *out_len)
{
	const uint8_t *base = (const uint8_t *)&usr.motor_param[M1];
	uint16_t n = 0;
	uint16_t i;
	uint8_t actual = 0;

	if (start_id >= MOTOR_PARAM_PARAM_COUNT)
	{
		return JM_ERR_BAD_PARAM_ID;
	}
	motor_profile_sync_cogging_diagnostics(&usr.motor_param[M1]);
	/* 头部: start_id(2) + count(1), count 字节稍后回填 */
	jm_wr_u16(&out[0], start_id);
	n = 3;

	for (i = 0; i < count; i++)
	{
		uint16_t pid = (uint16_t)(start_id + i);
		const param_desc_t *d;
		/* 越界则提前结束, 返回实际读到的个数 */
		if (pid >= MOTOR_PARAM_PARAM_COUNT)
		{
			break;
		}
		/* 预留 type(1) + 最大 value(STR=16); 超单帧容量则截断 */
		if ((uint32_t)n + 1u + 16u > JM_PAYLOAD_MAX)
		{
			break;
		}
		d = &s_param_tbl[pid];
		out[n++] = d->type;
		memcpy(&out[n], base + d->offset, d->size);
		n += d->size;
		actual++;
	}
	out[2] = actual; /* 回填实际参数个数 */
	*out_len = n;
	return JM_ERR_OK;
}

/* ---- 批量写参数 0xE3: values 为按参数表类型逐个拼接的原始字节 ----
 * 每个值长度由 (start_id+i) 的类型决定(字符串亦按完整 size=16); 不足则 LENGTH。
 * 参数 ID、长度或范围校验失败时不提交副本；全部通过后一次提交整批运行参数。*/
/** @brief 在运行参数副本上完成整批解码和校验，全部通过后提交。 */
static jm_err_e app_param_write_bulk(uint16_t start_id, uint16_t count,
                                     const uint8_t *values, uint16_t len)
{
	motor_param_t shadow;
	uint8_t *base;
	uint16_t off = 0;
	uint16_t i;

	if (values == NULL && len != 0u)
		return JM_ERR_LENGTH;
	app_param_snapshot(&shadow);
	base = (uint8_t *)&shadow;

	for (i = 0; i < count; i++)
	{
		uint16_t pid = (uint16_t)(start_id + i);
		const param_desc_t *d;
		if (pid >= MOTOR_PARAM_PARAM_COUNT)
		{
			return JM_ERR_BAD_PARAM_ID;
		}
		if (app_param_readonly(pid)) return JM_ERR_READ_ONLY;
		d = &s_param_tbl[pid];
		if ((uint32_t)off + d->size > len)
		{
			return JM_ERR_LENGTH;
		}
		memcpy(base + d->offset, &values[off], d->size);
		off += d->size;
	}
	if (off != len)
		return JM_ERR_LENGTH;
	if (motor_param_validate(&shadow) != 0)
		return JM_ERR_OUT_OF_RANGE;
	return app_param_commit(&shadow);
}

/* ============================================================================
 *  4) 设备信息: CMD 0xD0/0xD1  ->  get_dev_info / get_dev_name
 * ==========================================================================*/

/* 版本号打包: [major][minor][patch][build] -> u32(高位在前) */
#define JM_VER_PACK(maj, min, pat, bld) \
	(((uint32_t)(maj) << 24) | ((uint32_t)(min) << 16) | ((uint32_t)(pat) << 8) | (uint32_t)(bld))

/** @brief 读取硬件版本、固件版本和 96 位 MCU UID。 */
static jm_err_e app_get_dev_info(uint32_t *hw_ver, uint32_t *fw_ver, uint8_t uid[12])
{
#if defined(JM_OTA_CE)
	*hw_ver = jm_ota_app_identity.hardware_version;
	*fw_ver = jm_ota_app_identity.app_version;
#else
	*hw_ver = JM_VER_PACK(HW_VERSION_MAJOR, HW_VERSION_MINOR, HW_VERSION_PATCH, HW_VERSION_BUILD);
	*fw_ver = JM_VER_PACK(APP_VERSION_MAJOR, APP_VERSION_MINOR, APP_VERSION_PATCH, APP_VERSION_BUILD);
#endif
	memcpy(uid, usr.sys.info.device_uid, sizeof(usr.sys.info.device_uid));
	return JM_ERR_OK;
}

/** @brief 取得编译配置中的设备名称字符串。 */
static const char *app_get_dev_name(void)
{
	const char *name = (&usr.motor_param[M1])->motor_instance.motor_name;
	if (name == NULL || name[0] == '\0')
	{
		return "JointMotor"; /* 未命名时给默认名 */
	}
	return name;
}

/* ============================================================================
 *  5) 同步遥测订阅: CMD 0xCB  ->  set_telemetry
 *     存上报总开关/订阅掩码/周期, 供绑定层(串口/CAN 周期帧)读取后自行打包上报。
 *     enable=1 启动周期上报, enable=0 停止; 数据帧 0xCA 周期主动推送, 不逐帧应答。
 * ==========================================================================*/
static uint8_t s_tlm_enable = 0u;     /* 周期上报总开关: 0=停止, 1=启动 */
static uint16_t s_tlm_mask = 0xFFFFu; /* 默认订阅全部组 */
static uint16_t s_tlm_period_ms = 0u; /* 0 表示沿用绑定层默认周期 */

/** @brief 更新遥测使能、订阅位掩码及发送周期。 */
static jm_err_e app_set_telemetry(uint8_t enable, uint16_t mask, uint16_t period_ms)
{
	const uint16_t supported_mask = (uint16_t)(JM_TLM_POS_VEL | JM_TLM_DQ | JM_TLM_PHASE | JM_TLM_BUS | JM_TLM_TEMP | JM_TLM_MULTITURN | JM_TLM_TORQUE | JM_TLM_FAULT | JM_TLM_STATE | JM_TLM_DEBUG | JM_TLM_CURRENT_TARGET | JM_TLM_MOTION_TARGET | JM_TLM_CYCLIC);
	if ((mask & (uint16_t)~supported_mask) != 0u)
	{
		return JM_ERR_OUT_OF_RANGE;
	}
	if (enable && mask == 0u)
	{
		mask = supported_mask;
	}
	s_tlm_enable = enable ? 1u : 0u;
	s_tlm_mask = mask;
	if (period_ms != 0u)
	{
		s_tlm_period_ms = period_ms;
	}
	return JM_ERR_OK;
}

/** @brief 周期遥测上报总开关(SET_TELEMETRY 0xCB 的 enable 字段写入) */
uint8_t jm_app_telemetry_enabled(void)
{
	return s_tlm_enable;
}

/** @brief 当前遥测订阅掩码(SET_TELEMETRY 0xCB 写入), 0 表示订阅全部 */
uint16_t jm_app_telemetry_mask(void)
{
	return s_tlm_mask;
}

/** @brief 当前遥测上报周期(ms, SET_TELEMETRY 0xCB 写入), 0 表示沿用默认 */
uint16_t jm_app_telemetry_period_ms(void)
{
	return s_tlm_period_ms;
}

/* ============================================================================
 *  6) 调试通道: CMD 0xC9  ->  get_debug
 *     直接读 jm_dbg[JM_DBG_CH](任意处可写的观测点), 与 0xCA 遥测 DEBUG 组同源。
 * ==========================================================================*/
/** @brief 读取调试浮点通道，输出数量不超过调用方提供的容量。 */
static jm_err_e app_get_debug(float *out, uint8_t *out_count, uint8_t max_count)
{
#if JM_DEBUG_DWT_ISR_TRACE
	dev_dwt_isr_trace_export(jm_dbg);
#endif
	uint8_t i;
	uint8_t cnt = JM_DBG_CH;

	if (cnt > max_count)
	{
		cnt = max_count;
	}
	for (i = 0; i < cnt; i++)
	{
		out[i] = jm_dbg[i];
	}
	*out_count = cnt;
	return JM_ERR_OK;
}

/** @brief 校验 TRACE 配置并启停观测会话，返回实际采样配置。 */
static jm_err_e app_trace_config(uint8_t enable, uint16_t session_id,
                                 uint32_t channel_mask, uint32_t rate_hz, uint8_t packet_samples,
                                 uint8_t flags, uint8_t *out, uint16_t *out_len)
{
	const motor_loop_t *loop = motor_loop_get();
	motor_observer_trace_status_t status;
	(void)flags;
	if (out == NULL || out_len == NULL || loop->current.dt <= 0.0f)
		return JM_ERR_STATE_DENY;
	if (!enable)
	{
#if (JM_ENABLE_BODE_SWEEP == 1)
		if (motor_sweep_is_active(&motor_loop_get()->sys.motor))
			return JM_ERR_BUSY;
#endif
		motor_observer_trace_stop();
		*out_len = 0u;
		return JM_ERR_OK;
	}
	if (motor_observer_trace_is_busy()
#if (JM_ENABLE_BODE_SWEEP == 1)
	    || motor_sweep_is_active(&motor_loop_get()->sys.motor)
#endif
	)
		return JM_ERR_BUSY;
	if (motor_observer_trace_start(channel_mask, rate_hz, packet_samples,
	                               1.0f / loop->current.dt, session_id, &status, NULL)
	    != 0)
		return motor_observer_trace_is_busy() ? JM_ERR_BUSY : JM_ERR_OUT_OF_RANGE;
	jm_wr_u16(&out[0], status.session_id);
	jm_wr_u32(&out[2], status.actual_rate_hz);
	out[6] = status.packet_samples;
	jm_wr_u16(&out[7], status.buffer_capacity);
	*out_len = 9u;
	return JM_ERR_OK;
}

/** @brief TRACE 通信服务从环形缓冲取一批数据。返回 JM_ERR_STATE_DENY 表示当前无完整数据包。 */
jm_err_e jm_app_trace_pop(uint8_t *out, uint16_t *out_len)
{
	return (motor_observer_trace_pop(out, out_len) == 0) ? JM_ERR_OK : JM_ERR_STATE_DENY;
}

#if defined(JM_ENABLE_PHASE_CURRENT_CAPTURE) && JM_ENABLE_PHASE_CURRENT_CAPTURE
/* 0xBB v1: 10B 状态头，READ 后附一拍 84B，字段按声明顺序小端编码。 */
static void app_pack_phase_capture_row(uint8_t *out, const motor_phase_capture_row_t *row)
{
	unsigned i;
	jm_wr_u32(out, row->control_tick);
	jm_wr_u16(out + 4, row->sample_flags);
	jm_wr_u16(out + 6, row->adc_read_tick);
	for (i = 0u; i < 3u; ++i)
	{
		unsigned shift = 2u * i;
		jm_wr_u16(out + 8 + shift, row->adc[i]);
		jm_wr_u16(out + 14 + shift, row->offset[i]);
		jm_wr_u16(out + 20 + shift, row->ccr_before[i]);
		jm_wr_u16(out + 26 + shift, row->ccr_after[i]);
		jm_wr_u16(out + 32 + shift, row->ccr_required[i]);
		jm_wr_u16(out + 38 + shift, row->ccr_submitted[i]);
	}
	jm_wr_f32(out + 44, row->id_ref);
	jm_wr_f32(out + 48, row->id);
	jm_wr_f32(out + 52, row->iq_ref);
	jm_wr_f32(out + 56, row->iq);
	jm_wr_f32(out + 60, row->electrical_angle_rad);
	jm_wr_f32(out + 64, row->vel_ref);
	jm_wr_f32(out + 68, row->vel);
	jm_wr_f32(out + 72, row->ud);
	jm_wr_f32(out + 76, row->uq);
	jm_wr_f32(out + 80, row->vbus);
}

static jm_err_e app_phase_current_capture(const uint8_t *payload, uint16_t len,
		uint8_t *out, uint16_t *out_len)
{
	static const uint8_t request_lengths[] = {1u, 3u, 3u, 4u};
	motor_phase_capture_status_t status;
	motor_phase_capture_row_t row;
	uint16_t token = 0u, period_us = 0u;
	uint8_t op, index = UINT8_MAX;
	int result;
	if (len == 0u)
		return JM_ERR_LENGTH;
	op = payload[0];
	if (op > MOTOR_PHASE_CAPTURE_READ)
		return JM_ERR_OUT_OF_RANGE;
	if (len != request_lengths[op])
		return JM_ERR_LENGTH;
	if (op != MOTOR_PHASE_CAPTURE_STATUS)
		token = jm_rd_u16(payload + 1);
	if (op == MOTOR_PHASE_CAPTURE_READ)
		index = payload[3];
	if (op == MOTOR_PHASE_CAPTURE_ARM)
	{
		float dt = motor_loop_get()->current.dt;
		if (dt <= 0.0f)
			return JM_ERR_STATE_DENY;
		period_us = (uint16_t)(dt * 1000000.0f + 0.5f);
	}
	result = motor_observer_phase_capture(op, token, index, period_us, &status, &row);
	if (result == MOTOR_PHASE_CAPTURE_BUSY)
		return JM_ERR_BUSY;
	if (result == MOTOR_PHASE_CAPTURE_STATE)
		return JM_ERR_STATE_DENY;
	if (result == MOTOR_PHASE_CAPTURE_RANGE)
		return JM_ERR_OUT_OF_RANGE;
	*out_len = 10u;
	out[0] = (uint8_t)(op | 0x80u);
	out[1] = 1u;
	out[2] = status.state;
	out[3] = status.count;
	out[4] = status.trigger_index;
	out[5] = index;
	jm_wr_u16(out + 6, status.token);
	jm_wr_u16(out + 8, status.period_us);
	if (op == MOTOR_PHASE_CAPTURE_READ)
	{
		app_pack_phase_capture_row(out + 10, &row);
		*out_len += 84u;
	}
	return JM_ERR_OK;
}
#endif

/* ============================================================================
 *  7) CAN 管理: CMD 0xF0/0xF1  ->  set_can_id / set_baudrate
 *     CAN ID 原子写入 motor_info Flash, 由 CAN 绑定层在下次启动时加载。
 * ==========================================================================*/
/** @brief 在 IDLE 状态校验新 CAN 地址，持久化成功后更新链路地址。 */
static jm_err_e app_set_can_id(uint8_t new_id)
{
	if (motor_loop_get()->sys.top_state != TOP_FSM_IDLE)
		return JM_ERR_STATE_DENY;
	/* Flash 写命令使用 1s 限流, 防止反复改地址损耗存储寿命。 */
	if (!JM_RATE_CHECK(&s_last_tick_motor_info_s, JM_RATE_MIN_INTERVAL_MOTOR_INFO_S_MS))
		return JM_ERR_RATE_LIMIT;
	/* 鉴权: 由 dispatch 层在 payload 前缀校验 (若启用), 本层不处理 */

#if defined(USE_DEV_FLASH)
	{
		motor_info_t *cfg = motor_info_storage_get();
		uint32_t old_id;
		motor_info_storage_status_t rc;

		if (cfg == NULL)
			return JM_ERR_FLASH;
		old_id = cfg->blocks.device.can_id;
		if (motor_info_write_u32(cfg, MOTOR_INFO_PID_CAN_ID, new_id) != 0)
			return JM_ERR_OUT_OF_RANGE;

		rc = jm_app_motor_info_storage_save(cfg, MOTORINFO_SAVE_FLAG_FLASH);
		if (rc == MOTOR_INFO_STORAGE_OK)
			return JM_ERR_OK;

		/* 保存失败时恢复运行期配置; CAN 协议和硬件过滤器始终保持旧地址。 */
		(void)motor_info_write_u32(cfg, MOTOR_INFO_PID_CAN_ID, old_id);
		if (rc == MOTOR_INFO_STORAGE_ERR_FLASH_WRITE)
			return JM_ERR_FLASH_WRITE;
		if (rc == MOTOR_INFO_STORAGE_ERR_FLASH_VERIFY)
			return JM_ERR_FLASH_VERIFY;
		if (rc == MOTOR_INFO_STORAGE_ERR_SAVE_LIMIT)
			return JM_ERR_SAVE_LIMIT;
		if (rc == MOTOR_INFO_STORAGE_ERR_EEPROM_WRITE)
			return JM_ERR_EEPROM_WRITE;
		if (rc == MOTOR_INFO_STORAGE_ERR_EEPROM_VERIFY)
			return JM_ERR_EEPROM_VERIFY;
		return (rc > 0) ? JM_ERR_OUT_OF_RANGE : JM_ERR_FLASH;
	}
#else
	(void)new_id;
	return JM_ERR_UNSUPPORTED;
#endif
}

/** @brief 请求状态灯进行指定时长的物理识别指示。 */
static jm_err_e app_identify_can_device(uint8_t duration_100ms)
{
#if defined(USE_DEV_LED) || defined(USE_DEV_RGB_LED)
	led_manager_identify((uint32_t)duration_100ms * 100u);
	return JM_ERR_OK;
#else
	(void)duration_100ms;
	return JM_ERR_UNSUPPORTED;
#endif
}

/** @brief 对波特率设置请求限频并应答；当前不改变底层串口配置。 */
static jm_err_e app_set_baudrate(uint8_t baud_code)
{
	/* 速率限制: 0xF1 SET_BAUDRATE 复用 PARAM_WRITE 间隔 */
	if (!JM_RATE_CHECK(&s_last_tick_param_write, JM_RATE_MIN_INTERVAL_PARAM_WRITE_MS))
		return JM_ERR_RATE_LIMIT;

	(void)baud_code;
	return JM_ERR_OK;
}

/**
 * @brief 0xF3 SET_FD_MODE: 切换 CAN FD 运行期模式(纯软件操作, 不重新初始化 FDCAN 外设)。
 * - CAN 模式(USE_DEV_COMMUN_CAN): 调用 jm_proto_can_set_fd_mode, 同步 dev_commun_can.use_fd_runtime
 * - UART 模式或未启用 CAN: 返回 cap=0
 * ACK 时序: jm_proto_can_set_fd_mode 在 c->use_fd_runtime 写入后立即返回,
 * 但 ACK 由 can_emit_payload 用旧模式发出(因 ACK 在 dispatch 中设置 reply 后才发送,
 * 而 jm_can_tx 读取的是已切换后的 use_fd_runtime)。
 * 为保证"ACK 用旧模式发出", 这里在调用 set_fd_mode 前先记录 ack_enable,
 * 然后延迟到 ACK 发送完成后再切换 —— 但当前架构 ACK 发送在 dispatch 返回后,
 * 无法在 ACK 发送后回调。简化: 双方都遵循"收到 ACK 后切换自身模式",
 * 切换瞬间收发模式短暂不一致由 FD 控制器硬件兼容性兜底(FD 控制器可收经典帧)。
 */
static jm_err_e app_set_fd_mode(uint8_t enable, uint8_t *out_ack_enable, uint8_t *out_cap)
{
	if (out_ack_enable == NULL || out_cap == NULL)
	{
		return JM_ERR_BAD_PARAM_ID;
	}

#if defined(USE_DEV_COMMUN_CAN)
	{
		uint8_t cap = jm_proto_can_set_fd_mode(&dev_commun_can.jm, enable);
		/* 同步设备层镜像(供 jm_can_tx/on_rx_msg 读取) */
		dev_commun_can.use_fd_runtime = (enable && cap) ? 1u : 0u;
		*out_cap = cap;
		*out_ack_enable = (enable && cap) ? 1u : 0u;
		return JM_ERR_OK;
	}
#else
	/* UART 模式: 无 CAN FD 能力 */
	*out_cap = 0u;
	*out_ack_enable = 0u;
	return JM_ERR_OK;
#endif
}

/* ============================================================================
 *  8) 电机配置(motor_info)读写: CMD 0xE6~0xEB
 *     与 0xE0-0xE5 的运行时参数(motor_param_t)独立, 面向 Flash/EEPROM 持久化
 *     的硬件配置/校准数据。帧内 value 固定 4 字节, 由 motor_info_dispatch
 *     按字段类型(u8/i8/u16/i16/u32/i32/f32)自动转换。
 *     全局 g_motor_info 实例由 motor_info_storage 模块封装持有:
 *       - motor_info_storage_init() 上电自动加载(默认+Flash+profile)
 *       - motor_info_storage_get() 返回已初始化的句柄
 * ==========================================================================*/

/* motor_info 持久化: 弱实现仅做范围校验, 不落盘(EEPROM/Flash)。
 * 接入存储驱动后在驱动层提供同名强符号覆盖(类比 jm_app_param_storage_save)。
 * flags: MOTORINFO_SAVE_FLAG_* 位, 弱实现忽略。
 * 返回值类型 motor_info_storage_status_t：0=成功, >0=越界 param_id, <0=系统错误。
 * 未启用 USE_DEV_FLASH 时本弱符号不编译: 0xE6-0xEB 整组命令在 ops 表中置 NULL,
 * jm_proto_dispatch 已对 ops->motor_info_xxx 做 NULL 检查并返回 NACK(UNSUPPORT)。*/
#if defined(USE_DEV_FLASH)
#if defined(__GNUC__) || defined(__clang__)
__attribute__((weak))
#elif defined(__CC_ARM) || defined(__ARMCC_VERSION)
__weak
#endif
/** @brief 提供 motor_info 固化弱钩子；默认只校验，真实存储由同名强实现覆盖。 */
motor_info_storage_status_t jm_app_motor_info_storage_save(const motor_info_t *cfg, uint32_t flags)
{
	(void)flags;
	return (motor_info_storage_status_t)motor_info_validate(cfg); /* 0=全部通过, 否则首个越界 param_id(>0) */
}
#endif                                                            /* USE_DEV_FLASH */

/** @brief dispatch 返回码 -> jm_err_e */
static jm_err_e mi_dispatch_to_err(int rc)
{
	switch (rc)
	{
		case MOTOR_INFO_DISPATCH_OK:
			return JM_ERR_OK;
		case MOTOR_INFO_DISPATCH_E_BAD_ID:
			return JM_ERR_BAD_PARAM_ID;
		case MOTOR_INFO_DISPATCH_E_BOUNDS:
			return JM_ERR_OUT_OF_RANGE;
		case MOTOR_INFO_DISPATCH_E_RO:
			return JM_ERR_READ_ONLY;
		default:
			return JM_ERR_FLASH;
	}
}

/* ---- 0xE6-0xEC motor_info 命令组: 仅在启用 USE_DEV_FLASH 时提供实现,
 *      未启用时本组函数不编译, s_app_ops 表对应字段置 NULL,
 *      jm_proto_dispatch 对 ops->motor_info_xxx 已做 NULL 检查并返回 NACK。---- */
#if defined(USE_DEV_FLASH)

/**
 * @brief motor_info 写线程与电流环 ISR 并发运行；补偿参数成组更新时暂时屏蔽
 * 中断，避免 ISR 看到新旧字段混合的配置。
 */
static void app_motor_info_sync_control(void)
{
	uint32_t primask = __get_PRIMASK();
	__disable_irq();
	motor_profile_sync_control_to_param(&usr.motor_param[M1], motor_info_storage_get());
	__set_PRIMASK(primask);
}

/**
 * @brief motor_info 的板级标定字段也被电流环直接读取；E7/E9/EB 热修改后
 * 立即镜像到 motor_param，保证自动死区补偿不必等到下次重启。
 */
static void app_motor_info_sync_timing(void)
{
	const motor_info_t *info = motor_info_storage_get();
	if (info == NULL)
		return;

	uint32_t primask = __get_PRIMASK();
	__disable_irq();
	usr.motor_param[M1].motor_base.pwm_freq_hz =
		(info->blocks.motor_calib.pwm_freq_hz != 0U)
			? info->blocks.motor_calib.pwm_freq_hz : MOTOR_PROFILE_PWM_FREQ_HZ;
	usr.motor_param[M1].motor_base.dead_time_ns =
		(info->blocks.motor_calib.dead_time_ns > 0.0f)
			? info->blocks.motor_calib.dead_time_ns : MOTOR_PROFILE_DEAD_TIME_NS;
	__set_PRIMASK(primask);
}

/* ---- 0xE6 读单个电机配置 ---- */
/** @brief 按 motor_info 参数 ID 读取字段类型、长度及小端值。 */
static jm_err_e app_motor_info_read(uint16_t param_id, uint8_t *value4,
                                    uint8_t *out_type, uint8_t *out_len)
{
	int rc = motor_info_dispatch_read(param_id, motor_info_storage_get(),
	                                  value4, out_type, out_len);
	return mi_dispatch_to_err(rc);
}

/** @brief 判断 motor_info 参数是否影响设备坐标，供写入/重置入口统一热同步。 */
static bool app_position_info_pid(uint16_t pid)
{
	return pid == MOTOR_INFO_PID_DEVICE_ZERO || pid == MOTOR_INFO_PID_GEAR_RATIO ||
		pid == MOTOR_INFO_PID_GEAR_EFFICIENCY || pid == MOTOR_INFO_PID_ENC_OFFSET || pid == MOTOR_INFO_PID_ENC_DIRECTION;
}

/**
 * @brief 将 motor_info 坐标参数同步到运行期，不执行持久化。
 * @param pid 已写入/重置的参数 ID；编码器参数变化时重建单圈原点。
 * @note 保留配置零位，稳定后按新参数直接计算位置，不强制重新设零。
 */
static void app_position_sync_info(uint16_t pid)
{
	motor_info_t *info = motor_info_storage_get();
	motor_loop_t *m = motor_loop_get();
	uint32_t primask = __get_PRIMASK();
	__disable_irq();
	usr.motor_param[M1].gearbox_param.gear_efficiency = info->blocks.motor_calib.gear_efficiency;
	if (pid == MOTOR_INFO_PID_GEAR_EFFICIENCY)
	{
		__set_PRIMASK(primask);
		return;
	}
	usr.motor_param[M1].gearbox_param.gear_ratio = info->blocks.motor_calib.gear_ratio;
	if (pid == MOTOR_INFO_PID_DEVICE_ZERO)
		info->blocks.device.device_zero_reference = m->position.source == MOTOR_POSITION_SOURCE_ABSOLUTE ?
			MOTOR_POSITION_REF_ABSOLUTE : MOTOR_POSITION_REF_SINGLE_TURN;
	else if (pid == MOTOR_INFO_PID_GEAR_RATIO)
		info->blocks.device.device_zero = m->position.zero *
			(m->position.gear_ratio / info->blocks.motor_calib.gear_ratio);
	if (pid == MOTOR_INFO_PID_ENC_OFFSET || pid == MOTOR_INFO_PID_ENC_DIRECTION)
	{
		m->position.ready = false;
		usr.motor_param[M1].encoder_param.enc_offset = info->blocks.motor_calib.enc_offset;
		usr.motor_param[M1].encoder_param.enc_direction = (int8_t)info->blocks.motor_calib.enc_direction;
		if (m->motor.encoder.set_offset != NULL)
			m->motor.encoder.set_offset(&m->motor.encoder, info->blocks.motor_calib.enc_offset);
		if (m->motor.encoder.set_dir != NULL)
			m->motor.encoder.set_dir(&m->motor.encoder,
				info->blocks.motor_calib.enc_direction ? (int8_t)info->blocks.motor_calib.enc_direction : 1);
	}
	motor_loop_position_reload(info->blocks.motor_calib.gear_ratio,
		info->blocks.device.device_zero, info->blocks.device.device_zero_reference, false);
	if (m->position.configured)
		info->blocks.device.device_zero = m->position.zero;
	s_pp_last_seq_valid = 0u;
	__set_PRIMASK(primask);
}

/* ---- 0xE7 写单个电机配置(RAM, 需 0xEA 固化) ---- */
/** @brief 识别本次写入是否涉及已有故障分级阈值。 */
static bool app_motor_info_fault_pid(uint16_t pid)
{
	return pid >= MOTOR_INFO_PID_OV_MID_V && pid <= MOTOR_INFO_PID_TEMP_UNDER_D;
}

/** @brief 已有保护阈值写入、批量写入和恢复默认后立即同步，回差使用程序宏。 */
static void app_motor_info_sync_fault_cfg(void)
{
#if defined(JM_BOARD_V1) || defined(JM_BOARD_V2) || defined(JM_BOARD_SFOC_V2)
	uint32_t primask = __get_PRIMASK();
	__disable_irq();
	motor_profile_sync_fault_cfg_reload(motor_info_storage_get());
	__set_PRIMASK(primask);
#endif
}

/** @brief 校验 motor_info 单项写入，并同步相关控制及坐标状态。 */
static jm_err_e app_motor_info_write(uint16_t param_id, const uint8_t *value4, uint8_t len)
{
	if (motor_loop_get()->position_config_busy)
		return JM_ERR_BUSY;
	/* 速率限制: 0xE7 MOTOR_INFO_WRITE 100ms 间隔 */
	if (!JM_RATE_CHECK(&s_last_tick_motor_info_w, JM_RATE_MIN_INTERVAL_MOTOR_INFO_W_MS))
		return JM_ERR_RATE_LIMIT;

	/* v1.12: value 长度必须与参数类型严格一致(1/2/4/8B) */
	uint8_t psize = 0;
	if (motor_info_param_size(param_id, &psize) != MOTOR_INFO_DISPATCH_OK ||
		len != psize)
		return JM_ERR_LENGTH;
	if (app_position_info_pid(param_id))
	{
		jm_err_e e = app_position_idle_check();
		if (e != JM_ERR_OK)
			return e;
		if ((param_id == MOTOR_INFO_PID_DEVICE_ZERO || param_id == MOTOR_INFO_PID_GEAR_RATIO ||
			param_id == MOTOR_INFO_PID_GEAR_EFFICIENCY || param_id == MOTOR_INFO_PID_ENC_OFFSET) && !app_float_is_finite(jm_rd_f32(value4)))
			return JM_ERR_OUT_OF_RANGE;
		if (param_id == MOTOR_INFO_PID_GEAR_RATIO && motor_loop_get()->position.configured &&
			!app_float_is_finite(motor_loop_get()->position.zero *
			(motor_loop_get()->position.gear_ratio / jm_rd_f32(value4))))
			return JM_ERR_OUT_OF_RANGE;
	}

	int rc = motor_info_dispatch_write(param_id, motor_info_storage_get(), value4, len);
	if (rc != MOTOR_INFO_DISPATCH_OK)
		return mi_dispatch_to_err(rc);
	if (app_position_info_pid(param_id))
		app_position_sync_info(param_id);
	if (app_motor_info_fault_pid(param_id))
		app_motor_info_sync_fault_cfg();
	/* 电流环 ISR 读取 motor_param；E7 修改 motor_info 后同步补偿字段，
	 * 使上位机切换解耦/BEMF 开关无需重启即可生效。 */
	if (param_id == MOTOR_INFO_PID_DECOUPLING_GAIN ||
		param_id == MOTOR_INFO_PID_VFF ||
		param_id == MOTOR_INFO_PID_MIT_MAX_CURRENT ||
		param_id == MOTOR_INFO_PID_COMP_DU_V ||
		param_id == MOTOR_INFO_PID_DECOUPLE_ALGO ||
		param_id == MOTOR_INFO_PID_BEMF_FF_ENABLE ||
		param_id == MOTOR_INFO_PID_DEADTIME_COMP_ENABLE ||
		param_id == MOTOR_INFO_PID_COGGING_COMP_ENABLE ||
		param_id == MOTOR_INFO_PID_COGGING_COMP_GAIN)
	{
		app_motor_info_sync_control();
	}
	if (param_id == MOTOR_INFO_PID_PWM_FREQ_HZ ||
		param_id == MOTOR_INFO_PID_DEAD_TIME_NS)
	{
		app_motor_info_sync_timing();
	}

	/* 配置表写入保留用户指定的 valid；0 恢复运行时默认，1 应用镜像。
	 * 专用缓启页 0xA3 仍在成功写参数后自动置 valid=1。 */
	if (param_id >= MOTOR_INFO_PID_SOFTSTART_VALID &&
		param_id <= MOTOR_INFO_PID_SOFTSTART_CURRENT_RATE)
	{
		transition_mgr_apply_softstart(&motor_loop_get()->sys.trans_mgr,
										motor_info_storage_get());
	}

	/* 三级故障使能掩码(ID 148~153, 低/高32位对拼 u64): 写后热应用到 fault_mgr。
	 * 0=关闭该级别，非0=启用；全零也是合法配置。 */
	if (param_id >= MOTOR_INFO_PID_MASK_CRITICAL1 &&
		param_id <= MOTOR_INFO_PID_MASK_WARNING2)
	{
		uint64_t m[3];
		uint32_t lo, hi;
		for (int i = 0; i < 3; i++)
		{
			(void)motor_info_read_u32(motor_info_storage_get(),
								  MOTOR_INFO_PID_MASK_CRITICAL1 + (uint16_t)(2 * i), &lo);
			(void)motor_info_read_u32(motor_info_storage_get(),
								  MOTOR_INFO_PID_MASK_CRITICAL1 + (uint16_t)(2 * i + 1), &hi);
			m[i] = ((uint64_t)hi << 32) | lo;
		}
		fault_mgr_set_enable_mask(m);
	}
	return JM_ERR_OK;
}

/* ---- 0xEA 把 motor_info 固化到 EEPROM(默认) / 追加 Flash 备份 ----
 * flags: 协议载荷字节, bit0(JM_MOTOR_INFO_SAVE_FLAG_FLASH)=1 追加写 Flash 备份,
 *        默认仅写 EEPROM(上电优先加载)。 */
/** @brief 按协议保存标志固化 motor_info，并上报存储结果。 */
static jm_err_e app_motor_info_save(uint8_t flags)
{
	if (motor_loop_get()->position_config_busy)
		return JM_ERR_BUSY;
	/* 速率限制: 0xEA MOTOR_INFO_SAVE 1s 间隔 (防存储频繁写入) */
	if (!JM_RATE_CHECK(&s_last_tick_motor_info_s, JM_RATE_MIN_INTERVAL_MOTOR_INFO_S_MS))
		return JM_ERR_RATE_LIMIT;

	uint32_t sf = ((flags & JM_MOTOR_INFO_SAVE_FLAG_FLASH) != 0u)
	                  ? MOTORINFO_SAVE_FLAG_FLASH
	                  : 0u;
	motor_info_storage_status_t rc = jm_app_motor_info_storage_save(motor_info_storage_get(), sf);
	if (rc == MOTOR_INFO_STORAGE_OK)
	{
		motor_loop_get()->position.saved =
			motor_loop_get()->position.configured &&
			motor_loop_get()->position.zero == motor_info_storage_get()->blocks.device.device_zero &&
			motor_loop_get()->position.zero_reference == motor_info_storage_get()->blocks.device.device_zero_reference;
		return JM_ERR_OK;
	}
	/* 详细错误码映射:
	 *   rc > 0 = 越界 param_id -> OUT_OF_RANGE
	 *   rc = ERR_FLASH_WRITE  -> JM_ERR_FLASH_WRITE (0x11, 擦写失败)
	 *   rc = ERR_FLASH_VERIFY -> JM_ERR_FLASH_VERIFY (0x12, 回读校验失败)
	 *   rc = ERR_SAVE_LIMIT  -> JM_ERR_SAVE_LIMIT (0x14, 固化次数超限)
	 *   rc = ERR_EEPROM_*     -> JM_ERR_EEPROM_* (0x15/0x16, EEPROM 写/校验失败)
	 *   rc = 其他 < 0         -> JM_ERR_FLASH (0x08, 通用 Flash 错误) */
	if (rc == MOTOR_INFO_STORAGE_ERR_FLASH_WRITE)
		return JM_ERR_FLASH_WRITE;
	if (rc == MOTOR_INFO_STORAGE_ERR_FLASH_VERIFY)
		return JM_ERR_FLASH_VERIFY;
	if (rc == MOTOR_INFO_STORAGE_ERR_SAVE_LIMIT)
		return JM_ERR_SAVE_LIMIT;
	if (rc == MOTOR_INFO_STORAGE_ERR_EEPROM_WRITE)
		return JM_ERR_EEPROM_WRITE;
	if (rc == MOTOR_INFO_STORAGE_ERR_EEPROM_VERIFY)
		return JM_ERR_EEPROM_VERIFY;
	if (rc == MOTOR_INFO_STORAGE_ERR_ARG || rc == MOTOR_INFO_STORAGE_ERR_INIT)
		return JM_ERR_STORAGE_NOT_INIT; /* 存储未初始化(dev_flash init 失败/init 未执行) */
	return (rc > 0) ? JM_ERR_OUT_OF_RANGE : JM_ERR_FLASH;
}

/**
 * @brief 处理 0x08 零位/坐标操作，设零先保存并校验临时配置，再提交运行期坐标。
 * @param pl 逻辑载荷：op0/1 为 1B，op2/3 为 op:u8 + 输出轴位置:f32，共 5B。
 * @param len 载荷长度，必须与操作类型严格匹配。
 * @param out 固定 8B 应答：op、flags、2B 保留零、float32 值，均按协议小端编码。
 * @return JM_ERR_OK 成功；其他值由协议层返回 NACK，保存失败不改当前零位。
 * @note op0/1/2 返回零位偏移(rad)，op3 返回恢复后的当前位置(rad)。
 *       存储写入期间通过 position_config_busy 阻止运动，短临界区只保护坐标提交。
 */
static jm_err_e app_position_config(const uint8_t *pl, uint16_t len, uint8_t out[8])
{
	static motor_info_t staged;
	motor_loop_t *m = motor_loop_get();
	motor_info_t *info = motor_info_storage_get();
	uint8_t op;
	float value = 0.0f;
	motor_position_zero_plan_t plan;
	uint32_t primask;
	jm_err_e e;
	if (pl == NULL || len == 0u)
		return JM_ERR_LENGTH;
	op = pl[0];
	if (op > 3u)
		return JM_ERR_OUT_OF_RANGE;
	if (len != ((op >= 2u) ? 5u : 1u))
		return JM_ERR_LENGTH;
	if (op >= 2u)
	{
		value = jm_rd_f32(&pl[1]);
		if (!app_float_is_finite(value))
			return JM_ERR_OUT_OF_RANGE;
	}
	if (op != 0u)
	{
		e = op == 1u ? app_position_stopped_check() : app_position_idle_check();
		if (e != JM_ERR_OK)
			return e;
	}
	if (op == 1u || op == 2u)
	{
#if defined(USE_DEV_FLASH)
		motor_info_storage_status_t rc;
		primask = __get_PRIMASK();
		__disable_irq();
		e = op == 1u ? app_position_stopped_check() : app_position_idle_check();
		if (e != JM_ERR_OK)
		{
			__set_PRIMASK(primask);
			return e;
		}
		if (!motor_position_prepare_zero(&m->position, op == 1u, value, &plan))
		{
			__set_PRIMASK(primask);
			return JM_ERR_STATE_DENY;
		}
		m->position_config_busy = true;
		memcpy(&staged, info, sizeof(staged));
		__set_PRIMASK(primask);
		if (motor_info_write_f32(&staged, MOTOR_INFO_PID_DEVICE_ZERO, plan.zero) != MOTOR_INFO_DISPATCH_OK)
		{
			m->position_config_busy = false;
			return JM_ERR_OUT_OF_RANGE;
		}
		staged.blocks.device.device_zero_reference = plan.reference;
		if (!JM_RATE_CHECK(&s_last_tick_motor_info_s, JM_RATE_MIN_INTERVAL_MOTOR_INFO_S_MS))
		{
			m->position_config_busy = false;
			return JM_ERR_RATE_LIMIT;
		}
		rc = jm_app_motor_info_storage_save(&staged, 0u);
		if (rc != MOTOR_INFO_STORAGE_OK)
		{
			m->position_config_busy = false;
			if (rc == MOTOR_INFO_STORAGE_ERR_EEPROM_VERIFY)
				return JM_ERR_EEPROM_VERIFY;
			if (rc == MOTOR_INFO_STORAGE_ERR_EEPROM_WRITE)
				return JM_ERR_EEPROM_WRITE;
			if (rc == MOTOR_INFO_STORAGE_ERR_ARG || rc == MOTOR_INFO_STORAGE_ERR_INIT)
				return JM_ERR_STORAGE_NOT_INIT;
			if (rc == MOTOR_INFO_STORAGE_ERR_FLASH_VERIFY)
				return JM_ERR_FLASH_VERIFY;
			if (rc == MOTOR_INFO_STORAGE_ERR_SAVE_LIMIT)
				return JM_ERR_SAVE_LIMIT;
			return rc > 0 ? JM_ERR_OUT_OF_RANGE : JM_ERR_FLASH_WRITE;
		}
		primask = __get_PRIMASK();
		__disable_irq();
		info->blocks.device.device_zero = plan.zero;
		info->blocks.device.device_zero_reference = plan.reference;
		motor_loop_position_commit_zero(&plan);
		s_pp_last_seq_valid = 0u;
		m->position_config_busy = false;
		__set_PRIMASK(primask);
#else
		(void)staged;
		(void)plan;
		return JM_ERR_NOT_SUPPORTED;
#endif
	}
	else if (op == 3u)
	{
		primask = __get_PRIMASK();
		__disable_irq();
		e = app_position_idle_check();
		if (e != JM_ERR_OK)
		{
			__set_PRIMASK(primask);
			return e;
		}
		if (!motor_position_restore(&m->position, value))
		{
			__set_PRIMASK(primask);
			return JM_ERR_STATE_DENY;
		}
		motor_loop_position_resync();
		s_pp_last_seq_valid = 0u;
		__set_PRIMASK(primask);
	}
	out[0] = op;
	out[1] = motor_position_flags(&m->position);
	out[2] = out[3] = 0u;
	jm_wr_f32(&out[4], op == 3u ? m->position.pos : m->position.zero);
	return JM_ERR_OK;
}

/* ---- 0xE8 批量读(块内连续ID有效, 跨块间隔返回 BAD_PARAM_ID) ---- */
/** @brief 按连续 motor_info 参数 ID 序列打包批量读取结果。 */
static jm_err_e app_motor_info_read_bulk(uint16_t start_id, uint16_t count,
                                         uint8_t *out, uint16_t *out_len)
{
	uint16_t i, n = 0;
	motor_info_t *cfg = motor_info_storage_get();

	if (out == NULL || out_len == NULL)
	{
		return JM_ERR_BAD_PARAM_ID;
	}
	/* 应答头: start_id(u16) + count(u8), 预留最多 count*4B */
	out[0] = (uint8_t)(start_id & 0xFF);
	out[1] = (uint8_t)((start_id >> 8) & 0xFF);
	/* count 占位, 末尾回填实际成功数 */
	n = 3;
	for (i = 0; i < count; i++)
	{
		uint8_t v8[8], tcode = 0, vlen = 0;
		uint16_t pid = (uint16_t)(start_id + i);
		int rc = motor_info_dispatch_read(pid, cfg, v8, &tcode, &vlen);
		if (rc != MOTOR_INFO_DISPATCH_OK)
		{
			/* 遇到无效ID(块间隔/越界)即停止, 已读部分仍有效 */
			break;
		}
		/* v1.12: 批量单元恒 4B, 若后续增加 u64 参数则整帧拒绝批量读 */
		if (vlen != 4u)
		{
			return JM_ERR_BAD_PARAM_ID;
		}
		/* 超单帧容量(JM_PAYLOAD_MAX)则截断 */
		if ((uint16_t)(n + 4u) > JM_PAYLOAD_MAX)
		{
			break;
		}
		out[n++] = v8[0];
		out[n++] = v8[1];
		out[n++] = v8[2];
		out[n++] = v8[3];
	}
	out[2] = (uint8_t)i; /* 实际成功读取数 */
	*out_len = n;
	return JM_ERR_OK;
}

/* ---- 0xE9 批量写(块内连续ID有效) ---- */
/** @brief 校验 motor_info 批量载荷后事务性写入，并同步控制配置。 */
static jm_err_e app_motor_info_write_bulk(uint16_t start_id, uint16_t count,
                                          const uint8_t *values, uint16_t len)
{
	uint16_t i;
	motor_info_t *cfg = motor_info_storage_get();
	bool softstart_touched = false;
	bool current_comp_touched = false;
	bool timing_touched = false;
	bool fault_cfg_touched = false;
	if (motor_loop_get()->position_config_busy)
		return JM_ERR_BUSY;

	/* 边界检查: 防止整数溢出和越界读取 */
	if (values == NULL)
		return JM_ERR_LENGTH;

	/* 检查 count 范围: 防止 count*4 溢出 */
	if (count > (len / 4u))
		return JM_ERR_LENGTH;

	/* 检查参数ID范围: 防止 start_id + i 溢出。
	 * 上界使用最大参数编号，PID 是编号而非数组下标且编号不连续。
	 * 单个 PID 的实际有效性由循环内 motor_info_dispatch_write 查描述符表兜底
	 * (未定义编号返回 -1 → JM_ERR_BAD_PARAM_ID)。 */
	if (start_id > MOTOR_INFO_MAX_PID)
		return JM_ERR_BAD_PARAM_ID;

	if (count > (uint16_t)(MOTOR_INFO_MAX_PID - start_id + 1u))
		return JM_ERR_BAD_PARAM_ID;
	for (i = 0u; i < count; i++)
	{
		uint16_t pid = (uint16_t)(start_id + i);
		/* 先检查整批权限和范围，避免遇到只读项时留下前半批修改。 */
		int rc = motor_info_check_write(pid, &values[i * 4u], 4u);
		if (rc != MOTOR_INFO_DISPATCH_OK)
			return mi_dispatch_to_err(rc);
		if (app_position_info_pid(pid))
		{
			jm_err_e e = app_position_idle_check();
			if (e != JM_ERR_OK)
				return e;
			if ((pid == MOTOR_INFO_PID_DEVICE_ZERO || pid == MOTOR_INFO_PID_GEAR_RATIO ||
				pid == MOTOR_INFO_PID_GEAR_EFFICIENCY || pid == MOTOR_INFO_PID_ENC_OFFSET) && !app_float_is_finite(jm_rd_f32(&values[i * 4u])))
				return JM_ERR_OUT_OF_RANGE;
			if (pid == MOTOR_INFO_PID_GEAR_RATIO && motor_loop_get()->position.configured &&
				!app_float_is_finite(motor_loop_get()->position.zero *
				(motor_loop_get()->position.gear_ratio / jm_rd_f32(&values[i * 4u]))))
				return JM_ERR_OUT_OF_RANGE;
		}
	}

	for (i = 0; i < count; i++)
	{
		uint16_t pid = (uint16_t)(start_id + i);
		int rc = motor_info_dispatch_write(pid, cfg, &values[i * 4u], 4u);
		if (rc != MOTOR_INFO_DISPATCH_OK)
		{
			/* 正常情况已通过整批预检；防御性处理分发表错误。 */
			return mi_dispatch_to_err(rc);
		}
		if (app_position_info_pid(pid))
			app_position_sync_info(pid);
		if (app_motor_info_fault_pid(pid))
			fault_cfg_touched = true;
		if (pid >= MOTOR_INFO_PID_SOFTSTART_VALID &&
			pid <= MOTOR_INFO_PID_SOFTSTART_CURRENT_RATE)
			softstart_touched = true;
		if (pid == MOTOR_INFO_PID_DECOUPLING_GAIN ||
			pid == MOTOR_INFO_PID_COMP_DU_V ||
			pid == MOTOR_INFO_PID_DECOUPLE_ALGO ||
			pid == MOTOR_INFO_PID_BEMF_FF_ENABLE ||
			pid == MOTOR_INFO_PID_DEADTIME_COMP_ENABLE)
			current_comp_touched = true;
		if (pid == MOTOR_INFO_PID_PWM_FREQ_HZ ||
			pid == MOTOR_INFO_PID_DEAD_TIME_NS)
			timing_touched = true;
	}
	if (current_comp_touched)
		app_motor_info_sync_control();
	if (timing_touched)
		app_motor_info_sync_timing();
	if (fault_cfg_touched)
		app_motor_info_sync_fault_cfg();
	/* 整批写完再按 valid 同步；不覆盖批内显式写入的 0/1。 */
	if (softstart_touched)
	{
		transition_mgr_apply_softstart(&motor_loop_get()->sys.trans_mgr, cfg);
	}
	return JM_ERR_OK;
}

/* ---- 0xEB 恢复默认(param_id=0xFFFF 全部; 单参从默认实例回写) ---- */
/** @brief 恢复指定 motor_info 字段或整份配置，并同步运行期参数。 */
static jm_err_e app_motor_info_reset(uint16_t param_id)
{
	motor_info_t *cfg = motor_info_storage_get();
	if (motor_loop_get()->position_config_busy)
		return JM_ERR_BUSY;
	if (param_id == 0xFFFFu || app_position_info_pid(param_id))
	{
		jm_err_e e = app_position_idle_check();
		if (e != JM_ERR_OK)
			return e;
	}

	if (param_id == 0xFFFFu)
	{
		motor_profile_reset_info_config(cfg);
		app_position_sync_info(MOTOR_INFO_PID_ENC_OFFSET);
		app_motor_info_sync_fault_cfg();
		app_motor_info_sync_control();
		app_motor_info_sync_timing();
		/* 全部恢复默认后 softstart_valid 回 0：运行时同步恢复编译期默认 */
		ref_smooth_cfg_init_defaults(&motor_loop_get()->sys.trans_mgr.smooth_cfg);
		g_run_state_trans_count = 1000u;
		return JM_ERR_OK;
	}
	/* 单参恢复: 从默认实例读出该参数值, 再写入当前实例 */
	{
		motor_info_t def;
		uint8_t v8[8], tcode = 0, vlen = 0;
		int rc;
		if (motor_info_init(&def) != 0)
		{
			return JM_ERR_FLASH;
		}
		motor_profile_apply_info_default(&def);
		rc = motor_info_dispatch_read(param_id, &def, v8, &tcode, &vlen);
		if (rc != MOTOR_INFO_DISPATCH_OK)
		{
			return mi_dispatch_to_err(rc);
		}
		rc = motor_info_dispatch_write(param_id, cfg, v8, vlen);
		if (rc == MOTOR_INFO_DISPATCH_OK && app_position_info_pid(param_id))
			app_position_sync_info(param_id);
		if (rc != MOTOR_INFO_DISPATCH_OK)
		{
			return mi_dispatch_to_err(rc);
		}
		if (app_motor_info_fault_pid(param_id))
			app_motor_info_sync_fault_cfg();
		if (param_id == MOTOR_INFO_PID_DECOUPLING_GAIN ||
			param_id == MOTOR_INFO_PID_COMP_DU_V ||
			param_id == MOTOR_INFO_PID_DECOUPLE_ALGO ||
			param_id == MOTOR_INFO_PID_BEMF_FF_ENABLE ||
			param_id == MOTOR_INFO_PID_DEADTIME_COMP_ENABLE)
		{
			app_motor_info_sync_control();
		}
		if (param_id == MOTOR_INFO_PID_PWM_FREQ_HZ ||
			param_id == MOTOR_INFO_PID_DEAD_TIME_NS)
		{
			app_motor_info_sync_timing();
		}
		/* valid 单项恢复为 0 时立即恢复运行时默认；其余项按现有 valid 应用。 */
		if (param_id >= MOTOR_INFO_PID_SOFTSTART_VALID &&
			param_id <= MOTOR_INFO_PID_SOFTSTART_CURRENT_RATE)
		{
			transition_mgr_apply_softstart(&motor_loop_get()->sys.trans_mgr, cfg);
		}
		return JM_ERR_OK;
	}
}

/* ---- 0xEC 清除标定状态以便重新标定（保留电机本体参数）----
 * 清除 is_calibrated + 编码器字段（enc_offset/elec_angle_bias/enc_direction），
 * 保留电气字段和限幅字段。仅清 RAM，不自动落盘，上位机需随后发 0xEA 固化。*/
/** @brief 清除标定状态和编码器字段，保留电机身份参数；仅更新 RAM。 */
static jm_err_e app_motor_info_recalib_reset(void)
{
	jm_err_e e = app_position_idle_check();
	if (e != JM_ERR_OK)
		return e;
	int rc = motor_info_calib_reset_for_recalibration();
	if (rc != 0)
		return JM_ERR_FLASH;
	return JM_ERR_OK;
}

/* ---- 0xED 固化清零: 擦除 EEPROM 全部参数(魔数由协议层校验) ----
 * 擦除后下次上电 magic 不符, 走路径B(默认值重建); RAM 同步恢复默认,
 * 与下次上电状态一致(免重启即可重新配置)。 */
/** @brief 清除持久化参数并重建 RAM 默认配置，供重新配置使用。 */
static jm_err_e app_motor_info_erase(void)
{
#if defined(USE_DEV_EEPROM)
	jm_err_e e = app_position_idle_check();
	if (e != JM_ERR_OK)
		return e;
	dev_eeprom_t *dev = g_motor_info_storage.eeprom_dev;
	if (dev == NULL || !dev->is_ready(dev))
		return JM_ERR_STORAGE_NOT_INIT;
	if (dev->erase_all(dev) != DEV_EOK)
		return JM_ERR_EEPROM_WRITE;
	motor_info_storage_on_eeprom_erased();

	/* RAM 同步恢复默认: init(清零+块索引) + apply_info(零值fallback+版本标记) */
	{
		motor_info_t *cfg = motor_info_storage_get();
		motor_profile_reset_info_config(cfg);
		app_position_sync_info(MOTOR_INFO_PID_ENC_OFFSET);
		app_motor_info_sync_control();
		app_motor_info_sync_timing();
		ref_smooth_cfg_init_defaults(&motor_loop_get()->sys.trans_mgr.smooth_cfg);
		g_run_state_trans_count = 1000u;
	}
	return JM_ERR_OK;
#else
	return JM_ERR_UNSUPPORTED;
#endif
}

#endif /* USE_DEV_FLASH */

/* ============================================================================
 *  软件复位 0x07: ACK 先行、延迟执行的两段式时序
 *    命令线程校验魔数后立即安全停机(RUN→READY→IDLE, PWM 关断)并回 ACK,
 *    复位期限由 jm_app_soft_reset_poll() 在通信线程周期检查, 到期执行
 *    NVIC_SystemReset()。延迟窗口保证:
 *      1) ACK/DMA 发送完成(否则上位机判定无响应+掉线)
 *      2) 停机后相电流自然衰减
 *    复位原因追溯: NVIC_SystemReset 置位 RCC->CSR 的 SFTRSTF, 上电可区分
 *    命令复位与上电/看门狗复位; 软件复位不触碰 motor_info Flash(无寿命损耗)。
 * ==========================================================================*/
#define JM_SOFT_RESET_DELAY_MS 200u

static uint8_t s_reset_pending = 0u;
static uint32_t s_reset_deadline = 0u;

/** @brief 校验复位口令，安全停机并登记延迟复位请求以留出 ACK 发送时间。 */
static jm_err_e app_soft_reset(uint32_t magic)
{
	uint32_t primask;

	if (magic != JM_MAGIC_SOFT_RESET)
		return JM_ERR_UNAUTHORIZED;
	if (motor_loop_get()->position_config_busy)
		return JM_ERR_BUSY;

	/* 立即安全停机: 临界区内切 IDLE(RUN→READY→IDLE, 逐级许可表)。
	 * FAULT/SAFETY/CALIB 等态被状态机忽略也无妨, 200ms 后硬复位兜底。 */
	primask = __get_PRIMASK();
	__disable_irq();
	motor_loop_set_cmd(CONTROL_MODE_IDLE);
	__set_PRIMASK(primask);

	s_reset_deadline = HAL_GetTick() + JM_SOFT_RESET_DELAY_MS;
	s_reset_pending = 1u;
	return JM_ERR_OK;
}

/** @brief 软件复位执行检查: 通信线程每拍调用, 0x07 命令置位并到期后 NVIC_SystemReset。 */
void jm_app_soft_reset_poll(void)
{
	if (s_reset_pending && (int32_t)(HAL_GetTick() - s_reset_deadline) >= 0)
	{
		s_reset_pending = 0u;
		NVIC_SystemReset(); /* 不返回 */
	}
}

/* ============================================================================
 *  回调集单例
 * ==========================================================================*/
#if defined(USE_DEV_FLASH) && COGGING_COMP_EN
/* 0x99: all integers LE; samples are bin-centered int16 mA, never demo data. */
static jm_err_e app_cogging_result(const uint8_t *pl, uint16_t len,
	uint8_t *out, uint16_t *out_len)
{
	if (pl == NULL || len < 1u) return JM_ERR_LENGTH;
	if (pl[0] == 0u)
	{
		cogging_result_info_t info;
		if (len != 2u) return JM_ERR_LENGTH;
		if (pl[1] > 1u) return JM_ERR_OUT_OF_RANGE;
		cogging_comp_result_info(pl[1], &info);
		out[0] = 0x80u; out[1] = 1u; out[2] = pl[1]; out[3] = info.state;
		jm_wr_u32(out + 4, info.token); jm_wr_u16(out + 8, info.count);
		out[10] = info.method; out[11] = COGGING_VER;
		jm_wr_u32(out + 12, info.rms_ma); jm_wr_u32(out + 16, info.asym_ma);
		jm_wr_u32(out + 20, info.data_crc32); jm_wr_u32(out + 24, info.record_crc32);
		jm_wr_u32(out + 28, info.flags);
		jm_wr_u32(out + 32, pl[1] ? 1u : usr.motor_param[M1].position_loop.cogging_comp_enable);
		jm_wr_f32(out + 36, pl[1] ? 1.0f : usr.motor_param[M1].position_loop.cogging_comp_gain);
		*out_len = 40u;
		return JM_ERR_OK;
	}
	if (pl[0] == 1u)
	{
		int16_t values[100];
		if (len != 9u) return JM_ERR_LENGTH;
		if (pl[1] > 1u || pl[8] == 0u || pl[8] > 100u) return JM_ERR_OUT_OF_RANGE;
		if (!cogging_comp_result_read(pl[1], jm_rd_u32(pl + 2), jm_rd_u16(pl + 6), pl[8], values))
			return JM_ERR_STATE_DENY;
		out[0] = 0x81u; out[1] = 1u; out[2] = pl[1]; out[3] = 0u;
		jm_wr_u32(out + 4, jm_rd_u32(pl + 2)); jm_wr_u16(out + 8, jm_rd_u16(pl + 6));
		out[10] = pl[8];
		for (uint8_t i = 0u; i < pl[8]; ++i) jm_wr_u16(out + 11u + 2u * i, (uint16_t)values[i]);
		*out_len = (uint16_t)(11u + 2u * pl[8]);
		return JM_ERR_OK;
	}
	if (pl[0] >= 2u && pl[0] <= 4u)
	{
		uint8_t ok;
		uint32_t token = 0u;
		if (len != (pl[0] == 2u ? 6u : 5u)) return JM_ERR_LENGTH;
#if !CALIB_CFG_L5_COG_STATIC_ENABLE
		if (pl[0] == 2u && pl[1] == CALIB_COG_STATIC_POINT) return JM_ERR_NOT_SUPPORTED;
#endif
		uint32_t primask = __get_PRIMASK();
		__disable_irq();
		if (pl[0] == 2u) {
			token = jm_rd_u32(pl + 2); /* Echo host nonce to reject delayed ARM replies. */
			calib_status_t st = calib_mgr_get_status();
			ok = st.state != CALIB_STATE_RUNNING && cogging_comp_review_prepare(pl[1]);
		} else {
			token = jm_rd_u32(pl + 1);
			/* Acceptance only in IDLE; arming/reading/discarding never changes mode. */
			ok = pl[0] == 3u ? (motor_loop_get()->sys.top_state == TOP_FSM_IDLE &&
				cogging_comp_review_commit(token)) : cogging_comp_review_discard(token);
		}
		__set_PRIMASK(primask);
		if (!ok) return JM_ERR_STATE_DENY;
		out[0] = pl[0] | 0x80u; out[1] = 1u;
		out[2] = cogging_comp_get_write_state(); out[3] = 0u;
		jm_wr_u32(out + 4, token); *out_len = 8u;
		return JM_ERR_OK;
	}
	return JM_ERR_OUT_OF_RANGE;
}
#endif

static const jm_proto_ops_t s_app_ops = {
	.set_mode = app_set_mode,
	.cyclic_setpoint = app_cyclic_setpoint,
	.cyclic_cancel = app_cyclic_cancel,
	.cyclic_sync = app_cyclic_sync,
	.profile_config = app_profile_config,
#if defined(USE_DEV_FLASH)
	.position_config = app_position_config,
#endif
#if (JM_ENABLE_BODE_SWEEP == 1)
	.test_sweep = app_test_sweep,
#endif
	.get_feedback = app_get_feedback,
	.param_read = app_param_read,
	.param_write = app_param_write,
	.param_save = app_param_save,
	.param_reset = app_param_reset,
	.get_dev_info = app_get_dev_info,
	.get_dev_name = app_get_dev_name,
	.set_telemetry = app_set_telemetry,
	.get_debug = app_get_debug,
	.trace_config = app_trace_config,
	.trace_pop = jm_app_trace_pop,
#if defined(JM_ENABLE_PHASE_CURRENT_CAPTURE) && JM_ENABLE_PHASE_CURRENT_CAPTURE
	.phase_current_capture = app_phase_current_capture,
#endif
	.param_read_bulk = app_param_read_bulk,
	.param_write_bulk = app_param_write_bulk,
	.set_can_id = app_set_can_id,
	.set_baudrate = app_set_baudrate,
	.set_fd_mode = app_set_fd_mode,
	.identify_can_device = app_identify_can_device,
/* 电机配置(motor_info) 0xE6-0xEB (未启用 USE_DEV_FLASH 时置 NULL, 命令返回 NACK) */
#if defined(USE_DEV_FLASH)
	.motor_info_read = app_motor_info_read,
	.motor_info_write = app_motor_info_write,
	.motor_info_save = app_motor_info_save,
	.motor_info_read_bulk = app_motor_info_read_bulk,
	.motor_info_write_bulk = app_motor_info_write_bulk,
	.motor_info_reset = app_motor_info_reset,
	.motor_info_recalib_reset = app_motor_info_recalib_reset,
	.motor_info_erase = app_motor_info_erase,
#endif
	/* PID 管理 0xA0~0xA6 + 缓启动配置 0xA3/0xA4 */
	.pid_autotune = app_pid_autotune,
	.pid_source_set = app_pid_source_set,
	.pid_source_get = app_pid_source_get,
	.smooth_cfg_set = app_smooth_cfg_set,
	.smooth_cfg_get = app_smooth_cfg_get,
	.pid_param_set = app_pid_param_set,
	.pid_param_get = app_pid_param_get,
	/* 系统控制 0x07 */
	.soft_reset = app_soft_reset,
#if defined(USE_DEV_FLASH) && COGGING_COMP_EN
	.cogging_result = app_cogging_result,
#endif
};

/** @brief 获取应用层业务回调集(单例) */
const jm_proto_ops_t *jm_app_ops_get(void)
{
	return &s_app_ops;
}
