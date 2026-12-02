/**
 * @file        motor_observer.h
 * @brief       电机控制的观测、实时快照与高速波形采集
 * @details     本模块是唯一允许将 motor_loop 内部映射到遥测/绘图通道的适配层。
 *              控制代码产生状态，协议与 UI 消费方读取快照或冻结的波形分片。
 */

#ifndef __MOTOR_OBSERVER_H__
#define __MOTOR_OBSERVER_H__

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

struct motor_loop_s;
struct motor_sweep_point_s;

typedef enum
{
	MOTOR_OBS_ID_REF  = (1u << 0),
	MOTOR_OBS_ID      = (1u << 1),
	MOTOR_OBS_IQ_REF  = (1u << 2),
	MOTOR_OBS_IQ      = (1u << 3),
	MOTOR_OBS_VEL_REF = (1u << 4),
	MOTOR_OBS_VEL     = (1u << 5),
	MOTOR_OBS_POS_REF = (1u << 6),
	MOTOR_OBS_POS     = (1u << 7),
	MOTOR_OBS_ALL     = 0xFFu
} motor_observer_channel_e;

typedef struct
{
	uint32_t sequence; /**< 发布序号，与双缓冲读取校验配合使用。 */
	uint32_t control_tick; /**< 控制 ISR 累计拍号。 */
	uint32_t valid_mask; /**< 本快照有效通道的 MOTOR_OBS_* 掩码。 */
	uint8_t top_state; /**< 顶层状态 top_fsm_e。 */
	uint8_t ctrl_type; /**< 本拍参考入口 ref_ctrl_type_e。 */
	uint8_t reserved[2]; /**< 保留对齐字节。 */
	float id_ref; /**< d 轴电流目标 A。 */
	float id; /**< d 轴电流反馈 A。 */
	float iq_ref; /**< q 轴电流目标 A。 */
	float iq; /**< q 轴电流反馈 A。 */
	float ia; /**< 与 Id/Iq 同拍的 A 相电流 A。 */
	float ib; /**< 与 Id/Iq 同拍的 B 相电流 A。 */
	float ic; /**< 与 Id/Iq 同拍的 C 相电流 A。 */
	float vel_ref; /**< 输出轴速度参考 rad/s。 */
	float vel; /**< 输出轴速度反馈 rad/s。 */
	float pos_ref; /**< 输出轴位置参考 rad。 */
	float pos; /**< 输出轴位置反馈 rad。 */
	/* 与目标/反馈同拍发布的调试量。通信层不得再直接读取 live FOC 字段。 */
	float torque_ref; /**< 转矩参考 Nm。 */
	float electrical_angle_rad;
	float mechanical_angle_deg;
	float encoder_offset_deg;
	float foc_diag[8]; /**< DBG8..15: PI ud/uq、cross d、BEMF q、总 ud/uq、机械速度、配置。 */
	float sample_diag[16]; /**< DBG16..31: 原始电流、采样标志、谷底前后CCR、计数、积分、最小窗口。DBG19 bit9 为电流和超限。 */
} motor_observer_snapshot_t;

/**
 * @brief 在 motor_loop_isr() 之后调用一次；未激活波形时仅一次状态判断开销。
 * @param loop : 本拍已执行 motor_loop_isr 的控制上下文。
 * @note 在控制 ISR 尾部调用一次，发布降采样快照并按 TRACE 配置采样。
 */
void motor_observer_on_control_isr(const struct motor_loop_s *loop);

/**
 * @brief 供遥测、绘图与 PID 观测读取的同步、降采样实时快照。
 * @param out : 输出完整反馈快照，须非空。
 * @return : 0=取得一致快照；-1=参数无效、未发布或有限重试后仍发生读写竞争。
 */
int motor_observer_snapshot_read(motor_observer_snapshot_t *out);
/**
 * @brief 坐标变化后立即发布运行期与遥测快照，避免继续显示旧坐标。
 * @param loop 电机控制上下文，调用方保证非空。
 * @note 调用方须持有短中断临界区；位置/速度使用输出轴 rad、rad/s。
 */
void motor_observer_position_resync(const struct motor_loop_s *loop);

/* 一次性相电流录波，按控制拍记录并在触发后冻结。 */
enum
{
	MOTOR_PHASE_CAPTURE_STATUS = 0,
	MOTOR_PHASE_CAPTURE_ARM,
	MOTOR_PHASE_CAPTURE_CANCEL,
	MOTOR_PHASE_CAPTURE_READ
};

enum
{
	MOTOR_PHASE_CAPTURE_IDLE = 0,
	MOTOR_PHASE_CAPTURE_ARMED,
	MOTOR_PHASE_CAPTURE_POST,
	MOTOR_PHASE_CAPTURE_READY
};

enum
{
	MOTOR_PHASE_CAPTURE_OK = 0,
	MOTOR_PHASE_CAPTURE_BUSY,
	MOTOR_PHASE_CAPTURE_STATE,
	MOTOR_PHASE_CAPTURE_RANGE
};

typedef struct
{
	uint16_t token;
	uint16_t period_us;
	uint8_t state;
	uint8_t count;         /* 已冻结点数，未冻结时为 0。 */
	uint8_t trigger_index; /* 未冻结时为 UINT8_MAX。 */
} motor_phase_capture_status_t;

typedef struct
{
	uint32_t control_tick;
	uint16_t sample_flags; /* 与 DBG19 相同。 */
	uint16_t adc_read_tick;
	uint16_t adc[3];
	uint16_t offset[3];
	uint16_t ccr_before[3];
	uint16_t ccr_after[3];
	uint16_t ccr_required[3];
	uint16_t ccr_submitted[3];
	float id_ref, id, iq_ref, iq;
	float electrical_angle_rad, vel_ref, vel;
	float ud, uq, vbus;
} motor_phase_capture_row_t;

/* ARM 使用非零会话号及标称周期；READ/CANCEL 校验会话号。READ 返回一整拍。 */
int motor_observer_phase_capture(uint8_t op, uint16_t token, uint8_t index, uint16_t period_us,
		motor_phase_capture_status_t *status, motor_phase_capture_row_t *row);

/* 连续波形(TRACE)后端；行数据按通道位顺序紧凑排列。 */
#ifndef MOTOR_OBSERVER_TRACE_BUFFER_SAMPLES
#define MOTOR_OBSERVER_TRACE_BUFFER_SAMPLES 512u
#endif

/* ---- 大缓冲 RAM 放置开关 ----
 * 1(默认): s_trace、s_trace_meta、s_sweep_*、s_live 约28KB 放入 CCM-SRAM
 *   (0x10000000; G474 32KB / F405 64KB, 仅 CPU 可访问, 本模块缓冲全部
 *   CPU 读写无 DMA), 主 SRAM 释放约28KB。要求链接 scatter 含 RW_CCMRAM
 *   region(匹配 .ccm_observer 段, 见各板 MDK-ARM 下 .sct)。
 * 0: 常规主 SRAM。无 CCM 或 CCM 另作他用的板子用此值。链接时会提示
 *   一条 L6314W(无 .ccm_observer 段匹配), 属预期, 表示缓冲已回主 SRAM。
 * 覆盖方式: Keil target Define 加 MOTOR_OBSERVER_USE_CCM_RAM=0, 或在
 * 包含本头文件之前定义。 */
#ifndef MOTOR_OBSERVER_USE_CCM_RAM
#define MOTOR_OBSERVER_USE_CCM_RAM 1
#endif

/* 扫频高速上传允许每包最多24样本(2通道227B载荷<=256B上限);
 * 普通 TRACE(0xB9) 上位机仍按 1~8 样本/包配置, 不受影响。 */
#define MOTOR_OBSERVER_TRACE_MAX_PACKET_SAMPLES 24u
#define MOTOR_OBSERVER_TRACE_PAYLOAD_MAX 256u
#define MOTOR_OBSERVER_TRACE_FLAG_OVERFLOW       0x01u
#define MOTOR_OBSERVER_TRACE_FLAG_DISCONTINUITY  0x02u
#define MOTOR_OBSERVER_TRACE_FLAG_LAST           0x04u
#define MOTOR_OBSERVER_TRACE_FLAG_SWEEP          0x08u
#define MOTOR_OBSERVER_TRACE_FLAG_POINT_START    0x10u
#define MOTOR_OBSERVER_TRACE_FLAG_POINT_END      0x20u

typedef struct
{
	uint16_t session_id; /**< TRACE 会话编号。 */
	uint32_t channel_mask; /**< 实际采样通道掩码。 */
	uint32_t actual_rate_hz; /**< 按整数分频得到的实际采样率 Hz。 */
	uint8_t packet_samples; /**< 实际每包样本数。 */
	uint8_t channels; /**< 实际通道数。 */
	uint16_t buffer_capacity; /**< 环形缓冲样本容量。 */
	uint32_t overflow_count; /**< 累计丢失样本数。 */
	uint8_t running; /**< 本次会话正在采样标志。 */
} motor_observer_trace_status_t;

/**
 * @brief 校验采样配置并启动独立 TRACE 会话，返回实际配置。
 * @param channel_mask : 选中的 MOTOR_OBS_* 通道，至少一项且不得含未知位。
 * @param rate_hz : 期望采样率，单位 Hz，须大于 0 且不超过 control_hz。
 * @param packet_samples : 每包期望样本数，1~MOTOR_OBSERVER_TRACE_MAX_PACKET_SAMPLES。
 * @param control_hz : 控制 ISR 实际频率，单位 Hz，须大于 0。
 * @param session_id : 会话编号，原样写入后续数据包。
 * @param status : 可选实际配置输出，允许 NULL；包样本数可能按载荷上限减小。
 * @param sweep_points : 非空时启动扫频 TRACE，并返回可预填的频点表。
 *                      进入扫频运行态后，保留频点表直到 TRACE 排空或显式丢弃。
 * @return : 0=启动成功；-1=配置非法；-2=会话仍在运行或排空。
 */
int motor_observer_trace_start(uint32_t channel_mask, uint32_t rate_hz,
		uint8_t packet_samples, float control_hz, uint16_t session_id,
		motor_observer_trace_status_t *status, struct motor_sweep_point_s **sweep_points);
/**
 * @brief 运行中动态调整采样率(扫频逐频点钳制写入速率, 防缓冲溢出)。
 * @param rate_hz : 请求采样率，单位 Hz，超出控制频率时钳到控制频率。
 * @param control_hz : 控制 ISR 实际频率，单位 Hz。
 * @return : 0=已更新；-1=频率无效或 TRACE 未运行。
 */
int motor_observer_trace_set_rate(uint32_t rate_hz, float control_hz);
/**
 * @brief 停止 TRACE 写入并丢弃未发送缓存。
 * @return : 0，停止完成。
 */
int motor_observer_trace_stop(void);
/**
 * @brief 停止写入但保留缓存，最后一包置 LAST 后自动转 STOPPED。
 * @return : 0；缓存由后续 pop 排空，空缓存立即转为空闲。
 */
int motor_observer_trace_finish(void);
/**
 * @brief 查询 TRACE 是否仍在采样或等待排空。
 * @return : 1=采样或排空尚未结束，0=空闲。
 */
int motor_observer_trace_is_busy(void);
/**
 * @brief 将缓存中的完整样本打包为一帧 TRACE 载荷。
 * @param out : 输出载荷缓冲，至少 MOTOR_OBSERVER_TRACE_PAYLOAD_MAX 字节。
 * @param out_len : 输出本包字节数。
 * @return : 0=取得完整包；-1=指针无效、尚无完整包或包长度无效。
 * @note 通信消费方串行调用；内部临界区保护与控制 ISR 的环形缓冲共享状态。
 */
int motor_observer_trace_pop(uint8_t *out, uint16_t *out_len);

#ifdef __cplusplus
}
#endif

#endif /* __MOTOR_OBSERVER_H__ */
