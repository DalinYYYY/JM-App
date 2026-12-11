/**
 * @file motor_position.h
 * @brief 设备零位与关节坐标接口，独立于编码器 FOC 标定零点。
 * @details 单圈源上电选择距保存相位最近的分支，运行中差分累加；绝对多圈源保留完整角度。
 *          默认零位 0 rad 合法；本模块不访问存储，不自行推断输入是否为绝对多圈。
 * @date 2026-10-09
 */
#ifndef MOTOR_POSITION_H
#define MOTOR_POSITION_H

#include <stdint.h>
#include <stdbool.h>

/* 0x08 应答的运行期状态位，不持久化；零位参考类型独立保存。 */
#define MOTOR_POSITION_FLAG_CONFIGURED 0x01u
#define MOTOR_POSITION_FLAG_VALID      0x02u
#define MOTOR_POSITION_FLAG_READY      0x04u
#define MOTOR_POSITION_FLAG_SAVED      0x08u

/* 反馈能力与持久化参考分开；软件累圈始终属于 SINGLE_TURN。 */
typedef enum
{
	MOTOR_POSITION_SOURCE_SINGLE_TURN = 0,
	MOTOR_POSITION_SOURCE_ABSOLUTE = 1
} motor_position_source_e;
#define MOTOR_POSITION_REF_SINGLE_TURN 0u
/* 带签名，避免旧预留区中的历史有效标记 1 被误认成绝对多圈。 */
#define MOTOR_POSITION_REF_ABSOLUTE 0x4D540001u

/** @brief 本次启动的电机原点、累计角与输出轴坐标状态。 */
typedef struct
{
	float gear_ratio;               /**< 减速比（电机转角 / 输出轴转角），无量纲，>=1。 */
	float inv_ratio;                /**< 减速比倒数，无量纲，用于反馈换算。 */
	float zero;                     /**< 输出轴零位偏移，rad。 */
	float origin_motor;             /**< 电机累计原点，rad；与软件累计角相加。 */
	float cumulative_motor;         /**< 本次启动的软件累计角，电机侧 rad。 */
	float raw_motor;                /**< 未扣除设备零位的电机累计角，rad。 */
	float single_motor;             /**< 最新机械单圈相位，rad；不从大累计角取余。 */
	float anchor_cumulative;        /**< 坐标原点对应的输入累计角，电机侧 rad。 */
	float anchor_pos;               /**< 原点处输出轴位置，rad；差分计算避免大角相消。 */
	float pos;                      /**< 相对设备零位的输出轴位置，rad。 */
	float vel;                      /**< 输出轴速度，rad/s。 */
	uint32_t zero_reference;        /**< 持久化零位类型，MOTOR_POSITION_REF_*。 */
	motor_position_source_e source; /**< 当前输入是否真正支持掉电绝对多圈。 */
	bool ready;                     /**< 编码器已稳定且本次启动原点已建立。 */
	bool valid;                     /**< 当前计算坐标可用于控制，不表示断电圈数已恢复。 */
	bool configured;                /**< 零位偏移为有限数，默认 0 rad 同样有效。 */
	bool saved;                     /**< 当前零位的保存状态，不作为坐标有效性的前置条件。 */
} motor_position_t;

/** @brief 设零事务快照，保存期间不改运行坐标，成功后保留期间实际位移。 */
typedef struct
{
	float zero;
	float cumulative;
	float position;
	uint32_t reference;
	motor_position_source_e source;
} motor_position_zero_plan_t;

/** @brief 单圈参考按 2pi/G 规范化；绝对参考保留完整偏移；无效输入返回 NAN。 */
float motor_position_normalize_zero(float ratio, float zero, uint32_t reference);
/** @brief 按持久化类型加载；发生单圈旧值归一化时 saved 自动清零，不访问存储。 */
void motor_position_init_reference(motor_position_t *p, float ratio, float zero, uint32_t reference, bool saved);
/** @brief 接入层据可靠样本声明能力，切换后重建坐标；软件累圈不能选择 ABSOLUTE。 */
void motor_position_set_source(motor_position_t *p, motor_position_source_e source);
/** @brief 配置热同步，保留当前未扣零位坐标；调用方同步软限位、控制与遥测。 */
void motor_position_reconfigure(motor_position_t *p, float ratio, float zero, uint32_t reference, bool saved);
/** @brief 只生成候选；current=false 时，新位置为旧位置减 old_joint_point。 */
bool motor_position_prepare_zero(const motor_position_t *p, bool current, float old_joint_point, motor_position_zero_plan_t *plan);
/** @brief 存储成功后提交同一候选，保留快照到提交期间位移；调用方保证短临界区。 */
void motor_position_commit_zero(motor_position_t *p, const motor_position_zero_plan_t *plan);

/**
 * @brief 初始化本次启动坐标；编码器稳定前 ready/valid 为 false。
 * @param p 坐标对象，调用方保证非空。
 * @param ratio 减速比，无量纲；非有限或小于 1 时回退到 1。
 * @param zero 配置零位偏移，输出轴 rad；默认 0 合法。
 * @param saved 当前零位是否已保存，仅用于报告状态。
 */
void motor_position_init(motor_position_t *p, float ratio, float zero, bool saved);

/**
 * @brief 更新位置/速度；单圈初始按最短相位差定位，绝对源保留输入整圈，随后连续累计。
 * @param p 坐标对象，调用方保证非空。
 * @param cumulative 电机侧 rad；由 source 声明为掉电丢失的累计角或可靠绝对多圈角。
 * @param single_rad 当前电机单圈角，rad，内部归一化到 [0, 2pi)。
 * @param motor_velocity 电机侧速度，rad/s。
 * @param settled 编码器累计器是否已完成上电稳定等待。
 * @note 非有限输入使坐标无效并保留 NaN 故障指示；正常更新不改变保存的零位。
 */
void motor_position_update(motor_position_t *p, float cumulative, float single_rad, float motor_velocity, bool settled);

/**
 * @brief 计算设零候选值，不修改现有坐标，供持久化成功后再提交。
 * @param p 当前坐标对象，调用方保证非空。
 * @param current true=当前位置设零；false=指定旧坐标点设零。
 * @param old_joint_point 指定点在旧坐标中的输出轴 rad，current=true 时忽略。
 * @param zero 输出新的零位偏移，输出轴 rad。
 * @return true 候选值有效；false 编码器未稳定、指定点无效或输出指针为空。
 */
bool motor_position_zero_candidate(const motor_position_t *p, bool current, float old_joint_point, float *zero);

/**
 * @brief 按已知关节位置选择最近的电机圈号，保留实测单圈相位和配置零位。
 * @param p 坐标对象，调用方保证非空。
 * @param known_joint_position 已知位置，相对设备零位的输出轴 rad。
 * @return true 恢复成功；false 编码器未稳定、零位无效或位置不可计算。
 * @note 这是后续标定用接口，不是上电后位置控制的必需前置步骤。
 */
bool motor_position_restore(motor_position_t *p, float known_joint_position);

/**
 * @brief 返回 0x08 状态位；p 非空，位定义见 MOTOR_POSITION_FLAG_*。
 * @param p : 位置坐标对象，调用方保证非空。
 * @return : 0x08 坐标状态位，位定义见 MOTOR_POSITION_FLAG_*。
 */
uint8_t motor_position_flags(const motor_position_t *p);

#endif
