/**
 * @file motor_position.h
 * @brief 设备零位与关节坐标接口，独立于编码器 FOC 标定零点。
 * @details 上电单圈角度作为本次累计原点，关节位置 = 电机累计角 / 减速比 - 零位偏移。
 *          默认零位 0 rad 合法；本模块不访问存储，也不解算齿轮绝对多圈。
 * @date 2026-10-09
 */
#ifndef MOTOR_POSITION_H
#define MOTOR_POSITION_H

#include <stdint.h>
#include <stdbool.h>

/* 0x08 应答的运行期状态位，不额外占用 motor_info 持久化字段。 */
#define MOTOR_POSITION_FLAG_CONFIGURED 0x01u
#define MOTOR_POSITION_FLAG_VALID      0x02u
#define MOTOR_POSITION_FLAG_READY      0x04u
#define MOTOR_POSITION_FLAG_SAVED      0x08u

/** @brief 本次启动的电机原点、累计角与输出轴坐标状态。 */
typedef struct
{
	float gear_ratio;       /**< 减速比（电机转角 / 输出轴转角），无量纲，>=1。 */
	float inv_ratio;        /**< 减速比倒数，无量纲，用于反馈换算。 */
	float zero;             /**< 输出轴零位偏移，rad。 */
	float origin_motor;     /**< 电机累计原点，rad；与软件累计角相加。 */
	float cumulative_motor; /**< 本次启动的软件累计角，电机侧 rad。 */
	float raw_motor;        /**< 未扣除设备零位的电机累计角，rad。 */
	float pos;              /**< 相对设备零位的输出轴位置，rad。 */
	float vel;              /**< 输出轴速度，rad/s。 */
	bool ready;             /**< 编码器已稳定且本次启动原点已建立。 */
	bool valid;             /**< 当前计算坐标可用于控制，不表示断电圈数已恢复。 */
	bool configured;        /**< 零位偏移为有限数，默认 0 rad 同样有效。 */
	bool saved;             /**< 当前零位的保存状态，不作为坐标有效性的前置条件。 */
} motor_position_t;

/**
 * @brief 初始化本次启动坐标；编码器稳定前 ready/valid 为 false。
 * @param p 坐标对象，调用方保证非空。
 * @param ratio 减速比，无量纲；非有限或小于 1 时回退到 1。
 * @param zero 配置零位偏移，输出轴 rad；默认 0 合法。
 * @param saved 当前零位是否已保存，仅用于报告状态。
 */
void motor_position_init(motor_position_t *p, float ratio, float zero, bool saved);

/**
 * @brief 更新位置/速度；首次稳定时从单圈角建立原点并自动使计算坐标有效。
 * @param p 坐标对象，调用方保证非空。
 * @param cumulative 软件累计角，电机侧 rad。
 * @param single_rad 当前电机单圈角，rad，内部归一化到 [0, 2pi)。
 * @param motor_velocity 电机侧速度，rad/s。
 * @param settled 编码器累计器是否已完成上电稳定等待。
 * @note 非有限输入使坐标无效并保留 NaN 故障指示；正常更新不改变保存的零位。
 */
void motor_position_update(motor_position_t *p, float cumulative, float single_rad,
	float motor_velocity, bool settled);

/**
 * @brief 计算设零候选值，不修改现有坐标，供持久化成功后再提交。
 * @param p 当前坐标对象，调用方保证非空。
 * @param current true=当前位置设零；false=指定旧坐标点设零。
 * @param old_joint_point 指定点在旧坐标中的输出轴 rad，current=true 时忽略。
 * @param zero 输出新的零位偏移，输出轴 rad。
 * @return true 候选值有效；false 编码器未稳定、指定点无效或输出指针为空。
 */
bool motor_position_zero_candidate(const motor_position_t *p, bool current,
	float old_joint_point, float *zero);

/**
 * @brief 提交零位偏移并更新位置；本函数不执行实际存储写入。
 * @param p 坐标对象，调用方保证非空。
 * @param zero 新零位偏移，输出轴 rad；非有限值不提交。
 * @param saved 新零位是否已保存，持久化调用方在写入校验成功后置 true。
 */
void motor_position_apply_zero(motor_position_t *p, float zero, bool saved);

/**
 * @brief 按已知关节位置选择最近的电机圈号，保留实测单圈相位和配置零位。
 * @param p 坐标对象，调用方保证非空。
 * @param known_joint_position 已知位置，相对设备零位的输出轴 rad。
 * @return true 恢复成功；false 编码器未稳定、零位无效或位置不可计算。
 * @note 这是后续标定用接口，不是上电后位置控制的必需前置步骤。
 */
bool motor_position_restore(motor_position_t *p, float known_joint_position);

/** @brief 返回 0x08 状态位；p 非空，位定义见 MOTOR_POSITION_FLAG_*。 */
uint8_t motor_position_flags(const motor_position_t *p);

#endif
