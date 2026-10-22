/**
 * @file ctrl_transition_profile.h
 * @brief JOG/PV/PT 的速度或力矩轮廓约束。
 */
#ifndef CTRL_TRANSITION_PROFILE_H
#define CTRL_TRANSITION_PROFILE_H

#include "motor_control.h"

/* 过渡管理器持有的 JOG/PV/PT 参考变化状态。 */
typedef struct
{
	run_state_e mode;
	uint8_t active;
	float vel;
	float torque;
} transition_profile_state_t;

/**
 * @brief 清除轮廓激活标志，下次进入模式时从反馈重新建立起点。
 * @param state : 轮廓运行状态，调用方保证非空。
 */
void transition_profile_reset(transition_profile_state_t *state);
/**
 * @brief 对 JOG/PV 施加加减速约束，对 PT 施加力矩斜率；限速由级联层处理。
 * @param state : 轮廓运行状态，调用方保证非空。
 * @param ctrl : 控制配置和反馈，调用方保证非空且 dt 有效。
 * @param mode : 当前运行子模式；仅 JOG/PV/PT 修改参考。
 * @param ref : 输入原始参考并输出限速率后的参考；位置和速度为输出轴坐标。
 */
void transition_profile_step(transition_profile_state_t *state,
	                            const motor_ctrl_t *ctrl, run_state_e mode,
	                            motor_ref_t *ref);

#endif
