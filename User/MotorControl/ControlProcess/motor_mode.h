#ifndef __MOTOR_MODE_H__
#define __MOTOR_MODE_H__

#include "motor_control.h"

/**
 * @brief 模式处理函数统一签名
 * @details 每个运动模式导出一个此签名函数，由 motor_ctrl_dispatch 查表调用。
 *          函数内仅填充 ctrl->ref（参考输出），不执行任何环路计算。
 *          实时约束：可在电流环中断调用，禁止动态内存/阻塞/字符串格式化。
 * @param ctrl 电机控制上下文（含 run_state/cmd/fb/param/ref）
 */
typedef void (*motor_mode_fn)(motor_ctrl_t *ctrl);

/**
 * @brief 取得电机转角/输出轴转角的减速比，无量纲；小于 1 时回退到 1。
 * @param p 电机参数，调用方保证非空且参数已通过入口校验。
 * @note 电机额定值与 PID 保持电机侧单位，协议运动量使用输出轴单位。
 */
static inline float motor_mode_gear_ratio(const motor_param_t *p)
{
	return p->gearbox_param.gear_ratio >= 1.0f ? p->gearbox_param.gear_ratio : 1.0f;
}

/**
 * @brief 取得输出轴/电机轴力矩换算系数 G*效率，无量纲。
 * @param p 电机参数，调用方保证非空。
 * @return 力矩换算系数；效率不在 (0,1] 时按 1 计算。
 * @note 输出轴 Nm 除以此系数得到电机轴 Nm，电机轴反馈乘以此系数。
 */
static inline float motor_mode_torque_ratio(const motor_param_t *p)
{
	float eff = p->gearbox_param.gear_efficiency;
	return motor_mode_gear_ratio(p) * ((eff > 0.0f && eff <= 1.0f) ? eff : 1.0f);
}

/** @brief 将电机额定最高速度除以减速比，返回输出轴速度上限(rad/s)，p 非空。 */
static inline float motor_mode_output_max_speed(const motor_param_t *p)
{
	return p->motor_base.max_speed / motor_mode_gear_ratio(p);
}

/** @brief 将电机峰值力矩乘以减速比和效率，返回输出轴力矩上限(Nm)，p 非空。 */
static inline float motor_mode_output_peak_torque(const motor_param_t *p)
{
	return p->motor_base.peak_torque * motor_mode_torque_ratio(p);
}

/* 限幅辅助（公共，供各模式文件复用）*/
static inline float motor_mode_clamp(float v, float lo, float hi)
{
	return (v < lo) ? lo : (v > hi) ? hi
	                                : v;
}

/* ===== 前期实现的模式（每个模式一个文件）===== */
void motor_mode_idle_run(motor_ctrl_t *ctrl);             /* IDLE */
void motor_mode_hold_run(motor_ctrl_t *ctrl);             /* HOLD */
void motor_mode_open_loop_run(motor_ctrl_t *ctrl);        /* OPEN_LOOP / VOLTAGE_VECTOR */
void motor_mode_duty_run(motor_ctrl_t *ctrl);             /* DUTY_CYCLE */
void motor_mode_current_run(motor_ctrl_t *ctrl);          /* CURRENT / FIELD_WEAKENING / SENSORLESS */
void motor_mode_torque_run(motor_ctrl_t *ctrl);           /* TORQUE */
void motor_mode_mit_run(motor_ctrl_t *ctrl);              /* MIT */
void motor_mode_velocity_run(motor_ctrl_t *ctrl);         /* VELOCITY / VELOCITY_TORQUE */
void motor_mode_position_run(motor_ctrl_t *ctrl);         /* POSITION / POSITION_VELOCITY / POSITION_TORQUE */
void motor_mode_profile_position_run(motor_ctrl_t *ctrl); /* PP */
void motor_mode_homing_run(motor_ctrl_t *ctrl);           /* HOMING: 返回已有设备零点 */
void motor_mode_jog_run(motor_ctrl_t *ctrl);              /* JOG */
void motor_mode_profile_velocity_run(motor_ctrl_t *ctrl); /* PV */
void motor_mode_profile_torque_run(motor_ctrl_t *ctrl);   /* PT */
void motor_mode_test_sweep_run(motor_ctrl_t *ctrl);       /* TEST_SWEEP_FREQ */
void motor_mode_zero_force_run(motor_ctrl_t *ctrl);       /* ZERO_FORCE */
void motor_mode_load_sim_run(motor_ctrl_t *ctrl);         /* 负载模拟 0x60~0x67 */

/* 负载模拟运行时状态复位，模式进入时由 run_state_switch 调用 */
void motor_load_sim_reset(motor_ctrl_t *ctrl);

/* ===== Legacy fallback（未拆分模式的统一入口）===== */
void motor_mode_legacy_run(motor_ctrl_t *ctrl); /* 力控/轨迹/特殊/其他测试模式 */

#endif                                          /* __MOTOR_MODE_H__ */
