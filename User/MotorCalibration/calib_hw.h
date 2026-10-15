/**
 * @file calib_hw.h
 * @brief 标定电压会话、PWM 提交和编码器访问适配。
 */
#ifndef __CALIB_HW_H__
#define __CALIB_HW_H__

#include <stdbool.h>
#include "calib_types.h" /* 引入 dev_motor 前向声明与 motor_param_t */

/* ===================== 标定硬件访问会话 =====================
 * 封装"标定期间替换电角度回调 + 直接施加 dq 电压"的上下文。
 * 每个 level 模块在 start() 时持有一个本地 session，poll() 中传给 calib_hw_* 函数。
 * 系统单电机 + calib_mgr 保证同时只有一个标定活动，s_active 单例约束可接受。*/
typedef struct
{
	struct dev_motor *motor;    /* 目标电机设备 */
	float (*orig_ele_cb)(void); /* 保存的原始电角度回调，exit 时恢复 */
	float forced_ele_angle;     /* 标定期间强制使用的电角度(rad) */
} calib_hw_session_t;

/**
 * @brief 进入标定电压会话：保存并替换电角度回调，强制电角度=0
 * @param s : 硬件会话；保存原回调，须在退出时恢复。
 * @param m : 本次标定独占的电机设备。
 * @note 会话运行期间绕过正常电角度源；必须与 calib_hw_exit 成对使用。
 */
void calib_hw_enter(calib_hw_session_t *s, struct dev_motor *m);

/** @brief 闭环标定会话：保留转子角回调，旁路电流采样 LPF。配对调用 exit。 */
void calib_hw_enter_rotor(calib_hw_session_t *s, struct dev_motor *m);

/**
 * @brief 退出标定电压会话：撤销 PWM 输出，恢复原始电角度回调
 * @param s : 已经进入的硬件会话。
 * @note 先撤销 PWM，再恢复原电角度回调。
 */
void calib_hw_exit(calib_hw_session_t *s);

/**
 * @brief 施加 dq 电压（绕过电流环 PI，直接操作 FOC 链路 + SVPWM + 半桥）
 * @param theta 强制使用的电角度(rad)，用于标定期间固定电角度
 * @param s : 已进入的硬件会话。
 * @param ud : d 轴电压，单位 V。
 * @param uq : q 轴电压，单位 V。
 * @note 绕过电流 PI；按母线电压归一化后提交 PWM。
 */
void calib_hw_apply_voltage(calib_hw_session_t *s, float ud, float uq, float theta);

/**
 * @brief 在标定电压会话中按原转子角度采样 dq 电流。
 * @param s : 已进入的会话，原电角度回调必须有效。
 * @param id : 输出转子 d 轴电流(A)。
 * @param iq : 输出转子 q 轴电流(A)，与运行时力矩电流同坐标。
 * @return : true=采样有限；false=会话/回调无效或电流异常。
 * @note 先刷新 ADC，再临时使用原角度进行 Park；返回前恢复拖动角度
 *       回调，后续电压输出仍使用强制角度。仅在该标定的控制上下文调用。
 */
bool calib_hw_read_rotor_current(calib_hw_session_t *s, float *id, float *iq);

/**
 * @brief 撤销电压输出（PWM 三相置零）
 * @param m : 电机设备，调用方保证非空且半桥回调已绑定。
 */
void calib_hw_apply_zero(struct dev_motor *m);

/**
 * @brief 从已提交的 CCR 占空比重建端电压，按本拍 Park 角度返回 dq 电压(V)。
 * deadtime_v 是每相死区压降估计(V)，按实际三相电流方向补偿；并非端电压实测。
 * 虚拟电机直接读取模型电压，不扣死区。母线/时基/角度无效返回 false。
 * @param m : 电机设备及本拍 FOC/PWM 状态。
 * @param deadtime_v : 每相死区压降估计，单位 V，按实测相电流符号修正。
 * @param ud : 输出重建 d 轴端电压，单位 V。
 * @param uq : 输出重建 q 轴端电压，单位 V。
 * @return : true=重建成功；false=设备、指针或母线/时基/角度无效。
 * @note 这是由已提交占空比估算的端电压，不是电压传感器实测；虚拟模式读取模型电压。
 */
bool calib_hw_get_voltage_dq(const struct dev_motor *m, float deadtime_v,
                             float *ud, float *uq);

/**
 * @brief 获取编码器原始角度(°) [0,360)，不含 offset/dir 补偿（通过抽象层访问）
 * @param m : 电机设备，调用方保证非空且编码器回调已绑定。
 * @return : 原始编码器角，单位 deg。
 */
float calib_hw_get_encoder_raw_deg(struct dev_motor *m);

/**
 * @brief 获取编码器当前机械角度(°) [0,360)，含 offset/dir 补偿
 * @param m : 电机设备，调用方保证非空且编码器回调已绑定。
 * @return : 已补偿机械角，单位 deg。
 */
float calib_hw_get_encoder_mech_angle(struct dev_motor *m);

/**
 * @brief 施加交流注入电压（d 轴 DC + AC），用于低阻电机 R/Ld 辨识
 * @param ud_dc 直流偏置电压(V)
 * @param ud_ac 交流幅值(V)
 * @param freq_hz 交流频率(Hz)
 * @param tick 当前 tick 计数（用于计算相位）
 * @param theta 强制电角度(rad)
 * @param s : 已进入的硬件会话。
 */
void calib_hw_apply_ac_injection(calib_hw_session_t *s, float ud_dc, float ud_ac,
                                 float freq_hz, uint32_t tick, float theta);

#endif /* __CALIB_HW_H__ */
