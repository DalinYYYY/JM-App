/**
 * @file calib_config_runtime.h
 * @brief 标定参数运行期派生接口（替代 calib_config.h 中编译期派生宏）
 *
 * @details 从 motor_info_storage_get() 读取电机电气身份参数（R/Ld/Lq/flux/pole_pairs/
 *          peak_current/max_speed），运行期派生标定电压/时间/范围等参数。
 *          替代 calib_config.h 中从 MOTOR_* 宏编译期派生的 34 处常量。
 *
 *          未启用 USE_DEV_FLASH 的板：回退到 motor_profile.h 的 MOTOR_* 编译期值，
 *          行为与改造前完全一致（不支持运行期切换电机型号）。
 *
 * @note 由标定执行路径调用，无阻塞操作；身份快照使用静态存储。
 *       调用方须保证派生计算期间电气参数不被并发修改。
 */
#ifndef __CALIB_CONFIG_RUNTIME_H__
#define __CALIB_CONFIG_RUNTIME_H__

#include <stdint.h>
#include <stdbool.h>

/* ===================== 电机身份快照 =====================
 * 从 motor_info_storage_get()->blocks.motor_calib 读取的电机电气身份参数。
 * 未启用 USE_DEV_FLASH 时从 MOTOR_* 编译期宏构造（V1 等板回退行为）。*/
typedef struct
{
	float r;              /* 相电阻(Ω) */
	float ld;             /* d轴电感(H) */
	float lq;             /* q轴电感(H) */
	float flux;           /* 磁链(Wb) */
	uint32_t pole_pairs;  /* 极对数 */
	float peak_current;   /* 峰值电流(A) */
	float max_speed;      /* 最大转速(rad/s) */
	float dead_time_s;    /* PWM死区时间(秒) 死区电压派生用 */
	float pwm_freq_hz;    /* PWM载波频率(Hz) 死区电压派生用 */
} calib_motor_ident_t;

/**
 * @brief 获取当前电机身份快照（const 指针，全局单例，无需释放）。
 * 启用 USE_DEV_FLASH: 从 motor_info_storage_get() 读取
 * 未启用: 从 MOTOR_* 宏构造的静态实例返回
 * @return : 内部电机身份快照指针，不得释放；再次调用可能刷新同一快照。
 * @note 由标定执行路径使用，不保证多个并发调用的快照一致性。
 */
const calib_motor_ident_t *calib_motor_ident_get(void);

/* ===================== 基础派生参数 ===================== */
/**
 * @brief 计算当前电机 d 轴电气时间常数 Ld/R，单位 s。
 * @return : 当前派生值，单位：s。
 */
float calib_tau_s(void);
/**
 * @brief 按 CALIB_LOW_R_THRESHOLD 判断是否采用低阻电机标定参数。
 * @return : true=低阻电机；false=普通阻值电机。
 */
bool  calib_is_low_r(void);
/**
 * @brief 由峰值电流派生标准标定电流，并按电机阻值选择电流上限。
 * @return : 当前派生值，单位：A。
 */
float calib_test_current_a(void);
/**
 * @brief 派生电压辨识使用的电流设计值；低阻电机采用更高比例。
 * @return : 当前派生值，单位：A。
 */
float calib_test_current_actual_a(void);
/**
 * @brief 由死区时间、PWM 频率和母线电压估计每相死区压降。
 * @return : 当前派生值，单位：V。
 */
float calib_deadtime_voltage_v(void);

/* ===================== L2 R 辨识参数 ===================== */
/**
 * @brief 由设计测试电流和当前相电阻派生 R 辨识高档电压。
 * @return : 当前派生值，单位：V。
 */
float   calib_cfg_l2_r_test_voltage_v(void);
/**
 * @brief 派生 R 辨识低档电压，并保留死区压降余量。
 * @return : 当前派生值，单位：V。
 */
float   calib_cfg_l2_r_test_voltage_lo_v(void);
/**
 * @brief 按电气时间常数派生电阻测试等待拍数。
 * @return : 当前派生值，单位：标定拍数，基准为 CALIB_TICKS_PER_SEC。
 */
uint32_t calib_cfg_l2_r_test_ticks(void);
/**
 * @brief 取得电阻辨识的采样次数配置。
 * @return : 当前派生值，单位：采样次数。
 */
uint32_t calib_cfg_l2_r_sample_count(void);

/* ===================== L2 Ld 辨识参数 ===================== */
/**
 * @brief 派生普通阻值电机 d 轴电感高频交流电压幅值。
 * @return : 当前派生值，单位：V。
 */
float   calib_cfg_l2_ld_test_voltage_v(void);
/**
 * @brief 取得 d 轴电感辨识的采样次数配置。
 * @return : 当前派生值，单位：采样次数。
 */
uint32_t calib_cfg_l2_ld_sample_count(void);

/* ===================== L2 Lq 辨识参数 ===================== */
/**
 * @brief 派生普通阻值电机 q 轴电感高频交流电压幅值。
 * @return : 当前派生值，单位：V。
 */
float   calib_cfg_l2_lq_test_voltage_v(void);
/**
 * @brief 取得 q 轴电感辨识的采样次数配置。
 * @return : 当前派生值，单位：采样次数。
 */
uint32_t calib_cfg_l2_lq_sample_count(void);

/* ===================== L2 flux 辨识参数 ===================== */
/**
 * @brief 由最大转速派生磁链辨识的电机轴目标速度并限幅。
 * @return : 当前派生值，单位：电机轴 rad/s。
 */
float   calib_cfg_l2_flux_target_speed_clamped_rad_s(void);
/**
 * @brief 取得磁链辨识的采样次数配置。
 * @return : 当前派生值，单位：采样次数。
 */
uint32_t calib_cfg_l2_flux_sample_count(void);

/* ===================== 交流注入法参数 ===================== */
/**
 * @brief 按 Ld/R 派生交流注入频率，并限制在 5 至 200 Hz。
 * @return : 当前派生值，单位：Hz。
 */
float   calib_cfg_ac_inject_freq_hz(void);
/**
 * @brief 派生交流注入幅值，低阻电机保留有效电压下限。
 * @return : 当前派生值，单位：V。
 */
float   calib_cfg_ac_inject_amp_v(void);
/**
 * @brief 派生交流注入的直流偏置，低阻电机保留死区余量。
 * @return : 当前派生值，单位：V。
 */
float   calib_cfg_ac_inject_dc_v(void);
/**
 * @brief 按电气时间常数派生交流注入预热拍数。
 * @return : 当前派生值，单位：标定拍数，基准为 CALIB_TICKS_PER_SEC。
 */
uint32_t calib_cfg_ac_inject_warmup_ticks(void);
/**
 * @brief 将交流注入采样窗口量化为近似整周期，抑制直流泄漏。
 * @return : 当前派生值，单位：标定拍数，基准为 CALIB_TICKS_PER_SEC。
 */
uint32_t calib_cfg_ac_inject_total_ticks(void);

/* ===================== L2 相序识别参数 ===================== */
/**
 * @brief 取得含死区余量的相序扫描电压。
 * @return : 当前派生值，单位：V。
 */
float   calib_cfg_l2_phase_seq_voltage_v(void);
/**
 * @brief 将相序对齐等待时间换算为标定拍数。
 * @return : 当前派生值，单位：标定拍数，基准为 CALIB_TICKS_PER_SEC。
 */
uint32_t calib_cfg_l2_phase_seq_align_ticks(void);
/**
 * @brief 取得相序扫描需要累积的电角度 rad。
 * @return : 当前派生值，单位：电角度 rad。
 */
float   calib_cfg_l2_phase_seq_scan_target_rad(void);

/* ===================== L2 极对数辨识参数 ===================== */
/**
 * @brief 取得含死区余量的极对数扫描电压。
 * @return : 当前派生值，单位：V。
 */
float   calib_cfg_l2_pole_pairs_voltage_v(void);
/**
 * @brief 将极对数对齐等待时间换算为标定拍数。
 * @return : 当前派生值，单位：标定拍数，基准为 CALIB_TICKS_PER_SEC。
 */
uint32_t calib_cfg_l2_pole_pairs_align_ticks(void);
/**
 * @brief 取得极对数扫描每拍电角度增量 rad。
 * @return : 当前派生值，单位：电角度 rad。
 */
float   calib_cfg_l2_pole_pairs_dtheta_rad(void);
/**
 * @brief 派生极对数扫描总电角度，覆盖配置要求的最低电周期数。
 * @return : 当前派生值，单位：电角度 rad。
 */
float   calib_cfg_l2_pole_pairs_target_rad(void);

/* ===================== L3 编码器校准参数 ===================== */
/**
 * @brief 取得编码器零位对齐电压，含绕组电阻需求和死区余量。
 * @return : 当前派生值，单位：V。
 */
float   calib_cfg_l3_align_voltage_v(void);
/**
 * @brief 将编码器零位对齐时间换算为标定拍数。
 * @return : 当前派生值，单位：标定拍数，基准为 CALIB_TICKS_PER_SEC。
 */
uint32_t calib_cfg_l3_align_ticks(void);
/**
 * @brief 取得编码器零位采样次数配置。
 * @return : 当前派生值，单位：采样次数。
 */
uint32_t calib_cfg_l3_sample_count(void);
/**
 * @brief 取得编码器方向辨识使用的 q 轴电压。
 * @return : 当前派生值，单位：V。
 */
float   calib_cfg_l3_dir_voltage_v(void);
/**
 * @brief 将编码器方向辨识时间换算为标定拍数。
 * @return : 当前派生值，单位：标定拍数，基准为 CALIB_TICKS_PER_SEC。
 */
uint32_t calib_cfg_l3_dir_ticks(void);

/* ===================== L6 惯量辨识参数 ===================== */
/**
 * @brief 按峰值电流比例派生惯量辨识电流，并限制在配置上下限内。
 * @return : 当前派生值，单位：A。
 */
float calib_cfg_l6_inertia_test_current_a(void);
/**
 * @brief 派生惯量辨识电机轴转速阈值并限制在配置上下限内。
 * @return : 当前派生值，单位：电机轴 rad/s。
 */
float calib_cfg_l6_inertia_speed_limit_rad_s(void);

/* ===================== 标定结果合理性范围 ===================== */
/**
 * @brief 取得相电阻标定下限，兼顾当前电机比例和绝对安全下限。
 * @return : 当前派生值，单位：ohm。
 */
float calib_cfg_r_min_ohm(void);
/**
 * @brief 取得相电阻标定上限，单位 ohm。
 * @return : 当前派生值，单位：ohm。
 */
float calib_cfg_r_max_ohm(void);
/**
 * @brief 取得 d 轴电感标定下限，单位 H。
 * @return : 当前派生值，单位：H。
 */
float calib_cfg_ld_min_h(void);
/**
 * @brief 取得 d 轴电感标定上限，单位 H。
 * @return : 当前派生值，单位：H。
 */
float calib_cfg_ld_max_h(void);
/**
 * @brief 取得 q 轴电感标定下限，单位 H。
 * @return : 当前派生值，单位：H。
 */
float calib_cfg_lq_min_h(void);
/**
 * @brief 取得 q 轴电感标定上限，单位 H。
 * @return : 当前派生值，单位：H。
 */
float calib_cfg_lq_max_h(void);
/**
 * @brief 取得磁链标定下限，单位 Wb。
 * @return : 当前派生值，单位：Wb。
 */
float calib_cfg_flux_min_wb(void);
/**
 * @brief 取得磁链标定上限，单位 Wb。
 * @return : 当前派生值，单位：Wb。
 */
float calib_cfg_flux_max_wb(void);

#endif /* __CALIB_CONFIG_RUNTIME_H__ */
