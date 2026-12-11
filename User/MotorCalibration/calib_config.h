/**
 * @file calib_config.h
 * @brief 标定方法开关、时序和判据的编译期配置。
 */
#ifndef __CALIB_CONFIG_H__
#define __CALIB_CONFIG_H__

/* ===================== 标定集中配置（与电机型号无关的常量）=====================
 * 所有与电机型号无关的标定可调参数集中于此。
 * 时间相关 TICK 数约定：控制环频率 10kHz（dt=100us）。
 *
 * 与电机型号相关的派生参数（基于 R/Ld/Lq/flux/pole_pairs/peak_current/max_speed）
 * 已迁移至 calib_config_runtime.h/c，运行期从 motor_info 读取派生。
 * 切换电机型号无需重编译固件，通过上位机 0xE7/0xEA 命令修改 motor_info 即可。
 */

#define CALIB_TICKS_PER_SEC 10000.0f

/* 临时 R/L 假标定：1=回填 motor_profile.h 的 MOTOR_R/LD/LQ，不施加辨识激励；
 * 0=恢复原有实测辨识。完成状态仅表示默认值回填成功，不代表实测通过。
 * 同时禁止 L5.3 用压降拟合的斜率覆盖 R；固化仍由原有 0xEA 命令完成。 */
#ifndef CALIB_CFG_L2_RL_USE_PROFILE
#define CALIB_CFG_L2_RL_USE_PROFILE 1
#endif
#if (CALIB_CFG_L2_RL_USE_PROFILE != 0) && (CALIB_CFG_L2_RL_USE_PROFILE != 1)
#error "CALIB_CFG_L2_RL_USE_PROFILE must be 0 or 1"
#endif

/* 电机分档识别阈值（与电机型号无关的通用阈值）*/
#define CALIB_LOW_R_THRESHOLD 0.5f

/* 测试电流安全上限（电源限流保护，与电机型号无关）*/
#define CALIB_CFG_MAX_TEST_CURRENT_A 1.5f

/* 标定施加电压幅值上限(√(ud²+uq²))，与电机型号无关 */
#define CALIB_CFG_MAX_VOLTAGE_MAG_V 7.0f

/* 常规标定全局兜底 120s；L5.1 爬行/静态由管理器分别使用 300s/900s。
 * 静态另有逐点超时，持续卡转和限流会提前停止。 */
#define CALIB_CFG_GLOBAL_TIMEOUT_S     120.0f
#define CALIB_CFG_GLOBAL_TIMEOUT_TICKS (uint32_t)(CALIB_CFG_GLOBAL_TIMEOUT_S * CALIB_TICKS_PER_SEC)

/* ===================== L1 驱动硬件底层参数（与电机无关）===================== */
#define CALIB_CFG_L1_ADC_OFFSET_SAMPLES 1000

/* ===================== L2 采样次数（与电机无关）===================== */
#define CALIB_CFG_L2_R_SAMPLE_COUNT    500
#define CALIB_CFG_L2_FLUX_SAMPLE_COUNT 5000 /* 10kHz 下至少 0.5s，避免仅取 20ms 局部波形 */

/* 普通阻值电机 Ld/Lq：固定角度对齐后，高频正弦整周期同步采样。
 * 12 拍/周期在 10kHz 下为 833Hz；幅值辨识不使用采样链的相位延迟估计。 */
#define CALIB_CFG_L2_L_PERIOD_TICKS       12u
#define CALIB_CFG_L2_L_WARMUP_CYCLES      32u
#define CALIB_CFG_L2_L_BLOCK_CYCLES       64u
#define CALIB_CFG_L2_L_BLOCK_COUNT        4u
#define CALIB_CFG_L2_LD_SAMPLE_COUNT      (CALIB_CFG_L2_L_PERIOD_TICKS * CALIB_CFG_L2_L_BLOCK_CYCLES * CALIB_CFG_L2_L_BLOCK_COUNT)
#define CALIB_CFG_L2_LQ_SAMPLE_COUNT      CALIB_CFG_L2_LD_SAMPLE_COUNT
#define CALIB_CFG_L2_L_RAMP_S             0.2f
#define CALIB_CFG_L2_L_ALIGN_MIN_S        0.5f
#define CALIB_CFG_L2_L_ALIGN_MAX_S        2.0f
#define CALIB_CFG_L2_L_STILL_S            0.2f
#define CALIB_CFG_L2_L_MOTION_WINDOW_S    0.01f
#define CALIB_CFG_L2_L_STILL_DEG          0.05f
#define CALIB_CFG_L2_L_MAX_TRAVEL_ELE_RAD 0.06f
#define CALIB_CFG_L2_L_MIN_AC_CURRENT_A   0.02f
#define CALIB_CFG_L2_L_NOISE_RATIO_MAX    0.05f
#define CALIB_CFG_L2_L_BLOCK_SPREAD_MAX   0.20f

/* ===================== L2 死区压降估计（与电机无关的保守值）===================== */
#define CALIB_CFG_L2_R_V_DT_ESTIMATE_V 0.5f

/* ===================== L2 flux 稳速判断（与电机无关）===================== */
#define CALIB_CFG_L2_FLUX_SPEED_STABLE_WINDOW 1000u /* 10kHz 下连续稳速 100ms */
#define CALIB_CFG_L2_FLUX_SPEED_STABLE_RATIO  0.05f
#define CALIB_CFG_L2_FLUX_OMEGA_E_MIN_RAD_S   5.0f
#define CALIB_CFG_L2_FLUX_SPIN_TIME_S         2.0f
#define CALIB_CFG_L2_FLUX_MAX_TIME_S          8.0f
#define CALIB_CFG_L2_FLUX_MIN_ELE_CYCLES      2.0f
#define CALIB_CFG_L2_FLUX_STD_RATIO_MAX       0.10f
#define CALIB_CFG_L2_FLUX_D_AXIS_RATIO_MAX    0.25f /* 大 d 轴反电势提示电角度/零位不一致 */
#define CALIB_CFG_L2_FLUX_SALIENCY_ERR_MAX    0.01f /* |Ld-Lq|*Ipeak / flux 的保守误差界 */
#define CALIB_CFG_L2_FLUX_CURLOOP_BW_HZ      500.0f
#define CALIB_CFG_L2_FLUX_SPEEDLOOP_BW_HZ    10.0f
#define CALIB_CFG_L2_FLUX_SPEED_RAMP_S       0.75f
#define CALIB_CFG_L2_FLUX_CURRENT_RAMP_S     0.05f

/* ===================== 交流注入采样次数（与电机无关）===================== */
/* 平均周期数: 噪声按 √N 压缩。5 周期(旧值)对 Ld 小信号方差抑制不足,
 * 提升到 20 周期(约 0.13s @153Hz), 方差再降 2 倍 */
#define CALIB_CFG_AC_INJECT_CYCLES       20u

/* ===================== L2 相序/极对数时间（与电机无关）===================== */
#define CALIB_CFG_L2_PHASE_SEQ_ALIGN_S      1.0f
#define CALIB_CFG_L2_PHASE_SEQ_SCAN_ELE_CYCLES 2u /* 相序开环扫描电周期数 */
#define CALIB_CFG_L2_POLE_PAIRS_ALIGN_S     1.0f
#define CALIB_CFG_L2_POLE_PAIRS_ELE_CYCLES  21u
#define CALIB_CFG_L2_POLE_PAIRS_ELE_FREQ_HZ 2.0f

/* ===================== L5.1 齿槽转矩扫描（与电机无关）===================== */
/* 三种方法均以真实转子角闭合 dq 电流环；表统一对应机械角 bin 中心。 */
/* 静态逐点法暂不使用，默认裁剪；置 1 或编译参数 -D...=1 恢复 method=2。 */
#ifndef CALIB_CFG_L5_COG_STATIC_ENABLE
#define CALIB_CFG_L5_COG_STATIC_ENABLE 0
#endif
#if (CALIB_CFG_L5_COG_STATIC_ENABLE != 0) && (CALIB_CFG_L5_COG_STATIC_ENABLE != 1)
#error "CALIB_CFG_L5_COG_STATIC_ENABLE must be 0 or 1"
#endif
#define CALIB_CFG_L5_COG_SPEED_RAD_S  0.5f    /* method=3 降低空间谐波对应的时间频率 */
#define CALIB_CFG_L5_COG_CRAWL_RAD_S  0.25f   /* method=1 位置轨迹速度 */
#define CALIB_CFG_L5_COG_ACCEL_RAD_S2 2.0f
#define CALIB_CFG_L5_COG_CURRENT_BW_HZ 500.0f
#define CALIB_CFG_L5_COG_VELOCITY_BW_HZ 15.0f
#define CALIB_CFG_L5_COG_CRAWL_VELOCITY_BW_HZ 15.0f /* 本地角增量测速，增加越过齿槽峰时的阻尼 */
#define CALIB_CFG_L5_COG_CRAWL_POSITION_BW_HZ 1.0f /* 位置带宽不超过临时速度环的 1/5 */
#define CALIB_CFG_L5_COG_LOCAL_VEL_TAU_S 0.005f /* 两种动态法的同帧角增量测速，避免依赖运行期 PLL */
#define CALIB_CFG_L5_COG_OUTER_DT_S   0.0005f /* 速度/位置环 2kHz */
#define CALIB_CFG_L5_COG_ROUND_SCAN   3.0f    /* 每方向采集圈数 */
#define CALIB_CFG_L5_COG_ROUND_SKIP   0.5f    /* 起步/换向过渡圈数(不累计) */
#define CALIB_CFG_L5_COG_STABLE_S     0.1f
#define CALIB_CFG_L5_COG_STABLE_RATIO 0.35f
#define CALIB_CFG_L5_COG_CRAWL_STABLE_RATIO 0.80f /* V1低速反馈抖动时，位置爬行允许更宽速度窗 */
#define CALIB_CFG_L5_COG_SPEED_FILTER_TAU_S 0.02f /* 稳速判据低通时间常数，抑制 V1 速度反馈尖峰 */
#define CALIB_CFG_L5_COG_START_TIMEOUT_S 10.0f /* 0.5 rad/s 过渡半圈约 6.3s */
#define CALIB_CFG_L5_COG_CRAWL_START_TIMEOUT_S 15.0f /* 位置爬行起步/换向稳速时间更宽 */
#define CALIB_CFG_L5_COG_COAST_SPEED_RAD_S 0.15f /* 速度闭环撤 PWM 判据，避免噪声卡在收尾 */
#define CALIB_CFG_L5_COG_CRAWL_COAST_SPEED_RAD_S 0.05f /* 位置爬行收尾仍保持低速门限 */
#define CALIB_CFG_L5_COG_POINT_SETTLE_S 0.05f
#define CALIB_CFG_L5_COG_POINT_SAMPLE_S 0.1f
#define CALIB_CFG_L5_COG_POINT_SPEED_RAD_S 0.01f
#define CALIB_CFG_L5_COG_POINT_ERR_BINS 0.25f
#define CALIB_CFG_L5_COG_POINT_TIMEOUT_S 2.0f
#define CALIB_CFG_L5_COG_CRAWL_TIMEOUT_S 300.0f
#define CALIB_CFG_L5_COG_STATIC_TIMEOUT_S 900.0f
#define CALIB_CFG_L5_COG_TABLE_MA_MAX 2000.0f /* 表幅值上限(mA), 超出判标定异常 */

/* ===================== L3 编码器校准时间（与电机无关）===================== */
#define CALIB_CFG_L3_ALIGN_TIME_S 2.0f
#define CALIB_CFG_L3_SAMPLE_COUNT 100
#define CALIB_CFG_L3_DIR_TIME_S   1.0f
/* 仅 L3.1 低阻电机：按 R 增加等效电流，不放大原死区电压裕量。 */
#define CALIB_CFG_L3_ZERO_CURRENT_BOOST_A 1.0f /* 另限峰值电流的 5% */

/* ===================== 极对数通用范围（与电机型号无关）===================== */
#define CALIB_CFG_R_MIN_OHM_SAFE 0.01f
#define CALIB_CFG_POLE_PAIRS_MIN 1
#define CALIB_CFG_POLE_PAIRS_MAX 24 /* 24 覆盖多极对电机(RS03=21, 轮毂电机可达23) */

/* 标定对齐电流安全上限(低阻电机突破 1.5A 默认上限, 保证足够对齐力矩)
 * RS03(R=0.1Ω, 额定13A) 用 6A 时电压=0.6V, 占空比 1.25%, 力矩 1.2Nm(电机端)
 * 6A 为 46% 额定, 短时标定(扫描10s)安全, 避免大电流持续导致绕组发热
 * 3A 时力矩不足导致极对数辨识偏低(实测21→20), 提升至 6A 修复 */
#define CALIB_CFG_ALIGN_CURRENT_MAX_A 6.0f

/* ===================== L6 惯量辨识参数（与电机无关）===================== */
/* 双向恒流加速法：恒流 ±I 往返加速，在速度窗 [v_a,v_b] 内 LSQ 回归斜率，
 * 往返取和抵消摩擦/磁滞负载转矩。开窗由运动触发（|v| 进入窗口），
 * 测试电流按飞行时长自适应缩放（小惯量自动减小电流拉长斜坡保证采样窗）。
 * 电流/转速上限派生见 calib_config_runtime.c。*/
#define CALIB_CFG_L6_INERTIA_SPEED_FRAC      0.3f    /* v_b = max_speed×0.3 再 clamp */
#define CALIB_CFG_L6_INERTIA_SPEED_MIN_RAD_S 5.0f    /* v_b 下限(rad/s) */
#define CALIB_CFG_L6_INERTIA_SPEED_MAX_RAD_S 50.0f   /* v_b 上限(rad/s 台架机械约束) */
#define CALIB_CFG_L6_INERTIA_VSTART_RAD_S    1.0f    /* v_a 开窗速度(rad/s) */
#define CALIB_CFG_L6_INERTIA_VSTOP_RAD_S     0.5f    /* 尝试间停机判定速度(rad/s) */
#define CALIB_CFG_L6_INERTIA_VHARD_FRAC      0.5f    /* 硬超速中止 = max_speed×0.5 */
#define CALIB_CFG_L6_INERTIA_CURRENT_FRAC    0.3f    /* 初始测试电流 = peak×0.3 */
#define CALIB_CFG_L6_INERTIA_CURRENT_MIN_A   0.3f    /* 初始电流下限(A) */
#define CALIB_CFG_L6_INERTIA_CURRENT_FLOOR_A 0.05f   /* 自适应电流下限(A) */
#define CALIB_CFG_L6_INERTIA_MAX_ATTEMPTS    4u      /* 最大测量尝试次数 */
#define CALIB_CFG_L6_INERTIA_LEAD_TICKS      500u    /* 相1开窗前导 50ms(PLL/电流环整定) */
#define CALIB_CFG_L6_INERTIA_PRE_TIMEOUT_TICKS  15000u /* 起动段超时 1.5s */
#define CALIB_CFG_L6_INERTIA_WIN_TIMEOUT_TICKS  15000u /* 采样窗超时 1.5s */
#define CALIB_CFG_L6_INERTIA_SETTLE_TICKS    15000u /* 尝试间停机等待上限 1.5s */
#define CALIB_CFG_L6_INERTIA_FLIGHT_TARGET_TICKS 3000u /* 目标飞行时长 300ms */
#define CALIB_CFG_L6_INERTIA_MIN_SAMPLES     200u   /* 每窗最小样本数(10kHz→20ms) */
#define CALIB_CFG_L6_INERTIA_MIN_ACCEL_RAD_S2 2.0f  /* 最小可辨识加速度(rad/s²) */
#define CALIB_CFG_L6_INERTIA_IQ_TRACK_RATIO  0.5f   /* iq̄/I 最低跟踪比(电压饱和检测) */
#define CALIB_CFG_L6_INERTIA_CURLOOP_BW_HZ   500.0f /* 标定用本地电流环带宽(Hz) */
#define CALIB_CFG_L6_INERTIA_PI_INTEG_MAX_V  5.0f   /* 电流 PI 积分限幅(V 抗饱和) */

#endif /* __CALIB_CONFIG_H__ */
