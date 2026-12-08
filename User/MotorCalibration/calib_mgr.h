/**
 * @file calib_mgr.h
 * @brief L1 至 L7 标定会话的调度、状态及失败原因管理。
 */
#ifndef __CALIB_MGR_H__
#define __CALIB_MGR_H__

#include "calib_types.h"

/**
 * @brief 初始化标定管理器
 * @param motor 底层电机设备指针（FOC/编码器/半桥，供标定模块直接操作硬件）
 * @param param 电机参数指针（标定结果写入此结构）
 * @param dt    控制周期(s)
 */
void calib_mgr_init(struct dev_motor *motor, motor_param_t *param, float dt);

/**
 * @brief 启动一次标定
 * @param level 标定级别（1-7，对应 CALIB_LEVEL1~7）
 * @param submode 子模式（各级别内定义，见 calib_types.h）
 * @return true 启动成功 / false 已在标定中或级别无效
 */
bool calib_mgr_start(uint8_t level, uint8_t submode);

/** @brief 带方案启动；L5.1 method=1/2/3，其余子项 method=0。 */
bool calib_mgr_start_method(uint8_t level, uint8_t submode, uint8_t method);

/** @brief 上报子项百分比；管理器单调合并 L7 总进度，运行中最多 99%。 */
void calib_mgr_set_progress(uint8_t progress);

/** @brief 按已完成/总工作量四舍五入到 1%，支持 tick、采样数、角度；忽略非法量。 */
void calib_mgr_set_progress_ratio(float completed, float total);

/**
 * @brief 周期推进标定（motor_control_loop 的 CALIB 态调用）
 * @return 当前标定状态
 */
calib_state_e calib_mgr_poll(void);

/**
 * @brief 查询标定状态
 * @return : 当前标定状态的值拷贝，含级别、子模式、步骤和失败细节。
 */
calib_status_t calib_mgr_get_status(void);

/**
 * @brief level 模块上报当前步骤号（单步标定用）
 * @param step : 当前子模式步骤号，从 0 开始。
 * @note  level 模块在 calib_step_next 推进到新 step 时调用,
 * 使 0x97 查询能反映"卡在第几步"。step 从 0 开始。
 * L7 下忽略子项内部步骤，保留外层序列索引。
 */
void calib_mgr_set_step(uint8_t step);

/**
 * @brief level 模块上报具体失败原因（覆盖 calib_mgr 默认的 TIMEOUT）
 * @param reason : 本次标定失败原因，见 calib_fail_reason_e。
 * @note  level 模块在判定 FAILED 时调用,设置具体原因如
 * CALIB_FAIL_OUT_OF_RANGE / CALIB_FAIL_SAMPLE_ABNORMAL 等。
 * 若不调用,calib_mgr 默认填 CALIB_FAIL_TIMEOUT。
 */
void calib_mgr_set_fail_reason(calib_fail_reason_e reason);

/**
 * @brief 设置 0x97 细节码，用于区分同一个 fail_reason 下的具体分支。
 * @param detail : 同一失败原因下的分支细节码，见 calib_detail_e。
 */
void calib_mgr_set_detail(calib_detail_e detail);

/**
 * @brief L7 上报序列进度（当前步骤索引 + 总步数）
 * @param step     当前步骤索引（0-based）
 * @param step_total L7 序列总步数
 * @note  同时设置 status.step 与 status.step_total, 供 0x97 查询。
 *        level/submode 不入此接口更新, 保持 calib_mgr_start 时写入的 L7/FULL_AUTO。
 */
void calib_mgr_set_l7_progress(uint8_t step, uint8_t step_total);

/**
 * @brief 强制中止当前标定
 */
void calib_mgr_abort(void);

/**
 * @brief 获取标定硬件访问接口（供各 level 模块访问 dev_motor_t/param/dt）
 * @return : 管理器内部硬件、运行参数与周期接口，不得释放。
 * @note  在 level 模块的 start/poll/abort 中调用，获取注入的硬件资源
 */
const calib_io_t *calib_mgr_get_io(void);

/**
 * @brief 标记某子模式已完成（标定 DONE 时由 level 模块或 calib_mgr_poll 调用）
 * @param level : 已完成级别，范围 1~7。
 * @param submode : 已完成子模式，定义见 calib_types.h。
 */
void calib_mgr_mark_done(uint8_t level, uint8_t submode);
/* 本轮 L2.1 实测方向，0 表示没有可用于 L3.2 交叉验证的测量。 */
void calib_mgr_set_phase_seq_direction(int8_t direction);
int8_t calib_mgr_get_phase_seq_direction(void);

#endif /* __CALIB_MGR_H__ */
