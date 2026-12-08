/**
 * @file calib_mgr.c
 * @brief 标定管理器：按 level 路由到级别模块，管理标定状态机
 */
#include "calib_mgr.h"
#include "calib_config.h"
#include <string.h>
#include <math.h>

/* ---- 各级别模块导出的 ops（前向声明） ---- */
extern const calib_level_ops_t calib_level1_ops;
extern const calib_level_ops_t calib_level2_ops;
extern const calib_level_ops_t calib_level3_ops;
extern const calib_level_ops_t calib_level4_ops;
extern const calib_level_ops_t calib_level5_ops;
extern const calib_level_ops_t calib_level6_ops;
extern const calib_level_ops_t calib_level7_ops;

/* ---- level → ops 调度表（索引 1-7，0 保留） ---- */
static const calib_level_ops_t *s_level_table[CALIB_LEVEL_MAX] = {
	[0] = NULL,
	[CALIB_LEVEL1_DRIVER] = &calib_level1_ops,
	[CALIB_LEVEL2_MOTOR] = &calib_level2_ops,
	[CALIB_LEVEL3_ENCODER] = &calib_level3_ops,
	[CALIB_LEVEL4_TORQUE] = &calib_level4_ops,
	[CALIB_LEVEL5_NONLINEAR] = &calib_level5_ops,
	[CALIB_LEVEL6_SYSTEM] = &calib_level6_ops,
	[CALIB_LEVEL7_AUTO] = &calib_level7_ops,
};

/* ---- 管理器私有状态 ---- */
static struct
{
	calib_io_t io; /* 硬件访问接口（motor + param + dt） */
	calib_status_t status;
	int8_t phase_seq_direction; /* 同一次标定会话的独立相序测量。 */
	const calib_level_ops_t *active_ops;
} s_mgr;

static uint64_t s_done_mask = 0;   /* 已完成子模式位图（CALIB_DONE_*）*/
static uint32_t s_global_tick = 0; /* 单次标定全局 tick 计数（超时保护）*/
static uint32_t s_timeout_ticks;

/** @brief 初始化标定管理器 */
void calib_mgr_init(struct dev_motor *motor, motor_param_t *param, float dt)
{
	memset(&s_mgr, 0, sizeof(s_mgr));
	s_done_mask = 0u;
	s_mgr.io.motor = motor;
	s_mgr.io.param = param;
	s_mgr.io.dt = dt;
	s_mgr.status.state = CALIB_STATE_IDLE;
}

/** @brief 获取标定硬件访问接口（供各 level 模块访问 dev_motor_t/param/dt） */
const calib_io_t *calib_mgr_get_io(void)
{
	return &s_mgr.io;
}

/** @brief 启动一次标定 */
bool calib_mgr_start(uint8_t level, uint8_t submode)
{
	uint8_t method = level == CALIB_LEVEL5_NONLINEAR && submode == CALIB_L5_COGGING
		? CALIB_COG_VELOCITY : 0u;
	return calib_mgr_start_method(level, submode, method);
}

bool calib_mgr_start_method(uint8_t level, uint8_t submode, uint8_t method)
{
	if (level == 0 || level >= CALIB_LEVEL_MAX)
		return false;
	if (s_mgr.status.state == CALIB_STATE_RUNNING)
		return false;
	if (s_mgr.io.motor == NULL || s_mgr.io.param == NULL ||
	    !isfinite(s_mgr.io.dt) || s_mgr.io.dt < 0.00001f) return false;
	if (level == CALIB_LEVEL5_NONLINEAR && submode == CALIB_L5_COGGING)
	{
		if (method < CALIB_COG_POSITION_CRAWL || method > CALIB_COG_VELOCITY) return false;
#if !CALIB_CFG_L5_COG_STATIC_ENABLE
		if (method == CALIB_COG_STATIC_POINT) return false;
#endif
	}
	else if (method != 0u) return false;

	/* 前置依赖检查（submode 越界则跳过，交由 level 的 start 校验 submode 合法性）*/
	if (submode >= 1 && submode < CALIB_LEVEL_MAX)
	{
		/* 仅四个子模式存在依赖，避免为其保留 512B 稀疏表。 */
		uint64_t dep = 0u;
		if (level == CALIB_LEVEL2_MOTOR &&
		    (submode == CALIB_L2_INDUCTANCE_D || submode == CALIB_L2_INDUCTANCE_Q ||
		     submode == CALIB_L2_FLUX_LINKAGE))
			dep = CALIB_DONE_L2_RESISTANCE;
		else if (level == CALIB_LEVEL3_ENCODER && submode == CALIB_L3_DIRECTION)
			dep = CALIB_DONE_L3_ZERO_OFFSET;
		if (dep != 0 && (s_done_mask & dep) != dep)
		{
			s_mgr.status.state = CALIB_STATE_FAILED;
			s_mgr.status.progress = 0;
			s_mgr.status.fail_reason = CALIB_FAIL_DEP_NOT_MET;
			s_mgr.status.detail = CALIB_DETAIL_NONE;
			return false;
		}
	}

	const calib_level_ops_t *ops = s_level_table[level];
	if (ops == NULL || ops->start == NULL)
		return false;

	/* start 返回 false 表示 submode 不支持 */
	s_mgr.io.method = method;
	if (!ops->start(submode, s_mgr.io.param, s_mgr.io.dt))
		return false;

	s_mgr.active_ops = ops;
	s_mgr.status.state = CALIB_STATE_RUNNING;
	s_mgr.status.progress = 0;
	s_mgr.status.level = level;
	s_mgr.status.submode = submode;
	s_mgr.status.step = 0;
	if (level != CALIB_LEVEL7_AUTO)
		s_mgr.status.step_total = 0;
	s_mgr.status.fail_reason = CALIB_FAIL_NONE; /* 启动成功，清失败原因 */
	s_mgr.status.detail = CALIB_DETAIL_NONE;
	s_global_tick = 0;                          /* 重置全局超时计数 */
	{
		float timeout = CALIB_CFG_GLOBAL_TIMEOUT_S;
#if CALIB_CFG_L5_COG_STATIC_ENABLE
		if (method == CALIB_COG_STATIC_POINT) timeout = CALIB_CFG_L5_COG_STATIC_TIMEOUT_S;
		else
#endif
		if (method == CALIB_COG_POSITION_CRAWL) timeout = CALIB_CFG_L5_COG_CRAWL_TIMEOUT_S;
		s_timeout_ticks = (uint32_t)(timeout / s_mgr.io.dt);
	}
	return true;
}

/** @brief 周期推进标定（motor_control_loop 的 CALIB 态调用） */
calib_state_e calib_mgr_poll(void)
{
	if (s_mgr.status.state != CALIB_STATE_RUNNING || s_mgr.active_ops == NULL)
		return s_mgr.status.state;

	/* 全局超时保护 */
	if (++s_global_tick >= s_timeout_ticks)
	{
		s_mgr.status.state = CALIB_STATE_FAILED;
		s_mgr.status.fail_reason = CALIB_FAIL_TIMEOUT;
		/* 调当前 level 的 abort 清理硬件 */
		if (s_mgr.active_ops->abort)
			s_mgr.active_ops->abort();
		return s_mgr.status.state;
	}

	calib_state_e st = s_mgr.active_ops->poll();
	s_mgr.status.state = st;

	if (st == CALIB_STATE_DONE)
	{
		s_mgr.status.progress = 100;
		s_mgr.status.fail_reason = CALIB_FAIL_NONE;
		s_mgr.status.detail = CALIB_DETAIL_NONE;
		calib_mgr_mark_done(s_mgr.status.level, s_mgr.status.submode);
	}
	else if (st == CALIB_STATE_FAILED)
	{
		/* level 模块未设置具体失败原因时，默认记为超时 */
		if (s_mgr.status.fail_reason == CALIB_FAIL_NONE)
			s_mgr.status.fail_reason = CALIB_FAIL_TIMEOUT;
	}

	return st;
}

/** @brief 查询标定状态 */
calib_status_t calib_mgr_get_status(void)
{
	return s_mgr.status;
}

/** @brief level 模块上报当前步骤号（单步标定用） */
void calib_mgr_set_step(uint8_t step)
{
	/* L7 的 step 属于外层序列，子项内部步骤不能覆盖它。 */
	if (s_mgr.status.level != CALIB_LEVEL7_AUTO)
		s_mgr.status.step = step;
}

void calib_mgr_set_progress(uint8_t progress)
{
	if (s_mgr.status.state != CALIB_STATE_RUNNING)
		return;
	uint16_t value = progress > 99u ? 99u : progress;
	if (s_mgr.status.level == CALIB_LEVEL7_AUTO)
	{
		if (s_mgr.status.step_total == 0u)
			return;
		value = (100u * s_mgr.status.step + value) / s_mgr.status.step_total;
	}
	if (value > 99u) value = 99u; /* 仅 poll 确认 DONE 后置 100%。 */
	if (value > s_mgr.status.progress)
		s_mgr.status.progress = (uint8_t)value;
}

void calib_mgr_set_progress_ratio(float completed, float total)
{
	if (!isfinite(completed) || !isfinite(total) || completed < 0.0f || total <= 0.0f)
		return;
	calib_mgr_set_progress(completed >= total ? 100u : (uint8_t)(100.0f * (completed / total) + 0.5f));
}

/** @brief level 模块上报具体失败原因（覆盖 calib_mgr 默认的 TIMEOUT） */
void calib_mgr_set_fail_reason(calib_fail_reason_e reason)
{
	s_mgr.status.fail_reason = reason;
}

/** @brief 设置 0x97 细节码，用于区分同一个 fail_reason 下的具体分支。 */
void calib_mgr_set_detail(calib_detail_e detail)
{
	s_mgr.status.detail = (uint8_t)detail;
}

/** @brief L7 上报序列进度（当前步骤索引 + 总步数） */
void calib_mgr_set_l7_progress(uint8_t step, uint8_t step_total)
{
	s_mgr.status.step = step;
	s_mgr.status.step_total = step_total;
	if (s_mgr.status.level == CALIB_LEVEL7_AUTO && step_total != 0u)
		calib_mgr_set_progress(0u); /* 完成子项后推进基数；同一步内不回退。 */
}

/** @brief 强制中止当前标定 */
void calib_mgr_abort(void)
{
	s_mgr.phase_seq_direction = 0;
	s_mgr.status.fail_reason = CALIB_FAIL_ABORTED; /* 标记为被中止 */
	if (s_mgr.active_ops && s_mgr.active_ops->abort)
		s_mgr.active_ops->abort();
	s_mgr.status.state = CALIB_STATE_IDLE;
	s_mgr.status.progress = 0;
	s_mgr.active_ops = NULL;
	s_mgr.status.detail = CALIB_DETAIL_NONE;
}

/* ---- 标定完成标志管理 ---- */
void calib_mgr_set_phase_seq_direction(int8_t direction)
{
	s_mgr.phase_seq_direction = direction;
}

int8_t calib_mgr_get_phase_seq_direction(void)
{
	return s_mgr.phase_seq_direction;
}

/** @brief 标记某子模式已完成（标定 DONE 时由 level 模块或 calib_mgr_poll 调用） */
void calib_mgr_mark_done(uint8_t level, uint8_t submode)
{
	if (level >= 1 && level <= 7 && submode >= 1 && submode <= 8)
		s_done_mask |= CALIB_DONE_BIT(level, submode);
}
