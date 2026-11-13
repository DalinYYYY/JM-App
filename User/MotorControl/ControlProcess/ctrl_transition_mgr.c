/**
 * @file ctrl_transition_mgr.c
 * @brief 模式切换、软启动和停机参考过渡管理。
 */
/* ctrl_transition_mgr.c */
#include "ctrl_transition_mgr.h"
#include "system_state.h" /* 完整定义 system_state_t（头文件仅前向声明） */
#include "motor_info.h"	 /* motor_info_t: softstart 持久化镜像 */
#include <string.h>

/** @brief 初始化过渡管理器 */
void transition_mgr_init(transition_mgr_t *mgr, float dt)
{
	memset(mgr, 0, sizeof(*mgr));
	transition_init(&mgr->trans);
	ref_smooth_cfg_init_defaults(&mgr->smooth_cfg);
	mgr->target_run_state = RUN_STATE_IDLE;
	mgr->dt = (dt > 0.0f) ? dt : 1.0e-4f; /* 默认 100µs，供 rate 模式算 duration */
}

/** @brief 顶层状态变化通知（替代 top_fsm_switch 内的 transition_force_complete） */
void transition_mgr_on_top_fsm_change(transition_mgr_t *mgr, top_fsm_e new_state)
{
	/* 退出 RUN 或进入 FAULT/SAFETY：立即结束过渡，中止停机延迟 */
	(void)new_state;
	mgr->stop_pending = false;
	mgr->force_stop_ramp = false;
	transition_force_complete(&mgr->trans);
	transition_profile_reset(&mgr->profile);
}

/** @brief 模式切换请求（替代 run_state_switch 内的 transition_start） */
void transition_mgr_on_mode_switch(transition_mgr_t *mgr,
								   run_state_e new_state,
								   uint32_t trans_count,
								   const motor_ref_t *cur_ref)
{
	if (new_state >= RUN_STATE_MAX)
		return;
	mgr->target_run_state = new_state;
	transition_profile_reset(&mgr->profile);
	transition_start(&mgr->trans, trans_count, cur_ref, mgr->smooth_cfg.shape);
}

/**
 * @brief 构造 STOP 零目标 cmd：保持当前 run_state，目标渐变到零
 * @details POSITION 类停在当前 ref.pos（不漂移），其余模式目标清零。
 *          每拍调用：防止 stop_pending 期间协议层写入新目标。 */
static void apply_stop_cmd(system_state_t *sys)
{
	switch (sys->motor.run_state)
	{
		case RUN_STATE_POSITION:
		case RUN_STATE_POSITION_VELOCITY:
		case RUN_STATE_POSITION_TORQUE:
			/* POSITION 类：停在当前参考位置，前馈清零 */
			sys->motor.cmd.pos = sys->motor.ref.pos;
			sys->motor.cmd.vel = 0.0f;
			sys->motor.cmd.vel_ff = 0.0f;
			sys->motor.cmd.torque = 0.0f;
			sys->motor.cmd.torque_ff = 0.0f;
			break;
		case RUN_STATE_PROFILE_POSITION:
		case RUN_STATE_HOMING:
			sys->motor.cmd.pos = sys->motor.ref.pos;
			sys->motor.cmd.pp_flags = 0u;
			sys->motor.cmd.vel_ff = 0.0f;
			break;
		case RUN_STATE_VELOCITY:
		case RUN_STATE_PROFILE_VELOCITY:
		case RUN_STATE_JOG:
			sys->motor.cmd.vel = 0.0f;
			break;
		case RUN_STATE_TORQUE:
		case RUN_STATE_PROFILE_TORQUE:
			sys->motor.cmd.torque = 0.0f;
			break;
		case RUN_STATE_CYCLIC_POSITION:
			/* CSP 停在最新周期参考位置，不再跟随新的位置设定。 */
			if (!sys->motor.cyclic.stale)
				sys->motor.cyclic.pos = sys->motor.ref.pos;
			sys->motor.cyclic.stale = 1u;
			sys->motor.cyclic.vel = 0.0f;
			break;
		case RUN_STATE_PVT:
			/* PVT's own generator integrates its bounded deceleration. */
			sys->motor.cyclic.stale = 1u;
			break;
		case RUN_STATE_CYCLIC_VELOCITY:
		case RUN_STATE_CYCLIC_TORQUE:
			/* CSV/CST 由周期模块按既有斜率限制渐停到零。 */
			sys->motor.cyclic.stale = 1u;
			break;
		case RUN_STATE_CURRENT:
			sys->motor.cmd.id = 0.0f;
			sys->motor.cmd.iq = 0.0f;
			break;
		case RUN_STATE_PASSIVE_TORQUE:
			/* 被动恒转矩: 制动转矩归零, 电机随被测电机自由旋转 */
			sys->motor.load_sim.t_set = 0.0f;
			break;
		default:
			break;
	}
}

/** @brief STOP 请求：仅纯参考闭环模式支持停机过渡，构造零目标并置挂起标志 */
bool transition_mgr_on_stop(transition_mgr_t *mgr, system_state_t *sys)
{
	/* 模式切换过渡中停止：判据用目标模式（过渡期间 run_state 仍为旧值，
	 * 而输出参考已按目标模式量纲混合，缓起途中 STOP 即此场景） */
	run_state_e rs = sys->motor.run_state;
	bool mode_switching = (mgr->trans.state == TRANSITION_IN_PROGRESS &&
						   rs != mgr->target_run_state);
	if (mode_switching)
		rs = mgr->target_run_state;

	/* 不支持停机过渡的模式（MIT/HOLD/直控）：直接切 READY */
	switch (rs)
	{
		case RUN_STATE_POSITION:
		case RUN_STATE_POSITION_VELOCITY:
		case RUN_STATE_POSITION_TORQUE:
		case RUN_STATE_PROFILE_POSITION:
		case RUN_STATE_HOMING:
		case RUN_STATE_VELOCITY:
		case RUN_STATE_PROFILE_VELOCITY:
		case RUN_STATE_JOG:
		case RUN_STATE_TORQUE:
		case RUN_STATE_PROFILE_TORQUE:
		case RUN_STATE_CYCLIC_POSITION:
		case RUN_STATE_CYCLIC_VELOCITY:
		case RUN_STATE_CYCLIC_TORQUE:
		case RUN_STATE_CURRENT:
		case RUN_STATE_PVT:
		case RUN_STATE_PASSIVE_TORQUE: /* REF_CTRL_TORQUE 输出, 支持转矩渐减 */
			break;
		default:
			return false;
	}

	/* 模式切换过渡中：立即提交目标模式，保证 run_state 与输出参考量纲
	 * 一致（apply_stop_cmd 与停机渐变检测均依赖 run_state） */
	if (mode_switching)
		sys->motor.run_state = rs;
	mgr->target_run_state = rs;

	/* 过渡状态复位 IDLE（含进行中的模式切换/渐变与刚完成的 COMPLETED）：
	 * 停机渐变从当前混合参考接管。若保持 COMPLETED，下一拍 ref_smooth
	 * 检测会先做 COMPLETED→IDLE 复位并跳过本拍，零目标阶跃漏检，
	 * 参考瞬降为零且停机当拍即完成 */
	mgr->trans.state = TRANSITION_IDLE;

	/* 构造零目标 cmd */
	apply_stop_cmd(sys);
	if (rs == RUN_STATE_PROFILE_POSITION || rs == RUN_STATE_HOMING)
		sys->motor.pp.active = 0u;

	mgr->stop_pending = true;
	mgr->force_stop_ramp = false;
	return true;
}

/** @brief 电机过温使用：复用 STOP 零目标，忽略同模式平滑开关/阈值，强制渐停。 */
bool transition_mgr_on_fault_stop(transition_mgr_t *mgr, system_state_t *sys)
{
	/* 过温在用户 STOP 途中触发时接管已有渐变，不从头重启。 */
	if (mgr->stop_pending)
	{
		mgr->force_stop_ramp = true;
		return true;
	}
	if (!transition_mgr_on_stop(mgr, sys))
		return false;
	mgr->force_stop_ramp = true;
	return true;
}

/** @brief 取消停机渐变（STOP 后、渐变完成前收到新运动指令时调用） */
void transition_mgr_cancel_stop(transition_mgr_t *mgr)
{
	mgr->stop_pending = false;
	mgr->force_stop_ramp = false;
}

/**
 * @brief motor_info → 运行时 smooth_cfg 全量应用（启动加载 / 0xA3 镜像写 / 0xE7 hook 共用）。
 * softstart_valid=0 时恢复编译期默认；=1 时应用配置表参数。
 */
void transition_mgr_apply_softstart(transition_mgr_t *mgr, const motor_info_t *info)
{
	if (mgr == NULL || info == NULL)
		return;

	const AdvancedAlgoParam_t *ss = &info->blocks.advanced;
	if (ss->softstart_valid == 0u)
	{
		ref_smooth_cfg_init_defaults(&mgr->smooth_cfg);
		return;
	}

	ref_smooth_cfg_t *cfg = &mgr->smooth_cfg;
	cfg->enable = (ss->softstart_enable != 0u);
	cfg->shape = (ss->softstart_shape != 0u) ? TRANSITION_SHAPE_SCURVE : TRANSITION_SHAPE_LINEAR;
	cfg->smooth_duration = ss->softstart_duration;
	cfg->pos_rate = ss->softstart_pos_rate;
	cfg->vel_rate = ss->softstart_vel_rate;
	cfg->torque_rate = ss->softstart_torque_rate;
	cfg->current_rate = ss->softstart_current_rate;
	/* v1.12: thresh/fallback 已从 motor_info 精简,
	 * 运行时保持 ref_smooth_cfg_init_defaults 的编译期默认值 */
}

/** @brief 取过渡管理判据使用的浮点绝对值。 */
static float mgr_absf(float v)
{
	return (v < 0.0f) ? -v : v;
}

/**
 * @brief 渐变中目标再变化检测：主字段差异超触发阈值
 * @details 混合公式以启动时 old_ref 为锚（out = old×(1-r) + target×r），
 *          目标中途变化时输出瞬跳 Δtarget×ratio。检测到再变化后由
 *          blend_restart 以当前输出为起点重启渐变，恢复连续。
 *          阈值复用 ref_smooth 的触发阈值：小于阈值的目标微调不重启，
 *          跳变量小于阈值可接受。
 */
static bool blend_target_changed(const transition_t *trans,
								 const motor_ref_t *raw,
								 const ref_smooth_cfg_t *cfg)
{
	switch (raw->ctrl_type)
	{
		case REF_CTRL_POSITION:
			return mgr_absf(raw->pos - trans->target_ref.pos) > cfg->pos_thresh;
		case REF_CTRL_VELOCITY:
			return mgr_absf(raw->vel - trans->target_ref.vel) > cfg->vel_thresh;
		case REF_CTRL_TORQUE:
			return mgr_absf(raw->torque - trans->target_ref.torque) > cfg->torque_thresh;
		case REF_CTRL_CURRENT:
			return mgr_absf(raw->id - trans->target_ref.id) > cfg->current_thresh ||
				   mgr_absf(raw->iq - trans->target_ref.iq) > cfg->current_thresh;
		default:
			return false;
	}
}

/**
 * @brief 以 cur_out 为起点、朝 raw 目标重启渐变
 * @details 时长优先按速率模式计算（|Δ|/rate），回退 smooth_duration；
 *          跨模式重定向保留原切换剩余时长作为下限。
 *          全部无效则强制完成（下拍透传目标）。
 *          重启后 elapsed=0，transition_update 首拍重新登记 target_ref。
 */
static void blend_restart(transition_mgr_t *mgr, const motor_ref_t *raw,
						  const motor_ref_t *cur_out, uint32_t min_duration)
{
	uint32_t dur = transition_calc_duration_by_rate(raw, cur_out,
													&mgr->smooth_cfg, mgr->dt);
	if (dur == 0)
		dur = mgr->smooth_cfg.smooth_duration;
	if (dur < min_duration)
		dur = min_duration;
	if (dur == 0)
	{
		transition_force_complete(&mgr->trans);
		return;
	}
	transition_start(&mgr->trans, dur, cur_out, mgr->smooth_cfg.shape);
}

/**
 * @brief 逐拍生成参考的模式在切换期间持续更新目标。它们的轨迹或实时控制律
 * 本身会改变目标；若按静态目标的阈值重启，持续运动可能永远无法提交。
 * 过渡器仍每拍将当前目标与源参考混合，并在既定时长内完成切换。
 */
static bool transition_target_is_dynamic(run_state_e mode)
{
	return mode == RUN_STATE_PROFILE_POSITION || mode == RUN_STATE_HOMING ||
	       mode == RUN_STATE_JOG ||
	       mode == RUN_STATE_PROFILE_VELOCITY || mode == RUN_STATE_PROFILE_TORQUE ||
	       mode == RUN_STATE_CYCLIC_POSITION || mode == RUN_STATE_CYCLIC_VELOCITY ||
	       mode == RUN_STATE_CYCLIC_TORQUE ||
	       mode == RUN_STATE_PVT ||
	       mode == RUN_STATE_MIT || mode == RUN_STATE_PASSIVE_TORQUE;
}

/** @brief 被动模式的即时卸载约束优先于通用参考混合，不能混回旧方向力矩。 */
static void apply_passive_torque_limit(motor_ctrl_t *ctrl)
{
	float limit = ctrl->load_sim.torque_out;
	if (limit >= 0.0f)
	{
		if (ctrl->ref.torque < 0.0f) ctrl->ref.torque = 0.0f;
		if (ctrl->ref.torque > limit) ctrl->ref.torque = limit;
	}
	else
	{
		if (ctrl->ref.torque > 0.0f) ctrl->ref.torque = 0.0f;
		if (ctrl->ref.torque < limit) ctrl->ref.torque = limit;
	}
	ctrl->ref.torque_ff = 0.0f;
}

/** @brief 过渡管理器每拍处理：模式切换过渡/同模式渐变/STOP 停机过渡统一调度 */
void transition_mgr_step(transition_mgr_t *mgr, system_state_t *sys)
{
	/* 停机渐变进行中每拍锁定零目标，覆盖协议或其他路径对 cmd 的写入。 */
	if (mgr->stop_pending)
		apply_stop_cmd(sys);

	if (mgr->trans.state == TRANSITION_IN_PROGRESS)
	{
		/* 模式切换过渡中：dispatch 目标模式生成 new_ref。
		 * dispatch 会覆盖 sys->motor.ref，先保存当前混合输出（重启起点） */
		motor_ref_t cur_out = sys->motor.ref;
		run_state_e old = sys->motor.run_state;
		sys->motor.run_state = mgr->target_run_state;
		motor_ctrl_dispatch(&sys->motor);
		motor_ref_t new_ref = sys->motor.ref;
		transition_profile_step(&mgr->profile, &sys->motor,
		                        mgr->target_run_state, &new_ref);
		sys->motor.run_state = old;

		/* 首拍处理：跨量纲锚定 + 按速率模式重算过渡时长 */
		if (mgr->trans.elapsed == 0)
		{
			/* 跨量纲切换时，新量纲主字段在旧参考中为陈旧值（如 VEL→POS
			 * 时 old_ref.pos 停留在使能时刻，电机实际已转出很远）。
			 * 用反馈重新锚定，保证切换瞬间参考≈当前实际值，
			 * 避免位置环巨大初始误差引发猛烈动作 */
			if (mgr->trans.old_ref.ctrl_type != new_ref.ctrl_type)
			{
				switch (new_ref.ctrl_type)
				{
					case REF_CTRL_POSITION:
						mgr->trans.old_ref.pos = sys->motor.fb.pos;
						break;
					case REF_CTRL_VELOCITY:
						mgr->trans.old_ref.vel = sys->motor.fb.vel;
						break;
					case REF_CTRL_TORQUE:
						mgr->trans.old_ref.torque = (mgr->trans.old_ref.ctrl_type == REF_CTRL_IDLE)
						                               ? 0.0f : sys->motor.fb.torque;
						break;
					case REF_CTRL_CURRENT:
						/* 停止输出没有需要承接的电流给定。以单拍 ADC 噪声
						 * 起步会把噪声变成持续整段过渡的驱动命令，甚至先
						 * 反向出力；仅运行中的跨模式切换才承接实测电流。 */
						if (mgr->trans.old_ref.ctrl_type == REF_CTRL_IDLE)
						{
							mgr->trans.old_ref.id = 0.0f;
							mgr->trans.old_ref.iq = 0.0f;
						}
						else
						{
							mgr->trans.old_ref.id = sys->motor.fb.id;
							mgr->trans.old_ref.iq = sys->motor.fb.iq;
						}
						break;
					default:
						break;
				}
			}

			/* 按速率计算所需时长，但不能短于配置的跨模式过渡时长。
			 * 自带逐拍轨迹的模式首拍差异可能很小，直接覆盖 trans_count
			 * 会令切换在一两拍内完成。零时长仅供扫频等专门策略使用。 */
			if (mgr->trans.duration > 0u)
			{
				uint32_t dur = transition_calc_duration_by_rate(&new_ref,
																 &mgr->trans.old_ref,
																 &mgr->smooth_cfg,
																 mgr->dt);
				if (dur > mgr->trans.duration)
					mgr->trans.duration = dur;
			}
		}
		else if (!transition_target_is_dynamic(mgr->target_run_state) &&
		         blend_target_changed(&mgr->trans, &new_ref, &mgr->smooth_cfg))
		{
			uint32_t remaining = (mgr->trans.duration > mgr->trans.elapsed)
			                         ? mgr->trans.duration - mgr->trans.elapsed : 1u;
			blend_restart(mgr, &new_ref, &cur_out, remaining);
		}

		/* blend */
		motor_ref_t mixed_ref;
		bool done = transition_update(&mgr->trans, &new_ref, &mixed_ref, mgr->dt);
		/* PP/回零已从当前反馈位置、速度起规划，位置和速度前馈必须成对
		 * 透传。再与静止旧参考 blend 会压低初速，且混合位置的导数与
		 * 混合速度前馈不一致，令位置环先刹停再追赶。保留过渡计时和
		 * 模式提交逻辑，仅由轨迹自身的 acc/dec/jerk 约束生成参考。 */
		if (mgr->target_run_state == RUN_STATE_PROFILE_POSITION ||
		    mgr->target_run_state == RUN_STATE_HOMING ||
		    mgr->target_run_state == RUN_STATE_PVT ||
		    mgr->target_run_state == RUN_STATE_CYCLIC_POSITION ||
		    mgr->target_run_state == RUN_STATE_CYCLIC_VELOCITY ||
		    mgr->target_run_state == RUN_STATE_CYCLIC_TORQUE)
			mixed_ref = new_ref;
		sys->motor.ref = mixed_ref;

		if (done)
			sys->motor.run_state = mgr->target_run_state;
	}
	else
	{
		/* 无模式切换过渡：dispatch + 同模式渐变检测 */
		motor_ref_t prev_ref = sys->motor.ref;
		motor_ctrl_dispatch(&sys->motor);
		transition_profile_step(&mgr->profile, &sys->motor,
		                        sys->motor.run_state, &sys->motor.ref);

		/* 同模式目标值渐变：突变超阈值时启动参考层 blend。
		 * 判据用 sys->motor.run_state（白名单排除 MIT/HOLD/直控）。
		 * dt 取自 mgr->dt（运行期可配），供 rate 模式算 duration。 */
		if (mgr->force_stop_ramp && mgr->trans.state == TRANSITION_IDLE)
		{
			/* 过温需确实逐渐到零，仍采用缓启动速率/形状；关闭普通
			 * 同模式平滑或阈值未超出时，也不产生目标阶跃。 */
			uint32_t dur = transition_calc_duration_by_rate(&sys->motor.ref,
											 &prev_ref, &mgr->smooth_cfg, mgr->dt);
			if (dur == 0u)
				dur = mgr->smooth_cfg.smooth_duration;
			if (dur < 2u)
				dur = 2u;
			transition_start(&mgr->trans, dur, &prev_ref, mgr->smooth_cfg.shape);
		}
		else
		{
			transition_ref_smooth_check(&mgr->trans, sys->motor.run_state,
										&sys->motor.ref, &prev_ref,
										&mgr->smooth_cfg, mgr->dt);
		}
		if (mgr->trans.state == TRANSITION_IN_PROGRESS)
			mgr->target_run_state = sys->motor.run_state;

		/* 渐变进行中：对参考做线性混合，消除目标阶跃 */
		if (mgr->trans.state == TRANSITION_IN_PROGRESS)
		{
			/* 渐变中目标再变化：混合公式以启动时 old_ref 为锚，
			 * 目标平移会使输出瞬跳 Δtarget×ratio。以当前输出为起点
			 * 重启渐变，恢复连续（降速途中改目标即此场景）。
			 * elapsed>0 守卫：本拍 check 刚启动的渐变 target_ref 尚未
			 * 登记（仍是上一次渐变的陈旧值），跳过检测 */
			if (mgr->trans.elapsed > 0 &&
				blend_target_changed(&mgr->trans, &sys->motor.ref, &mgr->smooth_cfg))
				blend_restart(mgr, &sys->motor.ref, &prev_ref, 0u);

			motor_ref_t mixed_ref;
			transition_update(&mgr->trans, &sys->motor.ref, &mixed_ref, mgr->dt);
			sys->motor.ref = mixed_ref;
		}

		/* STOP 延迟过渡完成检测：渐变完成(COMPLETED)或无需渐变(IDLE) */
		if (mgr->stop_pending)
		{
			bool done = (mgr->trans.state == TRANSITION_COMPLETED ||
			             mgr->trans.state == TRANSITION_IDLE);
			if (sys->motor.run_state == RUN_STATE_JOG ||
			    sys->motor.run_state == RUN_STATE_PROFILE_VELOCITY)
				/* profile.vel 是规划参考，不是有噪声的实测速度。
				 * approach 会精确钳到零；0.5 rad/s 容差会截断低速减速段，
				 * 使 STOP 提前撤掉闭环制动，低速起停甚至一拍就退出。 */
				done = done && mgr->profile.vel == 0.0f;
			else if (sys->motor.run_state == RUN_STATE_PROFILE_TORQUE)
				done = done && mgr->profile.torque <= 0.01f &&
				       mgr->profile.torque >= -0.01f;
			else if (sys->motor.run_state == RUN_STATE_PASSIVE_TORQUE)
				done = done && sys->motor.load_sim.torque_out == 0.0f;
			else if (sys->motor.run_state == RUN_STATE_CYCLIC_VELOCITY)
				done = done && sys->motor.cyclic.vel_out == 0.0f;
			else if (sys->motor.run_state == RUN_STATE_CYCLIC_TORQUE)
				done = done && sys->motor.cyclic.torque_out == 0.0f;
			else if (sys->motor.run_state == RUN_STATE_PVT)
				done = done && sys->motor.cyclic.vel == 0.0f;
			else if (sys->motor.run_state == RUN_STATE_PROFILE_POSITION ||
			         sys->motor.run_state == RUN_STATE_HOMING)
				done = done && sys->motor.pp.vel <= 0.5f &&
				       sys->motor.pp.vel >= -0.5f &&
				       mgr_absf(sys->motor.pp.target - sys->motor.pp.pos) <= 0.01f;
			if (done)
			{
				mgr->stop_pending = false;
				mgr->force_stop_ramp = false;
				sys->motor.ref.ctrl_type = REF_CTRL_IDLE;
				top_fsm_switch(sys, TOP_FSM_READY);
			}
		}
	}

	/* 模式切换/故障渐停仍走通用过渡计时；最终输出必须服从本拍负载
	 * 模型的方向与幅值，防止 old_ref 在零速或换向时重新注入力矩。 */
	if (sys->motor.ref.ctrl_type == REF_CTRL_TORQUE &&
	    ((mgr->trans.state == TRANSITION_IN_PROGRESS) ? mgr->target_run_state :
	      sys->motor.run_state) == RUN_STATE_PASSIVE_TORQUE)
		apply_passive_torque_limit(&sys->motor);
}
