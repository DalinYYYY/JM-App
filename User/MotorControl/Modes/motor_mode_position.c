/**
 * @file motor_mode_position.c
 * @brief 位置模式：POSITION / POSITION_VELOCITY / POSITION_TORQUE
 *        轮廓位置模式：PP（梯形/S型速度曲线, 在线轨迹生成）及回到设备零点
 */
#include "motor_mode.h"
#include "jm_cmd_def.h"
#include <math.h>

/** @brief 生成输出轴位置参考及可选速度、力矩前馈。 */
void motor_mode_position_run(motor_ctrl_t *ctrl)
{
	motor_param_t *p = ctrl->param;
	motor_ref_t *ref = &ctrl->ref;
	float peak_t = motor_mode_output_peak_torque(p);

	ref->pos_profile = MOTOR_PID_PROFILE_POSITION;
	ref->vel_profile = MOTOR_PID_PROFILE_VELOCITY;
	ref->ctrl_type = REF_CTRL_POSITION;
	ref->pos = ctrl->cmd.pos;
	ref->vel_ff = 0.0f;

	switch (ctrl->run_state)
	{
		case RUN_STATE_POSITION_VELOCITY:
			ref->vel_ff = ctrl->cmd.vel;
			break;

		case RUN_STATE_POSITION_TORQUE:
			ref->torque = motor_mode_clamp(ctrl->cmd.torque, -peak_t, peak_t);
			break;

		case RUN_STATE_POSITION:
		default:
			break;
	}
}

/* ===== PP 轮廓位置模式（CiA402 Profile Position）=====
 * 在线轨迹生成：每拍按剩余距离的"减速约束速度"修正目标速度,
 *   v_allow = min(vmax, v_stop(剩余距离)), 曲线类型由速度逼近方式区分:
 *   - 梯形: 速度按 acc/dec 限幅直接逼近 v_des → 加减速度为折线
 *   - S型:  期望加速度先按 acc/dec 限幅, 再按 jerk 限幅逼近 → 加加速度受限
 * 不预计算分段时刻, 天然支持从任意初始速度规划, 剩余距离约束保证
 * 终点收敛(容差吸附 + 过冲保护), 残差由下游位置环消除。
 * pp_seq 变化时从反馈位置和在用速度参考（非速度模式取反馈初速）重规划。*/

#define PP_POS_TOL_A 1.0e-3f /* 终点位置容差(绝对) rad */
#define PP_POS_TOL_R 1.0e-5f /* 终点位置容差(相对, 覆盖大位置量级的浮点粒度) */

/**
 * @brief 检测到新命令(pp_seq 变化): 从当前反馈无扰起规划
 */
static void motor_pp_plan(motor_ctrl_t *ctrl)
{
	motor_pp_state_t *pp = &ctrl->pp;
	const motor_cmd_t *cmd = &ctrl->cmd;
	float max_spd = motor_mode_output_max_speed(ctrl->param);

	pp->seq = cmd->pp_seq;
	pp->active = 1u;
	pp->s_curve = ((cmd->pp_flags & JM_PP_FLAG_S_CURVE) != 0u) ? 1u : 0u;
	pp->pos = ctrl->fb.pos; /* 起点 = 当前反馈位置(无扰) */
	/* 已在速度闭环中时承接实际生效的速度参考（含过渡后的值），避免
	 * 将带噪声的瞬时测速作为新的速度目标。其他入口使用反馈初速。 */
	pp->vel = (ctrl->ref.ctrl_type == REF_CTRL_VELOCITY) ? ctrl->ref.vel : ctrl->fb.vel;
	pp->acc = 0.0f;
	pp->target = ((cmd->pp_flags & JM_PP_FLAG_RELATIVE) != 0u)
	                 ? (ctrl->fb.pos + cmd->pos)
	                 : cmd->pos;
	pp->vmax = motor_mode_clamp(fabsf(cmd->vel), 0.0f, max_spd);
	pp->acc_l = fabsf(cmd->acc);
	pp->dec_l = fabsf(cmd->dec);
	pp->jerk_l = fabsf(cmd->jerk);
	/* 协议层已拦截非正值, 此处仅兜底防除零/停滞 */
	if (pp->vmax <= 0.0f)
		pp->vmax = max_spd;
	if (pp->acc_l <= 0.0f)
		pp->acc_l = max_spd;
	if (pp->dec_l <= 0.0f)
		pp->dec_l = max_spd;
	if ((pp->s_curve != 0u) && (pp->jerk_l <= 0.0f))
		pp->s_curve = 0u; /* 无有效 jerk 参数退化为梯形 */
}

/**
 * @brief 轨迹推进一步(dt = 控制周期), 更新规划位置/速度/加速度
 */
static void motor_pp_step(motor_pp_state_t *pp, float dt)
{
	if (dt <= 0.0f)
		return;
	float remain = pp->target - pp->pos;
	float aremain = fabsf(remain);
	float dir = (remain >= 0.0f) ? 1.0f : -1.0f;
	float pos_tol = PP_POS_TOL_A + PP_POS_TOL_R * fabsf(pp->target);
	float v_stop;
	float v_des;
	float old_vel = pp->vel;

	/* 到达: 吸附终点并保持(残差由位置环收敛) */
	if (aremain <= pos_tol)
	{
		pp->pos = pp->target;
		pp->vel = 0.0f;
		pp->acc = 0.0f;
		return;
	}

	/* 减速能力约束: 从当前速度制动到零的距离不超过剩余距离
	 * S型额外预留减速度斜坡所需的制动距离 v*dec/(2*jerk) */
	if (pp->s_curve != 0u)
	{
		float r_eff = aremain - fabsf(pp->vel) * pp->dec_l / (2.0f * pp->jerk_l);
		if (r_eff < 0.0f)
			r_eff = 0.0f;
		v_stop = sqrtf(2.0f * pp->dec_l * r_eff);
	}
	else
	{
		v_stop = sqrtf(2.0f * pp->dec_l * aremain);
	}

	v_des = dir * ((v_stop < pp->vmax) ? v_stop : pp->vmax);

	if (pp->s_curve != 0u)
	{
		/* S型: 期望加速度按 加速acc/减速dec 限幅, 再按 jerk 逼近 */
		float d = (pp->vel != 0.0f) ? ((pp->vel > 0.0f) ? 1.0f : -1.0f)
		                            : ((v_des >= 0.0f) ? 1.0f : -1.0f);
		float a_des = (v_des - pp->vel) / dt;
		float a_lim = (a_des * d >= 0.0f) ? pp->acc_l : pp->dec_l;
		float da_max = pp->jerk_l * dt;
		float da;

		if (a_des > a_lim)
			a_des = a_lim;
		else if (a_des < -a_lim)
			a_des = -a_lim;
		da = a_des - pp->acc;
		if (da > da_max)
			da = da_max;
		else if (da < -da_max)
			da = -da_max;
		pp->acc += da;
		pp->vel += pp->acc * dt;
	}
	else
	{
		/* 梯形: 速度按 加速acc/减速dec 限幅直接逼近 v_des */
		float dv = v_des - pp->vel;
		float d = (pp->vel != 0.0f) ? ((pp->vel > 0.0f) ? 1.0f : -1.0f)
		                            : ((dv >= 0.0f) ? 1.0f : -1.0f);
		float rate = (dv * d >= 0.0f) ? pp->acc_l : pp->dec_l;
		float dv_max = rate * dt;

		if (dv > dv_max)
			dv = dv_max;
		else if (dv < -dv_max)
			dv = -dv_max;
		pp->vel += dv;
		pp->acc = (pp->vel - old_vel) / dt;
	}

	pp->pos += pp->vel * dt;

	/* 过冲保护: 越过目标即吸附终点(前馈清零, 残差由位置环收敛) */
	if ((dir > 0.0f && pp->pos > pp->target) || (dir < 0.0f && pp->pos < pp->target))
	{
		pp->pos = pp->target;
		pp->vel = 0.0f;
		pp->acc = 0.0f;
	}
}

/** @brief 推进 PP 位置轨迹，生成位置、速度及加速度参考。 */
void motor_mode_profile_position_run(motor_ctrl_t *ctrl)
{
	motor_ref_t *ref = &ctrl->ref;
	motor_pp_state_t *pp = &ctrl->pp;

	/* 新命令 → 重新规划; 每拍推进轨迹 */
	if (pp->active == 0u || pp->seq != ctrl->cmd.pp_seq)
		motor_pp_plan(ctrl);
	motor_pp_step(pp, ctrl->dt);

	ref->pos_profile = MOTOR_PID_PROFILE_POSITION;
	ref->vel_profile = MOTOR_PID_PROFILE_VELOCITY;
	ref->ctrl_type = REF_CTRL_POSITION;
	ref->pos = pp->pos;		/* 目标位置 = 规划位置 */
	ref->vel_ff = pp->vel;	/* 速度前馈 = 规划速度 */
	ref->accel = pp->acc;
}

/**
 * @brief 回到已有设备零点：复用 PP 规划和已调好的位置 PID，到达后保持目标。
 * @param ctrl : 控制上下文，调用方保证非空；读取 cmd/fb，写入本拍 ref。
 */
void motor_mode_homing_run(motor_ctrl_t *ctrl)
{
	motor_mode_profile_position_run(ctrl);
	/* 清除上一个力控模式的参考，避免 MIT 等遗留前馈叠加到回零位置环。 */
	ctrl->ref.vel = 0.0f;
	ctrl->ref.torque = 0.0f;
	ctrl->ref.torque_ff = 0.0f;
}
