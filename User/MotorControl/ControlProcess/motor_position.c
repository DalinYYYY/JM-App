/** @file motor_position.c
 * @brief 单圈持久化零位与绝对多圈参考分离的设备坐标。
 */
#include "motor_position.h"
#include <math.h>
#include <string.h>
#define POSITION_2PI 6.2831853071795864769f
#define POSITION_PI  3.14159265358979323846f

static float position_wrap(float angle, float period)
{
	if (angle >= 0.0f && angle < period)
		return angle;
	float value = fmodf(angle, period);
	if (value < 0.0f)
		value += period;
	return value < period ? value : 0.0f;
}

float motor_position_normalize_zero(float ratio, float zero, uint32_t reference)
{
	if (!isfinite(ratio) || ratio < 1.0f || !isfinite(zero))
		return NAN;
	if (reference == MOTOR_POSITION_REF_ABSOLUTE)
		return zero;
	if (reference != MOTOR_POSITION_REF_SINGLE_TURN)
		return NAN;
	return position_wrap(zero, POSITION_2PI / ratio);
}

static void position_refresh(motor_position_t *p)
{
	p->pos = p->anchor_pos + (p->cumulative_motor - p->anchor_cumulative) * p->inv_ratio;
	p->raw_motor = (p->pos + p->zero) * p->gear_ratio;
	p->origin_motor = (p->anchor_pos + p->zero) * p->gear_ratio - p->anchor_cumulative;
	p->valid = p->ready && p->configured && isfinite(p->pos) && isfinite(p->vel) && isfinite(p->raw_motor) &&
		(p->zero_reference != MOTOR_POSITION_REF_ABSOLUTE || p->source == MOTOR_POSITION_SOURCE_ABSOLUTE);
}

void motor_position_init_reference(motor_position_t *p, float ratio, float zero, uint32_t reference, bool saved)
{
	memset(p, 0, sizeof(*p));
	p->gear_ratio = (isfinite(ratio) && ratio >= 1.0f) ? ratio : 1.0f;
	p->inv_ratio = 1.0f / p->gear_ratio;
	p->zero_reference = reference;
	p->zero = motor_position_normalize_zero(p->gear_ratio, zero, reference);
	p->configured = isfinite(p->zero) != 0;
	if (!p->configured)
		p->zero = 0.0f; /* 状态应答仍可解析，允许显式设零修复无效配置。 */
	p->saved = p->configured && saved && p->zero == zero;
}

void motor_position_init(motor_position_t *p, float ratio, float zero, bool saved)
{
	motor_position_init_reference(p, ratio, zero, MOTOR_POSITION_REF_SINGLE_TURN, saved);
}

void motor_position_set_source(motor_position_t *p, motor_position_source_e source)
{
	if (p->source == source)
		return;
	p->source = source;
	p->ready = p->valid = false;
}

void motor_position_update(motor_position_t *p, float cumulative, float single_rad, float motor_velocity, bool settled)
{
	p->vel = motor_velocity * p->inv_ratio;
	if (!isfinite(cumulative) || !isfinite(single_rad) || !isfinite(motor_velocity))
	{
		p->ready = p->valid = false;
		p->pos = NAN;
		return;
	}
	p->single_motor = position_wrap(single_rad, POSITION_2PI);
	p->cumulative_motor = cumulative;
	if (!settled)
	{
		p->ready = p->valid = false;
		return;
	}
	if (!p->ready)
	{
		p->anchor_cumulative = cumulative;
		if (p->source == MOTOR_POSITION_SOURCE_ABSOLUTE)
			/* 可靠绝对多圈输入永不取余；升级后可重新设零建立绝对参考。 */
			p->anchor_pos = cumulative * p->inv_ratio - p->zero;
		else if (p->zero_reference == MOTOR_POSITION_REF_SINGLE_TURN && p->configured)
		{
			float delta = p->single_motor - p->zero * p->gear_ratio;
			if (delta >= POSITION_PI)
				delta -= POSITION_2PI;
			if (delta < -POSITION_PI)
				delta += POSITION_2PI;
			p->anchor_pos = delta * p->inv_ratio;
		}
		else
			/* 参考类型无效/缺少绝对能力不是传感器 NaN 故障；用 valid=false
			 * 禁止位置控制，保留停机下显式设零修复的通路。 */
			p->anchor_pos = 0.0f;
		p->ready = true;
	}
	position_refresh(p);
}

void motor_position_reconfigure(motor_position_t *p, float ratio, float zero, uint32_t reference, bool saved)
{
	float raw = p->raw_motor;
	p->gear_ratio = ratio;
	p->inv_ratio = 1.0f / ratio;
	p->zero_reference = reference;
	p->zero = motor_position_normalize_zero(ratio, zero, reference);
	p->configured = isfinite(p->zero) != 0;
	if (!p->configured)
		p->zero = 0.0f;
	p->saved = saved && p->configured && p->zero == zero;
	p->anchor_cumulative = p->cumulative_motor;
	if (p->source == MOTOR_POSITION_SOURCE_ABSOLUTE)
		raw = p->cumulative_motor;
	p->anchor_pos = raw * p->inv_ratio - p->zero;
	position_refresh(p);
}

bool motor_position_prepare_zero(const motor_position_t *p, bool current, float old_joint_point, motor_position_zero_plan_t *plan)
{
	if (!p->ready || plan == NULL || (!current && (!p->valid || !isfinite(old_joint_point))))
		return false;
	plan->source = p->source;
	plan->reference = p->source == MOTOR_POSITION_SOURCE_ABSOLUTE ? MOTOR_POSITION_REF_ABSOLUTE : MOTOR_POSITION_REF_SINGLE_TURN;
	plan->cumulative = p->cumulative_motor;
	plan->position = current ? 0.0f : p->pos - old_joint_point;
	if (p->source == MOTOR_POSITION_SOURCE_ABSOLUTE)
		plan->zero = p->cumulative_motor * p->inv_ratio - plan->position;
	else
	{
		/* 在输出轴周期上取余，避免 old_point*G 溢出。 */
		float delta = position_wrap(plan->position, POSITION_2PI * p->inv_ratio);
		plan->zero = motor_position_normalize_zero(p->gear_ratio, p->single_motor * p->inv_ratio - delta, plan->reference);
	}
	return isfinite(plan->zero) && isfinite(plan->position) &&
		isfinite((plan->position + plan->zero) * p->gear_ratio);
}

void motor_position_commit_zero(motor_position_t *p, const motor_position_zero_plan_t *plan)
{
	p->zero = plan->zero;
	p->zero_reference = plan->reference;
	p->configured = p->saved = true;
	p->anchor_cumulative = plan->cumulative;
	p->anchor_pos = plan->position;
	if (p->source != plan->source)
		p->ready = false;
	position_refresh(p);
}

/* 保留候选接口；实际事务提交必须使用 prepare/commit 的同一快照。 */
bool motor_position_zero_candidate(const motor_position_t *p, bool current, float old_joint_point, float *zero)
{
	motor_position_zero_plan_t plan;
	if (zero == NULL || !motor_position_prepare_zero(p, current, old_joint_point, &plan))
		return false;
	*zero = plan.zero;
	return true;
}

bool motor_position_restore(motor_position_t *p, float known_joint_position)
{
	if (!p->ready || !p->configured || !isfinite(known_joint_position) || p->source == MOTOR_POSITION_SOURCE_ABSOLUTE || p->zero_reference != MOTOR_POSITION_REF_SINGLE_TURN)
		return false;
	float period = POSITION_2PI * p->inv_ratio;
	float turns = floorf((known_joint_position - p->pos) / period + 0.5f);
	float position = p->pos + turns * period;
	if (!isfinite(position))
		return false;
	p->anchor_cumulative = p->cumulative_motor;
	p->anchor_pos = position;
	position_refresh(p);
	return p->valid;
}

uint8_t motor_position_flags(const motor_position_t *p)
{
	return (uint8_t)((p->configured ? MOTOR_POSITION_FLAG_CONFIGURED : 0u) | (p->valid ? MOTOR_POSITION_FLAG_VALID : 0u) | (p->ready ? MOTOR_POSITION_FLAG_READY : 0u)
	                 | (p->saved ? MOTOR_POSITION_FLAG_SAVED : 0u));
}
