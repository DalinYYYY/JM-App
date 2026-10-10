/**
 * @file motor_position.c
 * @brief 上电角度、软件累计角和设备零位的关节坐标换算实现。
 * @details 坐标建立后按本次启动的软件累计角连续更新，零位保存由协议/存储层负责。
 * @date 2026-10-09
 */
#include "motor_position.h"
#include <math.h>
#include <string.h>

#define POSITION_2PI 6.2831853071795864769f

/** @brief 初始化减速比与零位，等待首个稳定采样建立原点。 */
void motor_position_init(motor_position_t *p, float ratio, float zero, bool saved)
{
	memset(p, 0, sizeof(*p));
	p->gear_ratio = (isfinite(ratio) && ratio >= 1.0f) ? ratio : 1.0f;
	p->inv_ratio = 1.0f / p->gear_ratio;
	p->zero = isfinite(zero) ? zero : 0.0f;
	p->configured = isfinite(zero) != 0;
	p->saved = p->configured && saved;
}

/** @brief 将电机侧角度和速度换算到设备零位下的输出轴坐标。 */
void motor_position_update(motor_position_t *p, float cumulative, float single_rad,
	float motor_velocity, bool settled)
{
	p->vel = motor_velocity * p->inv_ratio;
	if (!isfinite(cumulative) || !isfinite(single_rad) || !isfinite(motor_velocity))
	{
		p->ready = false;
		p->valid = false;
		p->pos = NAN; /* 供现有快速故障检测识别非有限反馈，防止带入控制环。 */
		return;
	}
	if (!settled)
	{
		p->ready = false;
		p->valid = false;
		return;
	}
	if (!p->ready)
	{
		/* 用稳定后的单圈相位建立原点，使 raw_motor 从当前角度起算，不改 FOC 标定。 */
		float single = single_rad - floorf(single_rad / POSITION_2PI) * POSITION_2PI;
		p->origin_motor = single - cumulative;
		p->ready = true;
	}
	p->cumulative_motor = cumulative;
	p->raw_motor = cumulative + p->origin_motor;
	p->pos = p->raw_motor * p->inv_ratio - p->zero;
	p->vel = motor_velocity * p->inv_ratio;
	/* 本次计算坐标稳定即可控制，不要求恢复断电前圈数或重新执行设零。 */
	p->valid = p->configured && isfinite(p->pos) && isfinite(p->vel);
}

/** @brief 生成待保存的零位：当前位置用原始角/G，指定点用旧零位+旧坐标。 */
bool motor_position_zero_candidate(const motor_position_t *p, bool current,
	float old_joint_point, float *zero)
{
	if (!p->ready || zero == NULL || (!current && (!p->valid || !isfinite(old_joint_point))))
		return false;
	*zero = current ? p->raw_motor * p->inv_ratio : p->zero + old_joint_point;
	return isfinite(*zero) != 0;
}

/** @brief 提交已验证的新零位并同步当前位置，保持原始累计角连续。 */
void motor_position_apply_zero(motor_position_t *p, float zero, bool saved)
{
	if (!isfinite(zero))
		return;
	p->zero = zero;
	p->configured = true;
	p->saved = saved;
	p->valid = p->ready;
	p->pos = p->raw_motor * p->inv_ratio - zero;
}

/** @brief 用已知输出轴位置选择最近电机圈号，不修改单圈测量值和保存零位。 */
bool motor_position_restore(motor_position_t *p, float known_joint_position)
{
	float desired, turns, raw;
	if (!p->ready || !p->configured || !isfinite(known_joint_position))
		return false;
	desired = (known_joint_position + p->zero) * p->gear_ratio;
	if (!isfinite(desired))
		return false;
	/* 已知位置只选择整数圈，保留编码器实测相位，避免把对齐误差写入零位。 */
	turns = floorf((desired - p->raw_motor) / POSITION_2PI + 0.5f);
	raw = p->raw_motor + turns * POSITION_2PI;
	if (!isfinite(raw))
		return false;
	p->origin_motor = raw - p->cumulative_motor;
	p->raw_motor = raw;
	p->pos = raw * p->inv_ratio - p->zero;
	p->valid = true;
	return true;
}

/** @brief 打包偏移有效、坐标可用、编码器就绪及零位已保存四个运行期状态位。 */
uint8_t motor_position_flags(const motor_position_t *p)
{
	return (uint8_t)((p->configured ? MOTOR_POSITION_FLAG_CONFIGURED : 0u) |
		(p->valid ? MOTOR_POSITION_FLAG_VALID : 0u) |
		(p->ready ? MOTOR_POSITION_FLAG_READY : 0u) |
		(p->saved ? MOTOR_POSITION_FLAG_SAVED : 0u));
}
