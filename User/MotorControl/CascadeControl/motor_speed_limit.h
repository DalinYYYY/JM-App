/**
 * @file motor_speed_limit.h
 * @brief 电机轴速度上限与同向驱动包络，供最终执行层共用。
 */
#ifndef MOTOR_SPEED_LIMIT_H
#define MOTOR_SPEED_LIMIT_H

#include <stdint.h>
#include <string.h>

/** @brief 不依赖浮点优化选项的有限值检查。 */
static inline int motor_speed_limit_is_finite(float value)
{
	uint32_t bits;
	memcpy(&bits, &value, sizeof(bits));
	return (bits & 0x7F800000u) != 0x7F800000u;
}

/** @brief 可选运行期限速只能收紧 max_speed；0 使用电机上限，非法值禁止驱动。 */
static inline float motor_speed_limit_effective(float max_speed, float requested)
{
	if (!motor_speed_limit_is_finite(max_speed) || max_speed <= 0.0f ||
	    !motor_speed_limit_is_finite(requested) || requested < 0.0f)
		return 0.0f;
	return (requested > 0.0f && requested < max_speed) ? requested : max_speed;
}

/**
 * @brief 接近上限时连续撤去同向电流，达到上限置零；反向制动及零力保持原值。
 * @note 速度及上限均为电机轴 rad/s。保护带为上限的 25%，最小 0.5 rad/s，
 *       且不大于上限。只约束电机主动加速，不替代外力拖动时的超速故障保护。
 */
static inline float motor_speed_limit_current(float current, float velocity, float limit)
{
	float speed, band;
	if (!motor_speed_limit_is_finite(current) || !motor_speed_limit_is_finite(velocity) ||
	    !motor_speed_limit_is_finite(limit) || limit <= 0.0f)
		return 0.0f;
	speed = (current >= 0.0f) ? velocity : -velocity;
	if (speed >= limit)
		return 0.0f;
	band = limit * 0.25f;
	if (band < 0.5f) band = 0.5f;
	if (band > limit) band = limit;
	if (speed > limit - band)
		return current * ((limit - speed) / band);
	return current;
}

/**
 * @brief 独立于请求幅值的速度电流上界；越界时允许反向制动。
 * @note 零请求仍为零；原本反向制动的请求不受影响。gain 单位 A/(rad/s)。
 */
static inline float motor_speed_limit_govern(float request, float velocity, float fast_velocity,
	float limit, float gain, float current_limit)
{
	float direction, speed, fast_speed, current, ceiling;
	if (!motor_speed_limit_is_finite(request) || !motor_speed_limit_is_finite(velocity) ||
	    !motor_speed_limit_is_finite(fast_velocity) || !motor_speed_limit_is_finite(gain) ||
	    !motor_speed_limit_is_finite(current_limit) || !motor_speed_limit_is_finite(limit) ||
	    limit <= 0.0f || gain <= 0.0f || current_limit <= 0.0f)
		return 0.0f;
	if (request == 0.0f) return 0.0f;
	direction = request > 0.0f ? 1.0f : -1.0f;
	speed = direction * velocity;
	fast_speed = direction * fast_velocity;
	/* 换向时 PLL 可能仍保留旧方向；以当前角差方向为准，避免把制动反转为驱动。 */
	if ((speed > 0.0f && fast_speed < 0.0f) || (speed < 0.0f && fast_speed > 0.0f))
		speed = fast_speed;
	else if (fast_speed > speed)
		speed = fast_speed;
	if (speed <= 0.0f) return request; /* 原有反向制动不能被加速电流上界削弱。 */
	current = direction * motor_speed_limit_current(request, direction * speed, limit);
	ceiling = gain * (limit - speed);
	if (ceiling < -current_limit) ceiling = -current_limit;
	if (current > ceiling) current = ceiling;
	return direction * current;
}

#endif /* MOTOR_SPEED_LIMIT_H */
