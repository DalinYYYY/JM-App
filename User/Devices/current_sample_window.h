#ifndef CURRENT_SAMPLE_WINDOW_H
#define CURRENT_SAMPLE_WINDOW_H

#include <stdint.h>

/* V1 下管在 CNT<CCR 时导通。检查 ADC 孔径两侧，而非比较电流幅值。 */
static inline uint8_t current_sample_window_mask(const uint32_t ccr[3],
    const uint32_t ccr_after[3],
    const uint8_t rank[3], int32_t trigger_before_valley, int32_t irq_after_valley,
    int32_t rank_ticks, int32_t conversion_ticks, int32_t settle_ticks,
    int32_t edge_ticks, uint32_t required[3])
{
    uint8_t mask = 0u;
    unsigned i;
    for (i = 0; i < 3u; ++i)
    {
        int32_t start = -trigger_before_valley + ((int32_t)rank[i] - 1) * rank_ticks;
        int32_t end = irq_after_valley - (3 - (int32_t)rank[i]) * rank_ticks - conversion_ticks;
        int32_t before = settle_ticks - start;
        int32_t after = end + edge_ticks;
        required[i] = (uint32_t)(before > after ? before : after);
        if (rank[i] >= 1u && rank[i] <= 3u && end >= start &&
            (int32_t)ccr[i] >= before && (int32_t)ccr_after[i] >= after)
            mask |= (uint8_t)(1u << i);
    }
    return mask;
}

/* 返回是否可用；只从两个有效实测值恢复一个未知量。 */
static inline uint8_t current_sample_reconstruct(float value[3], uint8_t valid,
                                                uint8_t *reconstructed)
{
    *reconstructed = 0u;
    switch (valid & 7u)
    {
        case 7u: return 1u;
        case 6u: value[0] = -(value[1] + value[2]); *reconstructed = 1u; return 1u;
        case 5u: value[1] = -(value[0] + value[2]); *reconstructed = 2u; return 1u;
        case 3u: value[2] = -(value[0] + value[1]); *reconstructed = 4u; return 1u;
        default: return 0u;
    }
}

/* SVPWM 中点对称缩放，从可选相中保留至少两相的窗口。
 * 返回电压比例，供既有矢量抗积分饱和共同使用。 */
static inline float current_sample_voltage_scale_for_phases(float alpha, float beta,
    float vbus, float minimum_duty, uint8_t phase_mask)
{
    float a = alpha;
    float b = -0.5f * alpha + 0.86602540378f * beta;
    float c = -0.5f * alpha - 0.86602540378f * beta;
    float lo = a < b ? a : b;
    float hi = a > b ? a : b;
    float limiting_phase;
    float limiting_duty;
    if (minimum_duty >= 0.5f) return 0.0f;
    if (c < lo) lo = c;
    if (c > hi) hi = c;
    switch (phase_mask & 7u)
    {
        case 7u: limiting_phase = a + b + c - lo - hi; break;
        case 3u: limiting_phase = a < b ? a : b; break;
        case 5u: limiting_phase = a < c ? a : c; break;
        case 6u: limiting_phase = b < c ? b : c; break;
        default: return 0.0f; /* 没有可保留的相对，输出零线电压。 */
    }
    limiting_duty = 0.5f + (limiting_phase - 0.5f * (lo + hi)) / vbus;
    if (limiting_duty >= minimum_duty) return 1.0f;
    return (0.5f - minimum_duty) / (0.5f - limiting_duty);
}

static inline float current_sample_voltage_scale(float alpha, float beta,
                                                 float vbus, float minimum_duty)
{
    return current_sample_voltage_scale_for_phases(alpha, beta, vbus, minimum_duty, 7u);
}

#endif
