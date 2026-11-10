#ifndef PWM_PRELOAD_HISTORY_H
#define PWM_PRELOAD_HISTORY_H
#include <stdint.h>

/* One pending preload, with an interval bounding its first hardware load.
 * All queries are within the running PWM timeline (less than 2^31 core ticks). */
typedef struct
{
    uint32_t active[3], pending[3];
    uint32_t earliest_load, latest_load;
    uint8_t active_known, has_pending;
} pwm_preload_history_t;

static inline uint8_t pwm_preload_resolve(const pwm_preload_history_t *h,
    uint32_t event_first, uint32_t event_last, uint32_t value[3])
{
    const uint32_t *src = h->active;
    unsigned i;
    if (h->has_pending)
    {
        if ((int32_t)(event_first - h->latest_load) >= 0)
            src = h->pending;
        else if ((int32_t)(event_last - h->earliest_load) >= 0)
            return 0u;
        else if (!h->active_known)
            return 0u;
    }
    else if (!h->active_known)
        return 0u;
    for (i = 0u; i < 3u; ++i) value[i] = src[i];
    return 1u;
}

static inline void pwm_preload_refresh(pwm_preload_history_t *h, uint32_t now, uint32_t history_ticks)
{
    unsigned i;
    if (h->has_pending && (int32_t)(now - h->latest_load) >= (int32_t)history_ticks)
    {
        for (i = 0u; i < 3u; ++i) h->active[i] = h->pending[i];
        h->active_known = 1u;
        h->has_pending = 0u;
    }
}

static inline void pwm_preload_submit(pwm_preload_history_t *h, const uint32_t value[3],
    uint32_t write_first, uint32_t write_last, uint32_t earliest, uint32_t latest)
{
    uint32_t old[3];
    unsigned i;
    uint8_t known = pwm_preload_resolve(h, write_first, write_last, old);
    for (i = 0u; i < 3u; ++i)
    {
        if (known) h->active[i] = old[i];
        h->pending[i] = value[i];
    }
    h->active_known = known;
    h->has_pending = 1u;
    h->earliest_load = earliest;
    h->latest_load = latest;
}
#endif
