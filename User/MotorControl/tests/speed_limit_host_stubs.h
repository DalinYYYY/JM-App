/* Peripheral-only stubs; mode/transition/cascade/current/FOC/PID code is real. */
#ifndef SPEED_LIMIT_HOST_STUBS_H
#define SPEED_LIMIT_HOST_STUBS_H
#define __DEV_MOTOR_H__
#define __DEV_POWER_MONITOR_H
#define _DEV_DWT_COUNTER_H_
#include <stdint.h>
#include "foc_core.h"
#include "motion_param.h"
typedef struct host_phase_s {
    struct { float a, b, c; } current;
    void (*update)(struct host_phase_s *);
    void (*calibrate_offset)(struct host_phase_s *, uint16_t);
} host_phase_t;
typedef struct host_bridge_s {
    int (*set_3pwm)(struct host_bridge_s *, uint32_t, uint32_t, uint32_t);
} host_bridge_t;
typedef struct dev_motor {
    motion_param_t motor_param;
    foc_t foc;
    host_phase_t phase_current;
    host_bridge_t half_bridge;
} dev_motor_t;
typedef struct { float vbus; } host_power_t;
extern host_power_t dev_power_monitor;
void dev_dwt_counter_start(uint8_t slot);
void dev_dwt_counter_stop(uint8_t slot);
#endif
