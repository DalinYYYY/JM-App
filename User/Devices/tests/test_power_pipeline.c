/* Production ISR body + production estimator; controllers/peripherals are stubs.
 * This validates orchestration, not real ADC/PWM phase delays on the board. */
#include "dev_power_monitor.h"
#include <assert.h>
#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#define MOTOR_LOOP_ENABLE_DEV_DRIVER 1
#define MOTOR_LOOP_POS_DIV 10u
#define MOTOR_LOOP_VEL_DIV 5u
#define MOTOR_SCHED_POS_BEAT 4u
#define MOTOR_SCHED_FAULT_BEAT 2u
#define MOTOR_SCHED_SYNC_BEAT 7u
#define MOTION_TYPE_ELE_RADIAN 0
enum { TOP_FSM_IDLE, TOP_FSM_READY, TOP_FSM_RUN, TOP_FSM_CALIB, TOP_FSM_FAULT };
enum { REF_CTRL_IDLE, REF_CTRL_DUTY, REF_CTRL_VOLTAGE, REF_CTRL_CURRENT, REF_CTRL_POSITION };
enum { CONTROL_MODE_IDLE, FAULT_I_OVER_PEAK=1 };
enum { SYS_TIMER_RECORD_ENC_UPDATE, SYS_TIMER_RECORD_FB_SOLVE, SYS_TIMER_RECORD_FSM_RUN,
       SYS_TIMER_RECORD_CUR_TOTAL, SYS_TIMER_RECORD_POS_LOOP, SYS_TIMER_RECORD_VEL_LOOP,
       SYS_TIMER_RECORD_POWER_SYNTH };
typedef struct { float a,b,c; } phase_values_t;
typedef struct phase { phase_values_t current; void (*update)(struct phase*); } dev_phase_current_t;
typedef struct bridge { unsigned output_enable, autoreload; uint32_t ccr[3];
    int (*set_3pwm)(struct bridge*,uint32_t,uint32_t,uint32_t); } bridge_t;
typedef struct encoder { float mechanical_angle; void (*update)(struct encoder*); } encoder_t;
typedef struct motion { void (*update)(struct motion*,int,float); } motion_t;
typedef struct foc { struct { float d,q; } i_dq; void (*clarke)(struct foc*), (*park)(struct foc*); } foc_t;
typedef struct { float vel,vel_fast; } cascade_fb_t;
typedef struct { unsigned ctrl_type; float pos,vel,speed_lim,vel_ff,accel,torque,torque_ff; } motor_ref_t;
typedef struct { unsigned top_state, ctrl_mode; struct { motor_ref_t ref; void *param; } motor; } system_state_t;
typedef struct { float id_ref,iq_ref; } output_t;
typedef struct { unsigned protection_fault; } current_t;
typedef struct {
    struct { encoder_t encoder; motion_t motor_param; foc_t foc; bridge_t half_bridge;
             dev_phase_current_t phase_current; } motor;
    system_state_t sys;
    struct { bool valid; float gear_ratio; } position;
    unsigned sched_cnt;
    int cascade;
    output_t out;
    current_t current;
} motor_loop_t;

const dev_power_monitor_config_t power_monitor_list[PM_CH_MAX] = {
    {.name="VBUS", .id=DRV_ADC_1, .type=PM_CH_VBUS, .scale=10},
    {.name="IBUS", .id=DRV_ADC_INIT, .type=PM_CH_IBUS_SYNTH}
};
int drv_adc_calibration_start(adcNumber_e id) { (void)id; return 0; }
int drv_adc_start(adcNumber_e id) { (void)id; return 0; }
int drv_adc_start_dma(adcNumber_e id,uint32_t *data,uint16_t size)
{ (void)id; (void)data; (void)size; return 0; }

static motor_loop_t s_motor_loop;
static int sample_count;
static void dev_dwt_counter_start(int slot) { (void)slot; }
static void dev_dwt_counter_stop(int slot) { (void)slot; }
static void motor_loop_update_feedback(motor_loop_t*m,cascade_fb_t*f,bool v,bool p)
{ (void)m; (void)v; (void)p; f->vel=f->vel_fast=0; }
static void motor_control_loop(system_state_t*s,bool t) { (void)s; (void)t; }
static void motor_loop_sync_state(motor_loop_t*m) { (void)m; }
static void cascade_control_reset(int*c) { (void)c; }
static void cur_loop_reset(current_t*c) { (void)c; }
static bool motor_loop_position_required(unsigned mode) { return mode==42; }
static void motor_loop_set_cmd(unsigned cmd) { (void)cmd; s_motor_loop.sys.motor.ref.ctrl_type=REF_CTRL_IDLE; }
static void fault_mgr_clamp_pos(float*p) { (void)p; }
static float motor_mode_torque_ratio(void*p) { (void)p; return 1; }
static void cascade_control_run_position(int*c,motor_ref_t*r,cascade_fb_t*f) { (void)c;(void)r;(void)f; }
static void cascade_control_run(int*c,motor_ref_t*r,cascade_fb_t*f,output_t*o) { (void)c;(void)r;(void)f;(void)o; }
static void fault_mgr_report_drive_stop(unsigned fault,float value) { (void)fault;(void)value; }
static void top_fsm_switch(system_state_t*s,unsigned state) { s->top_state=state; }
static void fault_mgr_sync_compat(system_state_t*s) { (void)s; }
static void sample(dev_phase_current_t*p) { ++sample_count; p->current=(phase_values_t){2,-2,0}; }
static int pwm(bridge_t*b,uint32_t a,uint32_t c,uint32_t d) { b->ccr[0]=a;b->ccr[1]=c;b->ccr[2]=d;return 0; }
static void encoder_update(encoder_t*e) { (void)e; }
static void motion_update(motion_t*m,int type,float angle) { (void)m;(void)type;(void)angle; }
static void transform(foc_t*f) { (void)f; }
static void cur_loop_run(current_t*c,motor_ref_t*r,output_t*o)
{
    (void)c; (void)r; (void)o;
    sample(&s_motor_loop.motor.phase_current);
    /* New command deliberately has the opposite power sign to the sampled PWM. */
    pwm(&s_motor_loop.motor.half_bridge,250,750,500);
}

#include "power_pipeline_under_test.inc"

static void prepare(unsigned state)
{
    memset(&s_motor_loop,0,sizeof(s_motor_loop));
    s_motor_loop.motor.encoder.update=encoder_update;
    s_motor_loop.motor.motor_param.update=motion_update;
    s_motor_loop.motor.phase_current.update=sample;
    s_motor_loop.motor.foc.clarke=transform;
    s_motor_loop.motor.foc.park=transform;
    s_motor_loop.motor.half_bridge=(bridge_t){1,1000,{750,250,500},pwm};
    s_motor_loop.position.valid=true;
    s_motor_loop.position.gear_ratio=1;
    s_motor_loop.sys.top_state=state;
    s_motor_loop.sys.motor.ref.ctrl_type=REF_CTRL_CURRENT;
    dev_power_monitor_reset_synth_ibus();
    sample_count=0;
}

int main(void)
{
    dev_power_monitor_init(&dev_power_monitor);
    prepare(TOP_FSM_RUN);
    motor_loop_isr();
    assert(sample_count==1);
    assert(fabsf(dev_power_monitor.ibus-.05f)<.00001f);
    assert(s_motor_loop.motor.half_bridge.ccr[0]==250);
    prepare(TOP_FSM_CALIB);
    motor_loop_isr();
    assert(sample_count==1 && dev_power_monitor.ibus>0);
    s_motor_loop.sys.top_state=TOP_FSM_READY;
    motor_loop_isr();
    assert(dev_power_monitor.ibus==0 && dev_power_monitor.ibus_telemetry==0);
    prepare(TOP_FSM_RUN);
    s_motor_loop.current.protection_fault=FAULT_I_OVER_PEAK;
    motor_loop_isr();
    assert(dev_power_monitor.ibus==0 && s_motor_loop.sys.top_state==TOP_FSM_FAULT);
    prepare(TOP_FSM_RUN);
    s_motor_loop.position.valid=false;
    s_motor_loop.sys.ctrl_mode=42;
    motor_loop_isr();
    assert(dev_power_monitor.ibus==0);
    prepare(TOP_FSM_IDLE);
    dev_power_monitor.ibus_telemetry=10;
    motor_loop_isr();
    assert(dev_power_monitor.ibus_telemetry==0);
    puts("Production power pipeline: PASS (previous PWM, single sample, CALIB, stop/fault reset)");
    return 0;
}
