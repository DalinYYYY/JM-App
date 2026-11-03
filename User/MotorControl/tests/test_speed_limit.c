/* Production mode/transition/cascade/FOC tests. No hardware is operated. */
#include "motor_mode.h"
#include "current_loop.h"
#include "system_state.h"
#include "fault_def.h"
#include "motor_speed_limit.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

host_power_t dev_power_monitor = {48.0f};
static float derate = 1.0f;
static uint32_t pwm[3];
static dev_motor_t motor;
static float injected_id, injected_iq;
float fault_mgr_get_derate(void) { return derate; }
float friction_comp_current(float kt, float c, float v, float speed)
{ (void)kt; (void)c; (void)v; (void)speed; return 0.0f; }
float cogging_comp_current(float angle, uint8_t enable, float gain)
{ (void)angle; (void)enable; (void)gain; return 0.0f; }
void top_fsm_switch(system_state_t *sys, top_fsm_e state) { sys->top_state = state; }
void fault_mgr_clamp_pos(float *pos) { (void)pos; }
void dev_dwt_counter_start(uint8_t slot) { (void)slot; }
void dev_dwt_counter_stop(uint8_t slot) { (void)slot; }
int motor_observer_trace_set_rate(uint32_t rate, float hz)
{ (void)rate; (void)hz; return 0; }
static void sample(host_phase_t *p) { (void)p; }
static focCurrent_t phase_current(void)
{
    focCurrent_t c = {injected_id, -0.5f * injected_id + 0.86602540378f * injected_iq,
                                 -0.5f * injected_id - 0.86602540378f * injected_iq};
    return c;
}
static float angle(void) { return 0.0f; }
static int set_pwm(host_bridge_t *bridge, uint32_t a, uint32_t b, uint32_t c)
{ (void)bridge; pwm[0] = a; pwm[1] = b; pwm[2] = c; return 0; }
static int near(float a, float b) { return fabsf(a - b) < 0.0001f; }
static motor_param_t params(void)
{
    motor_param_t p = {0};
    p.motor_base.kt = 0.5f;
    p.motor_base.max_speed = 100.0f;
    p.motor_base.peak_current = 10.0f;
    p.motor_base.peak_torque = 5.0f;
    p.motor_base.rated_voltage = 48.0f;
    p.gearbox_param.gear_ratio = p.gearbox_param.gear_efficiency = 1.0f;
    p.position_loop.position_kp = p.position_loop.velocity_ff_gain = 1.0f;
    p.position_loop.speed_kp = 1.0f;
    p.position_loop.speed_integral_limit = 10.0f;
    return p;
}
static cascade_out_t run(cascade_ctrl_t *c, motor_ref_t *ref, float velocity)
{
    cascade_fb_t fb = {.vel = velocity};
    cascade_out_t out;
    cascade_control_run(c, ref, &fb, &out);
    return out;
}

typedef struct {
    system_state_t sys;
    struct { float gear_ratio; } position;
} host_loop_t;
#include "speed_limit_conversion.inc"

static void joint_speed_conversion(void)
{
    const float ratios[] = {1.0f, 10.0f, 19.6f, 100.0f};
    for (unsigned i = 0; i < sizeof(ratios) / sizeof(ratios[0]); ++i)
    {
        motor_param_t p = params();
        host_loop_t m = {0};
        cascade_ctrl_t c;
        float ratio = ratios[i];
        p.motor_base.max_speed = 10.0f;
        p.gearbox_param.gear_ratio = m.position.gear_ratio = ratio;
        p.gearbox_param.gear_efficiency = 0.8f;
        motor_ctrl_init(&m.sys.motor, &p, 0.0001f);
        motor_pid_profile_init(&p);
        cascade_control_init(&c, &p, 0.001f, 0.0005f);
        assert(near(motor_mode_output_max_speed(&p), 10.0f / ratio));
        assert(near(motor_pid_profile_get(MOTOR_PID_PROFILE_POSITION)->output_limit, 10.0f));
        m.sys.motor.run_state = RUN_STATE_PROFILE_TORQUE;
        m.sys.motor.cmd.torque = 1.6f * ratio;
        m.sys.motor.cmd.pt_vel_lim = 5.0f / ratio;
        motor_ctrl_dispatch(&m.sys.motor);
        motor_ref_t ref = convert_reference(&m);
        assert(near(ref.torque, 2.0f) && near(ref.speed_lim, 5.0f));
        assert(near(run(&c, &ref, 4.375f).iq_ref, 0.625f));
        assert(run(&c, &ref, 5.0f).iq_ref == 0.0f);
        m.sys.motor.run_state = RUN_STATE_TORQUE;
        motor_ctrl_dispatch(&m.sys.motor);
        ref = convert_reference(&m);
        assert(near(run(&c, &ref, 8.75f).iq_ref, 1.25f));
        assert(run(&c, &ref, 10.0f).iq_ref == 0.0f);
        m.sys.motor.run_state = RUN_STATE_CURRENT;
        m.sys.motor.cmd.iq = 4.0f;
        motor_ctrl_dispatch(&m.sys.motor);
        ref = convert_reference(&m);
        assert(near(run(&c, &ref, 8.75f).iq_ref, 1.25f));
        assert(run(&c, &ref, 10.0f).iq_ref == 0.0f);
        m.sys.motor.run_state = RUN_STATE_VELOCITY;
        m.sys.motor.cmd.vel = 20.0f;
        motor_ctrl_dispatch(&m.sys.motor);
        assert(near(m.sys.motor.ref.vel, 10.0f / ratio));
        ref = convert_reference(&m);
        (void)run(&c, &ref, 0.0f);
        assert(near(c.vel_setpoint, 10.0f));
    }
    puts("PASS max_speed=10 remains motor-side; output limit=10/G at G=1/10/19.6/100 across CURRENT/TORQUE/PT/VELOCITY and position PID");
}

static void current_and_torque_modes(void)
{
    const run_state_e modes[] = {RUN_STATE_CURRENT, RUN_STATE_TORQUE,
        RUN_STATE_FIELD_WEAKENING, RUN_STATE_SENSORLESS, RUN_STATE_MIT};
    for (unsigned mode = 0; mode < sizeof(modes) / sizeof(modes[0]); ++mode)
    for (int sign = -1; sign <= 1; sign += 2)
    {
        motor_param_t p = params();
        motor_ctrl_t ctrl;
        cascade_ctrl_t c;
        motor_pid_profile_init(&p);
        cascade_control_init(&c, &p, 0.001f, 0.0005f);
        motor_ctrl_init(&ctrl, &p, 0.0001f);
        ctrl.run_state = modes[mode];
        ctrl.cmd.id = -2.0f;
        ctrl.cmd.iq = sign * 4.0f;
        ctrl.cmd.torque = ctrl.cmd.torque_ff = sign * 2.0f;
        motor_ctrl_dispatch(&ctrl);
        assert(near(run(&c, &ctrl.ref, sign * 74.0f).iq_ref, sign * 4.0f));
        float tapered = ctrl.ref.ctrl_type == REF_CTRL_TORQUE ? 4.0f : 2.0f;
        assert(near(run(&c, &ctrl.ref, sign * 87.5f).iq_ref, sign * tapered));
        assert(run(&c, &ctrl.ref, sign * 100.0f).iq_ref == 0.0f);
        assert(sign * run(&c, &ctrl.ref, sign * 120.0f).iq_ref < 0.0f);
        assert(near(run(&c, &ctrl.ref, -sign * 120.0f).iq_ref, sign * 4.0f));
        assert(near(run(&c, &ctrl.ref, 0.0f).iq_ref, sign * 4.0f));
        if (ctrl.ref.ctrl_type == REF_CTRL_CURRENT)
            assert(near(run(&c, &ctrl.ref, sign * 120.0f).id_ref, -2.0f));
        cascade_fb_t fb = {.vel = sign * 120.0f, .vel_fast = -sign * 120.0f};
        cascade_out_t out;
        cascade_control_run(&c, &ctrl.ref, &fb, &out);
        assert(near(out.iq_ref, sign * 4.0f)); /* actual reversal: preserve braking */
        fb.vel = -sign * 120.0f; fb.vel_fast = sign * 120.0f;
        cascade_control_run(&c, &ctrl.ref, &fb, &out);
        assert(sign * out.iq_ref < 0.0f); /* current motion direction needs braking */
    }
    puts("PASS CURRENT/TORQUE/MIT/FIELD_WEAKENING/SENSORLESS: both signs, independent torque/current caps, braking, reversal and recovery");
}

static void pt_after_transition(void)
{
    for (int sign = -1; sign <= 1; sign += 2)
    {
        motor_param_t p = params();
        system_state_t sys = {0};
        cascade_ctrl_t c;
        motor_pid_profile_init(&p);
        cascade_control_init(&c, &p, 0.001f, 0.0005f);
        motor_ctrl_init(&sys.motor, &p, 0.0001f);
        transition_mgr_init(&sys.trans_mgr, sys.motor.dt);
        sys.trans_mgr.smooth_cfg.torque_rate = 0.0f;
        sys.top_state = TOP_FSM_RUN;
        sys.motor.run_state = RUN_STATE_TORQUE;
        sys.motor.ref.ctrl_type = REF_CTRL_TORQUE;
        sys.motor.ref.torque = sign * 4.0f;
        sys.motor.fb.torque = sign * 4.0f;
        sys.motor.fb.vel = sign * 60.0f;
        sys.motor.cmd.torque = sign * 2.0f;
        sys.motor.cmd.pt_vel_lim = 50.0f;
        sys.motor.cmd.pt_current_lim = 3.0f;
        sys.motor.cmd.pt_slope = 10.0f;
        transition_mgr_on_mode_switch(&sys.trans_mgr, RUN_STATE_PROFILE_TORQUE,
                                      100u, &sys.motor.ref);
        for (unsigned i = 0; i < 120u; ++i)
        {
            transition_mgr_step(&sys.trans_mgr, &sys);
            assert(sign * run(&c, &sys.motor.ref, sign * 60.0f).iq_ref <= 0.0f);
        }
        assert(sys.motor.ref.speed_lim == 50.0f);
        assert(near(run(&c, &sys.motor.ref, sign * 43.75f).iq_ref, sign * 1.5f));
        assert(near(run(&c, &sys.motor.ref, -sign * 60.0f).iq_ref, sign * 3.0f));
        sys.motor.cmd.pt_vel_lim = 1000.0f;
        motor_ctrl_dispatch(&sys.motor);
        assert(run(&c, &sys.motor.ref, sign * 100.0f).iq_ref == 0.0f);
        assert(near(run(&c, &sys.motor.ref, sign * 87.5f).iq_ref, sign * 1.5f));
        sys.motor.cmd.pt_vel_lim = 0.0f;
        motor_ctrl_dispatch(&sys.motor);
        assert(near(run(&c, &sys.motor.ref, sign * 87.5f).iq_ref, sign * 1.5f));
        derate = 0.2f;
        assert(near(run(&c, &sys.motor.ref, sign * 87.5f).iq_ref, sign * 1.0f));
        derate = 1.0f;
        sys.motor.run_state = RUN_STATE_TORQUE;
        motor_ctrl_dispatch(&sys.motor);
        assert(sys.motor.ref.speed_lim == 0.0f && sys.motor.ref.current_lim == 0.0f);
    }
    puts("PASS PT: final mixed reference is limited once, local cap cannot exceed max_speed; current cap/derating retained");
}

static void outer_loops_and_invalid_feedback(void)
{
    for (int sign = -1; sign <= 1; sign += 2)
    {
        motor_param_t p = params();
        cascade_ctrl_t c;
        motor_ref_t ref = {.ctrl_type = REF_CTRL_VELOCITY, .vel = sign * 300.0f,
            .pos_profile = MOTOR_PID_PROFILE_POSITION, .vel_profile = MOTOR_PID_PROFILE_VELOCITY};
        motor_pid_profile_init(&p);
        cascade_control_init(&c, &p, 0.001f, 0.0005f);
        (void)run(&c, &ref, sign * 120.0f);
        assert(c.vel_setpoint == sign * 100.0f);
        p.motor_base.max_speed = 40.0f;
        (void)run(&c, &ref, sign * 120.0f);
        assert(c.vel_setpoint == sign * 40.0f);
        ref.ctrl_type = REF_CTRL_POSITION;
        c.vel_setpoint = sign * 200.0f;
        (void)run(&c, &ref, sign * 120.0f);
        assert(c.vel_setpoint == sign * 40.0f);
        ref.vel_ff = sign * 500.0f;
        cascade_fb_t fb = {0};
        cascade_control_run_position(&c, &ref, &fb);
        assert(c.vel_setpoint == sign * 40.0f);
        ref.ctrl_type = REF_CTRL_CURRENT;
        ref.iq = ref.id = 2.0f;
        const float invalid[] = {NAN, INFINITY, -INFINITY};
        for (unsigned i = 0; i < 3; ++i)
        {
            cascade_out_t out = run(&c, &ref, invalid[i]);
            assert(out.id_ref == 0.0f && out.iq_ref == 0.0f);
        }
        p.motor_base.max_speed = 0.0f;
        assert(run(&c, &ref, 0.0f).iq_ref == 0.0f);
        p.motor_base.max_speed = NAN;
        assert(run(&c, &ref, 0.0f).iq_ref == 0.0f);
        p.motor_base.max_speed = 100.0f;
        const float invalid_limits[] = {-1.0f, NAN, INFINITY};
        for (unsigned i = 0; i < 3; ++i)
        {
            ref.speed_lim = invalid_limits[i];
            cascade_out_t out = run(&c, &ref, 0.0f);
            assert(out.id_ref == 0.0f && out.iq_ref == 0.0f);
        }
        ref.speed_lim = 0.1f; /* minimum band must never exceed the local cap */
        assert(near(run(&c, &ref, 0.05f).iq_ref, 0.05f));
        assert(run(&c, &ref, 0.1f).iq_ref == 0.0f);
    }
    puts("PASS velocity/position targets clamp after handoff and hot limit changes; NaN/Inf feedback suppresses current");
}

static void zero_force_passive_and_sweep(void)
{
    motor_param_t p = params();
    motor_ctrl_t ctrl;
    cascade_ctrl_t c;
    motor_pid_profile_init(&p);
    cascade_control_init(&c, &p, 0.001f, 0.0005f);
    motor_ctrl_init(&ctrl, &p, 0.0001f);
    ctrl.run_state = RUN_STATE_ZERO_FORCE;
    motor_ctrl_dispatch(&ctrl);
    assert(run(&c, &ctrl.ref, 120.0f).iq_ref == 0.0f);
    ctrl.run_state = RUN_STATE_PASSIVE_TORQUE;
    ctrl.load_sim.t_set = 2.0f;
    ctrl.fb.vel = 120.0f;
    motor_load_sim_reset(&ctrl);
    for (unsigned i = 0; i < 20000; ++i) motor_ctrl_dispatch(&ctrl);
    assert(ctrl.ref.torque < 0.0f);
    assert(near(run(&c, &ctrl.ref, 120.0f).iq_ref, ctrl.ref.torque / p.motor_base.kt));
    for (unsigned mode = 0; mode < 7; ++mode)
    {
        if (mode == 3 || mode == 4 || mode == 5) continue;
        ctrl.run_state = RUN_STATE_TEST_SWEEP_FREQ;
        ctrl.sweep_active = 1;
        ctrl.sweep_state = MOTOR_SWEEP_STATE_MEASURE;
        ctrl.sweep_test_mode = (uint8_t)mode;
        ctrl.sweep_bias = 2.0f;
        ctrl.sweep_amp = 0.0f;
        ctrl.sweep_measure_ticks = 100;
        motor_ctrl_dispatch(&ctrl);
        assert(run(&c, &ctrl.ref, 120.0f).iq_ref < 0.0f);
        assert(run(&c, &ctrl.ref, -120.0f).iq_ref > 0.0f);
    }
    puts("PASS zero-force stays free, passive braking is preserved, torque/current sweep paths are limited");
}

static void direct_pwm_paths(void)
{
    motor_param_t p = params();
    cur_loop_t loop;
    motor_ref_t ref = {0};
    cascade_out_t out = {0};
    memset(&motor, 0, sizeof(motor));
    motor.phase_current.update = sample;
    motor.half_bridge.set_3pwm = set_pwm;
    foc_init(&motor.foc, phase_current, angle);
    cur_loop_init(&loop, &motor, &p, 0.0001f);
    for (unsigned mode = 0; mode < 2; ++mode)
    for (int sign = -1; sign <= 1; sign += 2)
    {
        ref.ctrl_type = mode ? REF_CTRL_VOLTAGE : REF_CTRL_DUTY;
        ref.voltage = sign * 3.0f;
        ref.ud = 1.0f;
        ref.duty = sign * 0.2f;
        motor.motor_param.slide_rad_s = sign * 99.0f;
        cur_loop_run(&loop, &ref, &out);
        assert(pwm[0] || pwm[1] || pwm[2]);
        motor.motor_param.slide_rad_s = sign * 87.5f;
        cur_loop_run(&loop, &ref, &out);
        if (mode)
        {
            assert(near(motor.foc.u_dq.d, 0.5f / dev_power_monitor.vbus));
            assert(near(motor.foc.u_dq.q, sign * 1.5f / dev_power_monitor.vbus));
        }
        else
            assert(fabsf((float)pwm[0] - (4250.0f + sign * 425.0f)) <= 1.0f);
        motor.motor_param.slide_rad_s = sign * 100.0f;
        cur_loop_run(&loop, &ref, &out);
        assert(pwm[0] == 0 && pwm[1] == 0 && pwm[2] == 0);
        motor.motor_param.slide_rad_s = sign * 50.0f;
        motor.motor_param.raw_rad_s = sign * 100.0f;
        cur_loop_run(&loop, &ref, &out);
        assert(pwm[0] == 0 && pwm[1] == 0 && pwm[2] == 0);
        motor.motor_param.raw_rad_s = NAN;
        cur_loop_run(&loop, &ref, &out);
        assert(pwm[0] == 0 && pwm[1] == 0 && pwm[2] == 0);
        motor.motor_param.raw_rad_s = 0.0f;
        motor.motor_param.slide_rad_s = NAN;
        cur_loop_run(&loop, &ref, &out);
        assert(pwm[0] == 0 && pwm[1] == 0 && pwm[2] == 0);
    }
    puts("PASS voltage/duty bypass paths withdraw all PWM at either speed boundary and invalid feedback");
}

static void bounded_acceleration_model(void)
{
    for (int sign = -1; sign <= 1; sign += 2)
    {
        motor_param_t p = params();
        cascade_ctrl_t c;
        motor_ref_t ref = {.ctrl_type = REF_CTRL_CURRENT, .iq = sign * 10.0f};
        float velocity = 0.0f;
        motor_pid_profile_init(&p);
        cascade_control_init(&c, &p, 0.001f, 0.0005f);
        for (unsigned i = 0; i < 10000; ++i)
        {
            float iq = run(&c, &ref, velocity).iq_ref;
            velocity += (p.motor_base.kt * iq / 0.01f) * c.dt_vel;
            assert(fabsf(velocity) <= p.motor_base.max_speed);
        }
        assert(fabsf(velocity) > 99.9f);
    }
    puts("PASS ideal inertia model approaches max_speed in both directions without repeated torque cutoff");
}

static void drive_loss_latches(void)
{
    motor_param_t p = params();
    cur_loop_t loop;
    motor_ref_t ref = {.ctrl_type = REF_CTRL_TORQUE};
    cascade_out_t out = {.iq_ref = 2.5f};
    p.motor_base.peak_current = 20.0f;
    p.motor_base.max_speed = 360.0f;
    memset(&motor, 0, sizeof(motor));
    motor.phase_current.update = sample;
    motor.half_bridge.set_3pwm = set_pwm;
    foc_init(&motor.foc, phase_current, angle);
    cur_loop_init(&loop, &motor, &p, 0.0001f);
    injected_id = 35.0f; injected_iq = 0.0f;
    for (unsigned i = 0; i < 5; ++i) cur_loop_run(&loop, &ref, &out);
    assert(loop.protection_fault == FAULT_I_OVER_PEAK);
    assert(pwm[0] == 0 && pwm[1] == 0 && pwm[2] == 0);
    injected_id = injected_iq = 0.0f;
    cur_loop_run(&loop, &ref, &out);
    assert(loop.protection_fault == FAULT_I_OVER_PEAK && pwm[0] == 0);
    cur_loop_reset(&loop);
    p.motor_base.peak_current = 60.0f;
    injected_id = 20.0f; injected_iq = 2.5f;
    for (unsigned i = 0; i < 32; ++i) cur_loop_run(&loop, &ref, &out);
    assert(loop.protection_fault == FAULT_I_OVER_PEAK);
    cur_loop_reset(&loop);
    injected_id = injected_iq = 0.0f;
    motor.motor_param.slide_rad_s = 65.0f * 19.6f; /* photographed joint speed */
    for (unsigned i = 0; i < 12; ++i) cur_loop_run(&loop, &ref, &out);
    assert(loop.protection_fault == FAULT_MOTOR_OVER_SPEED);
    assert(pwm[0] == 0 && pwm[1] == 0 && pwm[2] == 0);
    cur_loop_reset(&loop);
    motor.motor_param.slide_rad_s = 0.0f;
    motor.motor_param.raw_rad_s = -480.0f; /* above 360 * 1.3; must not wait for PLL */
    for (unsigned i = 0; i < 12; ++i) cur_loop_run(&loop, &ref, &out);
    assert(loop.protection_fault == FAULT_MOTOR_OVER_SPEED && pwm[0] == 0);
    cur_loop_reset(&loop);
    motor.motor_param.raw_rad_s = 0.0f;
    /* Production uses a 10% (at least 5 rad/s) fast fault margin.
     * Check both speed sources and directions, including equality and debounce. */
    p.motor_base.max_speed = 400.0f;
    for (int sign = -1; sign <= 1; sign += 2)
    {
        for (unsigned fast = 0; fast < 2; ++fast)
        {
            cur_loop_reset(&loop);
            motor.motor_param.slide_rad_s = fast ? 0.0f : sign * 439.0f;
            motor.motor_param.raw_rad_s = fast ? sign * 439.0f : 0.0f;
            for (unsigned i = 0; i < 50; ++i) cur_loop_run(&loop, &ref, &out);
            assert(loop.protection_fault == 0u);
            if (fast) motor.motor_param.raw_rad_s = sign * 440.0f;
            else motor.motor_param.slide_rad_s = sign * 440.0f;
            for (unsigned i = 0; i < 50; ++i) cur_loop_run(&loop, &ref, &out);
            assert(loop.protection_fault == 0u);
            if (fast) motor.motor_param.raw_rad_s = sign * 441.0f;
            else motor.motor_param.slide_rad_s = sign * 441.0f;
            for (unsigned i = 0; i < 9; ++i) cur_loop_run(&loop, &ref, &out);
            assert(loop.protection_fault == 0u); /* less than 1 ms */
            for (unsigned i = 0; i < 3; ++i) cur_loop_run(&loop, &ref, &out);
            assert(loop.protection_fault == FAULT_MOTOR_OVER_SPEED);
            assert(pwm[0] == 0 && pwm[1] == 0 && pwm[2] == 0);
        }
    }
    cur_loop_reset(&loop);
    motor.motor_param.slide_rad_s = motor.motor_param.raw_rad_s = 0.0f;
    puts("PASS existing 10% fast overspeed margin: +/-439 and +/-440 retained; +/-441 stops after 1 ms for PLL/raw");
    injected_id = 20.0f;
    for (unsigned i = 0; i < 10; ++i) cur_loop_run(&loop, &ref, &out);
    assert(loop.protection_fault == 0u); /* short settling transient is allowed */
    ref.ctrl_type = REF_CTRL_VOLTAGE;
    cur_loop_run(&loop, &ref, &out);
    assert(loop.current_excess_time == 0.0f); /* bypass interrupts the continuous timer */
    ref.ctrl_type = REF_CTRL_TORQUE;
    injected_id = 0.0f;
    cur_loop_run(&loop, &ref, &out);
    assert(loop.current_excess_time == 0.0f);
    out.id_ref = injected_id = 20.0f;
    out.iq_ref = injected_iq = 40.0f;
    for (unsigned i = 0; i < 50; ++i) cur_loop_run(&loop, &ref, &out);
    assert(loop.protection_fault == 0u); /* legitimate high current tracks its reference */
    injected_id = injected_iq = 0.0f;
    puts("PASS excess current, uncommanded Id and PLL/fast overspeed latch zero PWM; settling and tracked dq current are retained");
}

static void speed_observer_compatibility(void)
{
    const motion_vel_method_e methods[] = {VEL_METHOD_DIFF, VEL_METHOD_LSQ, VEL_METHOD_PLL};
    for (unsigned method = 0; method < 3; ++method)
    for (int sign = -1; sign <= 1; sign += 2)
    {
        motion_param_t observer;
        motion_param_init(&observer, 14u, 10u, NULL);
        observer.set_update_freq(&observer, 2000u);
        observer.set_vel_method(&observer, methods[method]);
        observer.update(&observer, MOTION_TYPE_ELE_VEL_RADIAN, 350.0f);
        assert(observer.raw_rad_s == 0.0f);
        float degrees = 350.0f;
        for (unsigned i = 1; i <= 1000; ++i)
        {
            double phase = fmod(350.0 + sign * 360.0 * 57.29577951308232 * 0.0005 * i, 360.0);
            if (phase < 0.0) phase += 360.0;
            degrees = (float)phase;
            observer.update(&observer, MOTION_TYPE_ELE_VEL_RADIAN, degrees);
            assert(fabsf(observer.raw_rad_s - sign * 360.0f) < 0.02f);
            if (i > 200)
                assert(fabsf(observer.slide_rad_s - sign * 360.0f) < 0.2f);
        }
        observer.set_vel_method(&observer, methods[(method + 1u) % 3u]);
        observer.update(&observer, MOTION_TYPE_ELE_VEL_RADIAN, degrees);
        assert(observer.raw_rad_s == 0.0f && observer.slide_rad_s == 0.0f);
    }
    puts("PASS fast speed preserves DIFF/LSQ/PLL multi-turn wrap and method-change initialization in both directions");
}

static float qh_lag_case(int sign, float inertia, float tau, int original)
{
    motor_param_t p = params();
    cascade_ctrl_t c;
    motion_param_t observer;
    motor_ref_t ref = {.ctrl_type = REF_CTRL_TORQUE, .vel_profile = MOTOR_PID_PROFILE_VELOCITY};
    p.motor_base.kt = 0.096f;
    p.motor_base.inertia = 0.000190845f;
    p.motor_base.peak_current = 60.0f;
    p.motor_base.max_speed = 360.0f;
    p.position_loop.speed_kp = 0.2f;
    motor_pid_profile_init(&p);
    cascade_control_init(&c, &p, 0.001f, 0.0005f);
    motion_param_init(&observer, 14u, 10u, NULL);
    observer.set_update_freq(&observer, 2000u);
    observer.set_vel_method(&observer, VEL_METHOD_PLL);
    observer.vel_initialized = true;
    observer.pll_omega = sign * 282.24f * 57.2957795131f;
    float speed = sign * 282.24f, iq = 0.0f, target = 0.0f, peak = 0.0f;
    double position = 0.0;
    for (unsigned tick = 0; tick < 12000; ++tick)
    {
        if (tick % 5u == 0u)
        {
            double turns = position / 6.283185307179586;
            turns -= floor(turns);
            float degrees = (float)(floor(turns * 2097152.0) * 360.0 / 2097152.0);
            observer.update(&observer, MOTION_TYPE_ELE_VEL_RADIAN, degrees);
            ref.torque = sign * (tick < 1000u ? 3.0f : 4.0f) / (19.6f * 0.85f);
            if (original)
                target = motor_speed_limit_current(ref.torque / p.motor_base.kt,
                                                   observer.slide_rad_s, 360.0f);
            else
            {
                cascade_fb_t fb = {.vel = observer.slide_rad_s, .vel_fast = observer.raw_rad_s};
                cascade_out_t out;
                cascade_control_run(&c, &ref, &fb, &out);
                target = out.iq_ref;
            }
        }
        iq += (1.0f - expf(-0.0001f / tau)) * (target - iq);
        speed += (p.motor_base.kt * iq - 0.000002f * speed) / inertia * 0.0001f;
        position += speed * 0.0001;
        if (fabsf(speed) > peak) peak = fabsf(speed);
        assert(isfinite(speed));
    }
    return peak;
}

static void qh_dynamic_regression(void)
{
    const float inertia[] = {0.000190845f, 0.00005f, 0.00002f};
    const float tau[] = {0.0002f, 0.001f, 0.002f};
    float old_peak = 0.0f, new_peak = 0.0f;
    for (unsigned j = 0; j < 3; ++j)
    for (unsigned t = 0; t < 3; ++t)
    for (int sign = -1; sign <= 1; sign += 2)
    {
        float before = qh_lag_case(sign, inertia[j], tau[t], 1);
        float after = qh_lag_case(sign, inertia[j], tau[t], 0);
        if (before > old_peak) old_peak = before;
        if (after > new_peak) new_peak = after;
        assert(after < 396.0f);
    }
    assert(old_peak > 396.0f);
    printf("PASS QH G=19.6 3->4 Nm, real PLL/encoder + delayed current, 18 cases: old peak=%g, fixed peak=%g rad/s\n", old_peak, new_peak);
}

static motor_param_t qh_hold_params(void)
{
    motor_param_t p = params();
    p.motor_base.kt = 0.0874096f;
    p.motor_base.inertia = 0.000260139f;
    p.motor_base.peak_current = 30.0f;
    p.motor_base.peak_torque = p.motor_base.kt * p.motor_base.peak_current;
    p.motor_base.max_speed = 330.0f;
    p.position_loop.speed_kp = 0.2f;
    p.position_loop.speed_ki = 2.0f;
    p.gearbox_param.gear_ratio = 19.6f;
    p.gearbox_param.gear_efficiency = 0.85f;
    return p;
}

static void torque_hold_limits_and_reset(void)
{
    for (int sign = -1; sign <= 1; sign += 2)
    {
        motor_param_t p = qh_hold_params();
        cascade_ctrl_t c;
        motor_ref_t ref = {.ctrl_type = REF_CTRL_TORQUE,
            .vel_profile = MOTOR_PID_PROFILE_VELOCITY,
            .pos_profile = MOTOR_PID_PROFILE_POSITION};
        cascade_fb_t fb = {.vel = sign * 330.0f, .vel_fast = sign * 330.0f};
        cascade_out_t out;
        float request = 30.0f / motor_mode_torque_ratio(&p) / p.motor_base.kt;
        ref.torque = sign * request * p.motor_base.kt;
        fb.iq = sign * request;
        motor_pid_profile_init(&p);
        cascade_control_init(&c, &p, 0.001f, 0.0005f);
        c.pid_vel.integral = 7.0f;
        cascade_control_run(&c, &ref, &fb, &out);
        assert(near(out.iq_ref, sign * request)); /* nonzero torque at exactly the cap */
        assert(near(c.pid_vel.integral, 7.0f));
        ref.torque = sign * 2.0f * p.motor_base.kt;
        cascade_control_run(&c, &ref, &fb, &out);
        assert(near(out.iq_ref, sign * 2.0f) && c.torque_speed_integral <= 2.0f);
        ref.current_lim = 0.75f;
        cascade_control_run(&c, &ref, &fb, &out);
        assert(near(out.iq_ref, sign * 0.75f));
        derate = 0.01f;
        cascade_control_run(&c, &ref, &fb, &out);
        assert(near(out.iq_ref, sign * 0.3f) && c.torque_speed_integral <= 0.3f);
        derate = 1.0f;
        ref.current_lim = 0.0f;
        ref.torque = -sign * p.motor_base.kt;
        cascade_control_run(&c, &ref, &fb, &out);
        assert(near(out.iq_ref, -sign * 1.0f) && c.torque_speed_integral == 0.0f);
        ref.torque = 0.0f;
        cascade_control_run(&c, &ref, &fb, &out);
        assert(out.iq_ref == 0.0f && c.torque_speed_direction == 0);
        ref.torque = sign * request * p.motor_base.kt;
        fb.vel_fast = sign * 350.0f; /* persistent raw overspeed must overrule a lagging PLL */
        fb.vel = sign * 320.0f;
        cascade_control_run(&c, &ref, &fb, &out);
        assert(sign * out.iq_ref < 0.0f && c.torque_speed_integral > 0.0f);
        fb.vel_fast = fb.vel = sign * 330.0f;
        cascade_control_reset_torque_speed(&c);
        cascade_control_run(&c, &ref, &fb, &out);
        assert(c.torque_speed_integral > 0.0f);
        ref.ctrl_type = REF_CTRL_CURRENT;
        ref.iq = sign * 2.0f;
        cascade_control_run(&c, &ref, &fb, &out);
        assert(out.iq_ref == 0.0f && c.torque_speed_integral == 0.0f);
        ref.ctrl_type = REF_CTRL_TORQUE;
        const float invalid[] = {NAN, INFINITY, -INFINITY};
        for (unsigned i = 0; i < 3; ++i)
        {
            fb.vel_fast = invalid[i];
            cascade_control_run(&c, &ref, &fb, &out);
            assert(out.iq_ref == 0.0f && c.torque_speed_direction == 0);
        }
        fb.vel_fast = fb.vel;
        s_motor_pid_profiles[MOTOR_PID_PROFILE_VELOCITY].param.ki = NAN;
        cascade_control_run(&c, &ref, &fb, &out);
        assert(out.iq_ref == 0.0f);
        s_motor_pid_profiles[MOTOR_PID_PROFILE_VELOCITY].param.ki = 0.0f;
        cascade_control_run(&c, &ref, &fb, &out);
        assert(out.iq_ref == 0.0f && c.torque_speed_integral == 0.0f);
        s_motor_pid_profiles[MOTOR_PID_PROFILE_VELOCITY].param.ki = 2.0f;
        ref.speed_lim = 0.1f;
        fb.vel = fb.vel_fast = sign * 0.125f;
        cascade_control_reset_torque_speed(&c);
        cascade_control_run(&c, &ref, &fb, &out);
        assert(sign * out.iq_ref < 0.0f); /* tiny cap must not inherit a 0.5 rad/s guard */
        cascade_control_reset(&c);
        assert(c.torque_speed_integral == 0.0f && c.torque_speed_direction == 0);
    }
    puts("PASS torque hold at max speed; live torque/current/derating caps, passive braking, zero, current-mode handoff, raw overspeed, tiny caps, reset and invalid values");
}

static void torque_feedback_spikes_and_guard_continuity(void)
{
    for (int sign = -1; sign <= 1; sign += 2)
    {
        motor_param_t p = qh_hold_params();
        cascade_ctrl_t c;
        motor_ref_t ref = {.ctrl_type = REF_CTRL_TORQUE,
            .vel_profile = MOTOR_PID_PROFILE_VELOCITY,
            .torque = sign * 30.0f / (19.6f * 0.85f)};
        cascade_fb_t fb = {.vel = sign * 330.0f, .vel_fast = sign * 330.0f,
            .iq = sign * 14.0f};
        cascade_out_t out;
        motor_pid_profile_init(&p);
        cascade_control_init(&c, &p, 0.001f, 0.0005f);
        cascade_control_run(&c, &ref, &fb, &out);
        for (unsigned i = 0; i < 2000; ++i)
        {
            /* A valid but isolated encoder difference-speed spike is not a PLL error. */
            fb.vel_fast = sign * (330.0f + (i % 20u == 0u ? 20.0f : 0.0f));
            cascade_control_run(&c, &ref, &fb, &out);
            assert(near(out.iq_ref, sign * 14.0f));
            assert(near(c.torque_speed_integral, 14.0f));
        }
        cascade_control_reset(&c);
        float request = fabsf(ref.torque / p.motor_base.kt);
        fb.iq = sign * request;
        fb.vel_fast = sign * 336.59f;
        cascade_control_run(&c, &ref, &fb, &out);
        float before = out.iq_ref;
        fb.vel_fast = sign * 336.61f;
        cascade_control_run(&c, &ref, &fb, &out);
        cascade_control_run(&c, &ref, &fb, &out);
        assert(fabsf(out.iq_ref - before) < 0.1f);
        assert(c.torque_speed_integral > request - 0.1f); /* no threshold integral wipe */
        fb.vel_fast = sign * 350.0f;
        cascade_control_run(&c, &ref, &fb, &out);
        cascade_control_run(&c, &ref, &fb, &out);
        assert(sign * out.iq_ref < 0.0f);
        float stored = c.torque_speed_integral;
        for (unsigned i = 0; i < 100; ++i)
            cascade_control_run(&c, &ref, &fb, &out);
        assert(c.torque_speed_integral < stored && c.torque_speed_integral >= 0.0f);
        ref.torque = 0.0f;
        cascade_control_run(&c, &ref, &fb, &out);
        assert(out.iq_ref == 0.0f && c.torque_fast_valid == 0u);
    }
    puts("PASS +/- raw single-beat spikes do not modulate holding torque; guard crossing is continuous; sustained raw overspeed brakes and tracks down integral");
}

/* Real mode dispatch, ISR coordinate conversion, production cascade and encoder/PLL.
 * Plant: rigid inertia + 0.2/1/2 ms current lag, not a switching inverter or real bench. */
static void qh_load_hold_case(int sign, float actual_inertia, float tau, float ki)
{
    const float loads[] = {0.0f, 5.0f, 10.0f, 20.0f, 28.0f, 0.0f, 35.0f, 0.0f};
    const unsigned stage_ticks = 20000u;
    motor_param_t p = qh_hold_params();
    host_loop_t m = {0};
    cascade_ctrl_t c;
    motion_param_t observer;
    cascade_out_t out = {0};
    p.position_loop.speed_ki = ki;
    m.position.gear_ratio = p.gearbox_param.gear_ratio;
    motor_pid_profile_init(&p);
    motor_ctrl_init(&m.sys.motor, &p, 0.0001f);
    m.sys.motor.run_state = RUN_STATE_TORQUE;
    m.sys.motor.cmd.torque = sign * 30.0f;
    motor_ctrl_dispatch(&m.sys.motor);
    motor_ref_t ref = convert_reference(&m);
    float requested = fabsf(ref.torque / p.motor_base.kt);
    cascade_control_init(&c, &p, 0.001f, 0.0005f);
    c.pid_vel.integral = 7.0f;
    motion_param_init(&observer, 14u, 10u, NULL);
    observer.set_update_freq(&observer, 2000u);
    observer.set_vel_method(&observer, VEL_METHOD_PLL);
    float speed = 0.0f, iq = 0.0f, peak = 0.0f, max_error = 0.0f;
    double position = 0.0;
    for (unsigned stage = 0; stage < sizeof(loads) / sizeof(loads[0]); ++stage)
    {
        double tail_speed = 0.0;
        for (unsigned tick = 0; tick < stage_ticks; ++tick)
        {
            if (tick % 5u == 0u)
            {
                double turns = position / 6.283185307179586;
                turns -= floor(turns);
                float degrees = (float)(floor(turns * 2097152.0) * 360.0 / 2097152.0);
                observer.update(&observer, MOTION_TYPE_ELE_VEL_RADIAN, degrees);
                cascade_fb_t fb = {.vel = observer.slide_rad_s, .vel_fast = observer.raw_rad_s, .iq = iq};
                cascade_control_run(&c, &ref, &fb, &out);
                assert(sign * out.iq_ref <= requested + 0.0001f);
                assert(fabsf(out.iq_ref) <= p.motor_base.peak_current + 0.0001f);
                assert(c.torque_speed_integral >= 0.0f && c.torque_speed_integral <= requested);
                assert(near(c.pid_vel.integral, 7.0f));
            }
            /* Gradual loading, but an abrupt unload at stage 5 exercises stored holding current. */
            float load = loads[stage];
            if (stage > 0u && load > loads[stage - 1u] && tick < 1000u)
                load = loads[stage - 1u] + (load - loads[stage - 1u]) * tick / 1000.0f;
            iq += (1.0f - expf(-0.0001f / tau)) * (out.iq_ref - iq);
            float drag = load / motor_mode_torque_ratio(&p) + 0.08f;
            float next = speed + (p.motor_base.kt * iq - sign * drag - 0.000002f * speed)
                                   / actual_inertia * 0.0001f;
            speed = sign * next < 0.0f ? 0.0f : next; /* resisting load holds at stall */
            position += speed * 0.0001;
            peak = fmaxf(peak, fabsf(speed));
            assert(isfinite(speed) && fabsf(speed) < 363.0f); /* unchanged 10% fault boundary */
            if (tick >= stage_ticks - 2500u) tail_speed += sign * speed;
        }
        float average = (float)(tail_speed / 2500.0);
        if (stage == 6u)
        {
            assert(average < 0.01f); /* more load than 30 Nm: torque saturates and stalls */
            assert(near(out.iq_ref, sign * requested));
        }
        else
        {
            max_error = fmaxf(max_error, fabsf(average - 330.0f));
            assert(fabsf(average - 330.0f) < 1.0f);
        }
    }
    printf("PASS QH 30 Nm / 330 rad/s sign=%d J=%g tau=%g Ki=%g: loads 0/5/10/20/28/unload/35-stall/restart, steady error=%g, peak=%g rad/s\n",
        sign, actual_inertia, tau, ki, max_error, peak);
}

static void qh_load_hold_regression(void)
{
    const float inertia[] = {0.000260139f, 0.001040556f};
    const float tau[] = {0.0002f, 0.001f, 0.002f};
    const float ki[] = {2.0f, 6.0f};
    for (unsigned j = 0; j < 2; ++j)
    for (unsigned t = 0; t < 3; ++t)
    for (unsigned k = 0; k < 2; ++k)
    for (int sign = -1; sign <= 1; sign += 2)
        qh_load_hold_case(sign, inertia[j], tau[t], ki[k]);
}

int main(void)
{
    joint_speed_conversion();
    current_and_torque_modes();
    pt_after_transition();
    outer_loops_and_invalid_feedback();
    zero_force_passive_and_sweep();
    direct_pwm_paths();
    bounded_acceleration_model();
    drive_loss_latches();
    speed_observer_compatibility();
    qh_dynamic_regression();
    torque_hold_limits_and_reset();
    torque_feedback_spikes_and_guard_continuity();
    qh_load_hold_regression();
    return 0;
}
