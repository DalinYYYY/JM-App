/* QH8919 1# 20261022 parameters. Averaged PMSM/inverter, quantized ADC/encoder,
 * one PWM-period delay plus zero-order hold. No hardware noise/deadtime/CPU model. */
#include "current_loop.h"
#include "fault_def.h"
#include "motor_pid_profile.h"
#include "motor_pid_autotune.h"
#include "motor_info.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

host_power_t dev_power_monitor = {48.0f};
static dev_motor_t motor;
static float id, iq, omega, alpha_v, beta_v;
static double position;
float fault_mgr_get_derate(void) { return 1.0f; }
float friction_comp_current(float k, float c, float v, float w)
{ (void)k; (void)c; (void)v; (void)w; return 0.0f; }
float cogging_comp_current(float a, uint8_t e, float g)
{ (void)a; (void)e; (void)g; return 0.0f; }
void dev_dwt_counter_start(uint8_t s) { (void)s; }
void dev_dwt_counter_stop(uint8_t s) { (void)s; }
static float quantize(float i) { return roundf(i / 0.01611328125f) * 0.01611328125f; }
static void sample(host_phase_t *p)
{
    float angle = (float)fmod(position * 14.0, 6.283185307179586);
    float a = id * cosf(angle) - iq * sinf(angle);
    float b = id * sinf(angle) + iq * cosf(angle);
    p->current.a = quantize(a);
    p->current.b = quantize(-0.5f * a + 0.86602540378f * b);
    p->current.c = quantize(-0.5f * a - 0.86602540378f * b);
}
static focCurrent_t current(void)
{
    focCurrent_t i = {motor.phase_current.current.a, motor.phase_current.current.b,
                      motor.phase_current.current.c};
    return i;
}
static float angle(void) { return motor.motor_param.ele_radian; }
static int pwm(host_bridge_t *b, uint32_t a, uint32_t c, uint32_t d)
{
    (void)b;
    float va = dev_power_monitor.vbus * a / 8500.0f;
    float vb = dev_power_monitor.vbus * c / 8500.0f;
    float vc = dev_power_monitor.vbus * d / 8500.0f;
    alpha_v = (2.0f / 3.0f) * (va - 0.5f * (vb + vc));
    beta_v = (vb - vc) * 0.57735026919f;
    return 0;
}
static void load_probe_params(motor_param_t *p)
{
    memset(p, 0, sizeof(*p));
    p->motor_base.r = 5.241480000000e-02f;
    p->motor_base.ld = 5.235770000000e-05f;
    p->motor_base.lq = 5.235770000000e-05f;
    p->motor_base.flux = 4.162360000000e-03f;
    p->motor_base.kt = 8.740960000000e-02f;
    p->motor_base.inertia = 2.601390000000e-04f;
    p->motor_base.peak_current = 6.000000000000e+01f;
    p->current_loop.current_kp_d = 5.000000000000e-01f;
    p->current_loop.current_ki_d = 5.000000000000e+02f;
    p->current_loop.current_kp_q = 5.000000000000e-01f;
    p->current_loop.current_ki_q = 5.000000000000e+02f;
    p->current_loop.current_integral_limit = 3.000000000000e+01f;
    p->position_loop.speed_kp = 2.000000000000e-01f;
    p->position_loop.speed_ki = 6.000000000000e+00f;
    p->current_loop.deadtime_comp_v = 1.774740000000e-01f;
    p->motor_base.rated_voltage = 48.0f; p->motor_base.rated_current = 15.0f;
    p->motor_base.pole_pairs = 14u; p->protection_param.protect_over_current = 30.0f;
    p->current_loop.decoupling_gain = p->current_loop.d_feedforward_gain = p->current_loop.q_feedforward_gain = 1.0f;
    p->current_loop.decouple_algo = p->current_loop.bemf_ff_enable = p->current_loop.deadtime_comp_enable = 1u;
}
static void apply_configured_bandwidth(motor_param_t *p)
{
    motor_info_t info = {0};
    autotune_result_t d, q;
    info.blocks.motor_calib.is_calibrated = 1u;
    info.blocks.motor_calib.pole_pairs = 14u;
    info.blocks.motor_calib.phase_resistance = p->motor_base.r;
    info.blocks.motor_calib.phase_inductance_d = p->motor_base.ld;
    info.blocks.motor_calib.phase_inductance_q = p->motor_base.lq;
    info.blocks.motor_calib.peak_current = p->motor_base.peak_current;
    info.blocks.motor_calib.current_control_bandwidth = 1000.0f;
    assert(motor_pid_autotune_current(&info, 0.0f, &d, &q) == 0);
    p->current_loop.current_kp_d = d.kp; p->current_loop.current_ki_d = d.ki;
    p->current_loop.current_kp_q = q.kp; p->current_loop.current_ki_q = q.ki;
}

static void run_case(float gear, float speed_limit, float torque, int ramp, int tune)
{
    motor_param_t p;
    cur_loop_t cl;
    cascade_ctrl_t cascade;
    cascade_out_t out = {0};
    motor_ref_t ref = {.ctrl_type = REF_CTRL_TORQUE, .vel_profile = MOTOR_PID_PROFILE_VELOCITY};
    load_probe_params(&p);
    int loaded = fabsf(torque) > 20.0f;
    if (loaded)
    {
        /* 20261023 reference export; board tests still require the actual saved PID. */
        p.motor_base.r = 0.073f;
        p.motor_base.ld = p.motor_base.lq = 85.0e-6f;
        p.motor_base.peak_current = 30.0f;
        p.position_loop.speed_ki = 2.0f;
        p.protection_param.protect_over_current = 40.0f;
    }
    if (tune == 1) apply_configured_bandwidth(&p);
    if (tune == 2)
    {
        /* Actual user-supplied config, not the nominal bandwidth estimator. */
        p.current_loop.current_kp_d = p.current_loop.current_kp_q = 0.64f;
        p.current_loop.current_ki_d = p.current_loop.current_ki_q = 550.0f;
    }
    p.motor_base.max_speed = speed_limit;
    memset(&motor, 0, sizeof(motor));
    id = iq = omega = alpha_v = beta_v = 0.0f; position = 0.0;
    motor.phase_current.update = sample;
    motor.half_bridge.set_3pwm = pwm;
    motion_param_init(&motor.motor_param, 14u, 10u, NULL);
    motor.motor_param.set_update_freq(&motor.motor_param, 2000u);
    motor.motor_param.set_vel_method(&motor.motor_param, VEL_METHOD_PLL);
    foc_init(&motor.foc, current, angle);
    motor_pid_profile_init(&p);
    cur_loop_init(&cl, &motor, &p, 0.0001f);
    cascade_control_init(&cascade, &p, 0.001f, 0.0005f);
    float peak_i = 0.0f, peak_w = 0.0f;
    unsigned tick;
    for (tick = 0; tick < 15000u; ++tick)
    {
        float held_a = alpha_v, held_b = beta_v;
        double phase = position / 6.283185307179586;
        phase -= floor(phase);
        float degrees = (float)(floor(phase * 2097152.0) * 360.0 / 2097152.0);
        motor.motor_param.update(&motor.motor_param, tick % 5u == 0u ?
            MOTION_TYPE_ELE_VEL_RADIAN : MOTION_TYPE_ELE_RADIAN, degrees);
        if (tick % 5u == 0u)
        {
            float command = ramp ? fminf(fabsf(torque), tick * 0.0001f * (loaded ? 100.0f : 20.0f)) : fabsf(torque);
            ref.torque = copysignf(command, torque) / (gear * 0.85f);
            cascade_fb_t fb = {.vel = motor.motor_param.slide_rad_s,
                .vel_fast = motor.motor_param.raw_rad_s};
            cascade_control_run(&cascade, &ref, &fb, &out);
            assert(copysignf(1.0f, torque) * out.iq_ref <= fabsf(ref.torque / p.motor_base.kt) + 0.0001f);
        }
        cur_loop_run(&cl, &ref, &out);
        if (loaded)
        {
            const focCurrent_t *phase_i = &motor.foc.current;
            assert(fmaxf(fabsf(phase_i->ia), fmaxf(fabsf(phase_i->ib), fabsf(phase_i->ic))) < 33.0f);
        }
        float magnitude = fmaxf(fabsf(motor.foc.i_dq.d), fabsf(motor.foc.i_dq.q));
        peak_i = fmaxf(peak_i, magnitude);
        peak_w = fmaxf(peak_w, fabsf(omega));
        if (cl.protection_fault != 0u) break;
        for (unsigned step = 0; step < 20u; ++step)
        {
            float theta = (float)fmod(position * 14.0, 6.283185307179586);
            float vd = held_a * cosf(theta) + held_b * sinf(theta);
            float vq = -held_a * sinf(theta) + held_b * cosf(theta);
            float we = omega * 14.0f;
            float did = (vd - p.motor_base.r * id + we * p.motor_base.lq * iq) / p.motor_base.ld;
            float diq = (vq - p.motor_base.r * iq - we * p.motor_base.ld * id - we * p.motor_base.flux) / p.motor_base.lq;
            id += did * 0.000005f;
            iq += diq * 0.000005f;
            float load = loaded && tick >= 6000u && tick < 11000u ?
                copysignf(20.0f / (gear * 0.85f), torque) : 0.0f;
            omega += (p.motor_base.kt * iq - load - 0.000002f * omega) / p.motor_base.inertia * 0.000005f;
            position += omega * 0.000005;
        }
        if (loaded && tick == 10500u) assert(fabsf(fabsf(omega) - speed_limit) < 1.0f);
    }
    if (tune)
    {
        assert(cl.protection_fault == 0u && tick == 15000u);
        assert(peak_i < p.protection_param.protect_over_current);
        assert(peak_w < speed_limit * 1.1f && peak_w > speed_limit * 0.99f);
        if (loaded) assert(fabsf(fabsf(omega) - speed_limit) < 1.0f);
    }
    else
    {
        assert(cl.protection_fault == FAULT_I_OVER_PEAK);
        assert(peak_i > p.protection_param.protect_over_current);
    }
    printf("PASS QH torque=%g Nm max=%g tuned=%d ramp=%d: peak I=%g A speed=%g fault=0x%04X\n",
        torque, speed_limit, tune, ramp, peak_i, peak_w, cl.protection_fault);
}
static void measurement_angle_contract(void)
{
    motor_param_t p;
    cur_loop_t cl;
    load_probe_params(&p);
    p.motor_base.max_speed = 360.0f;
    memset(&motor, 0, sizeof(motor));
    id = 0.0f; iq = 3.433f; omega = 200.0f; position = 0.3;
    motor.phase_current.update = sample;
    motor.half_bridge.set_3pwm = pwm;
    motion_param_init(&motor.motor_param, 14u, 10u, NULL);
    motor.motor_param.update(&motor.motor_param, MOTION_TYPE_ELE_RADIAN, (float)(position * 57.2957795131));
    motor.motor_param.slide_rad_s = motor.motor_param.raw_rad_s = omega;
    float sample_angle = motor.motor_param.ele_radian;
    foc_init(&motor.foc, current, angle);
    motor_pid_profile_init(&p);
    cur_loop_init(&cl, &motor, &p, 0.0001f);
    motor_ref_t ref = {.ctrl_type = REF_CTRL_TORQUE};
    cascade_out_t out = {.iq_ref = 4.0f};
    cur_loop_run(&cl, &ref, &out);
    assert(fabsf(motor.foc.i_dq.d) < 0.02f);
    assert(fabsf(motor.foc.i_dq.q - iq) < 0.02f);
    assert(fabsf(motor.foc.Theta - (sample_angle + omega * 14.0f * 0.00015f)) < 0.00001f);
    motor.foc.set_udq(&motor.foc, 1.0f, 2.0f);
    motor.foc.inverse_park(&motor.foc);
    assert(fabsf(motor.foc.Theta - sample_angle) < 0.00001f);
    assert(fabsf(motor.foc.u_alphaBeta.alpha - (cosf(sample_angle) - 2.0f * sinf(sample_angle))) < 0.00001f);
    puts("PASS current Park uses sample angle; voltage inverse Park leads only; calibration default angle is retained");
}
int main(void)
{
    measurement_angle_contract();
    const float limits[] = {10.0f, 360.0f};
    for (unsigned v = 0; v < 2; ++v)
    for (int ramp = 0; ramp < 2; ++ramp)
    for (int sign = -1; sign <= 1; sign += 2)
        run_case(19.6f, limits[v], sign * 5.0f, ramp, 1);
    for (int ramp = 0; ramp < 2; ++ramp)
    for (int sign = -1; sign <= 1; sign += 2)
        run_case(19.6f, 330.0f, sign * 30.0f, ramp, 1);
    for (int ramp = 0; ramp < 2; ++ramp)
    for (int sign = -1; sign <= 1; sign += 2)
        run_case(19.6f, 330.0f, sign * 30.0f, ramp, 2);
    run_case(19.6f, 360.0f, 5.0f, 0, 0);
    run_case(19.6f, 360.0f, -5.0f, 0, 0);
    return 0;
}
