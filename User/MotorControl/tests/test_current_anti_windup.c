/* Production current/PID/FOC paths with ADC/PWM quantization and an averaged RL
 * release test. Hardware noise, switching/gate timing and CPU latency are absent. */
#include "current_loop.h"
#include "motor_pid_profile.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

host_power_t dev_power_monitor;
static dev_motor_t motor;
static float actual_id, actual_iq, theta, voltage_d, voltage_q;
static uint32_t ccr[3];
float fault_mgr_get_derate(void) { return 1.0f; }
float friction_comp_current(float kt, float coulomb, float viscous, float vel)
{ (void)kt; (void)coulomb; (void)viscous; (void)vel; return 0.0f; }
float cogging_comp_current(float angle, uint8_t enable, float gain)
{ (void)angle; (void)enable; (void)gain; return 0.0f; }
void dev_dwt_counter_start(uint8_t slot) { (void)slot; }
void dev_dwt_counter_stop(uint8_t slot) { (void)slot; }
static float adc_quantize(float value)
{ return roundf(value / (3.3f / 4096.0f / 0.05f)) * (3.3f / 4096.0f / 0.05f); }
static void sample(host_phase_t *phase)
{
    float alpha = actual_id * cosf(theta) - actual_iq * sinf(theta);
    float beta = actual_id * sinf(theta) + actual_iq * cosf(theta);
    phase->current.a = adc_quantize(alpha);
    phase->current.b = adc_quantize(-0.5f * alpha + 0.8660254038f * beta);
    phase->current.c = adc_quantize(-0.5f * alpha - 0.8660254038f * beta);
}
static void calibrate(host_phase_t *phase, uint16_t samples) { (void)phase; (void)samples; }
static focCurrent_t current_cb(void)
{
    focCurrent_t c = {motor.phase_current.current.a, motor.phase_current.current.b,
                      motor.phase_current.current.c};
    return c;
}
static float theta_cb(void)
{ return theta; }
static int pwm(host_bridge_t *bridge, uint32_t a, uint32_t b, uint32_t c)
{
    (void)bridge;
    ccr[0] = a; ccr[1] = b; ccr[2] = c;
    assert(a <= 8500u && b <= 8500u && c <= 8500u);
    float va = dev_power_monitor.vbus * a / 8500.0f;
    float vb = dev_power_monitor.vbus * b / 8500.0f;
    float vc = dev_power_monitor.vbus * c / 8500.0f;
    float alpha = (2.0f / 3.0f) * (va - 0.5f * (vb + vc));
    float beta = (vb - vc) * 0.57735026919f;
    voltage_d = alpha * cosf(theta) + beta * sinf(theta);
    voltage_q = -alpha * sinf(theta) + beta * cosf(theta);
    return 0;
}
static motor_param_t params(void)
{
    motor_param_t p = {0};
    p.motor_base.r = 0.0765728f;
    p.motor_base.ld = p.motor_base.lq = 7.09615e-5f;
    p.motor_base.flux = 0.00416236f;
    p.motor_base.pole_pairs = 14u;
    p.motor_base.rated_current = 15.0f;
    p.motor_base.rated_voltage = 48.0f;
    p.motor_base.peak_current = 60.0f;
    p.motor_base.max_speed = 380.0f;
    p.current_loop.current_kp_d = p.current_loop.current_kp_q = 0.5f;
    p.current_loop.current_ki_d = p.current_loop.current_ki_q = 500.0f;
    p.current_loop.current_integral_limit = 30.0f;
    p.current_loop.decoupling_gain = p.current_loop.d_feedforward_gain = p.current_loop.q_feedforward_gain = 1.0f;
    p.current_loop.decouple_algo = 1u;
    p.current_loop.bemf_ff_enable = 1u;
    p.current_loop.deadtime_comp_v = 0.177474f;
    return p;
}
static void prepare(cur_loop_t *loop, motor_param_t *p, float angle, float bus)
{
    memset(&motor, 0, sizeof(motor));
    actual_id = actual_iq = voltage_d = voltage_q = 0.0f;
    theta = angle;
    dev_power_monitor.vbus = bus;
    motor.phase_current.update = sample;
    motor.phase_current.calibrate_offset = calibrate;
    motor.half_bridge.set_3pwm = pwm;
    foc_init(&motor.foc, current_cb, theta_cb);
    motor_pid_profile_init(p);
    cur_loop_init(loop, &motor, p, 0.0001f);
}
static void assert_voltage_limit(const cur_loop_t *loop, float bus)
{
    float magnitude = hypotf(loop->diag_ud, loop->diag_uq);
    assert(isfinite(magnitude));
    assert(magnitude <= bus * 0.57735026919f + 0.0001f);
}

/* Independent of a plant response: a stuck/unreachable reference must not
 * accumulate integral behind the physical bus limit, even below the PI cap. */
static void vector_saturation_holds_integral(void)
{
    const float buses[] = {12.0f, 24.0f, 48.0f};
    unsigned cases = 0u;
    for (unsigned b = 0u; b < 3u; ++b)
    for (unsigned a = 0u; a < 6u; ++a)
    for (unsigned quadrant = 0u; quadrant < 4u; ++quadrant)
    {
        motor_param_t p = params();
        cur_loop_t loop;
        motor_ref_t ref = {.ctrl_type = REF_CTRL_CURRENT};
        cascade_out_t out = {
            .id_ref = (quadrant & 1u) ? -12.0f : 12.0f,
            .iq_ref = (quadrant & 2u) ? -16.0f : 16.0f};
        p.current_loop.current_kp_d = p.current_loop.current_kp_q = 2.0f;
        prepare(&loop, &p, (float)a * 1.0471975512f, buses[b]);
        for (unsigned tick = 0u; tick < 2000u; ++tick)
        {
            cur_loop_run(&loop, &ref, &out);
            assert_voltage_limit(&loop, buses[b]);
            assert(loop.pid_id.integral == 0.0f && loop.pid_iq.integral == 0.0f);
            assert(fabsf(loop.diag_ud_pi - 2.0f * out.id_ref) < 0.0001f);
            assert(fabsf(loop.diag_uq_pi - 2.0f * out.iq_ref) < 0.0001f);
        }
        /* Reconstruct the actual quantized PWM, not just the logged command. */
        assert(hypotf(voltage_d, voltage_q) <= buses[b] * 0.57735026919f + 0.02f);
        assert(fabsf(loop.diag_ud / loop.diag_uq - out.id_ref / out.iq_ref) < 0.0001f);
        ++cases;
    }
    printf("PASS %u bus/angle/quadrant vector saturation cases; outward integrals held\n", cases);
}

static void compensated_voltage_saturation(void)
{
    for (unsigned direction = 0u; direction < 2u; ++direction)
    {
        float sign = direction ? -1.0f : 1.0f;
        motor_param_t p = params();
        cur_loop_t loop;
        motor_ref_t ref = {.ctrl_type = REF_CTRL_CURRENT};
        cascade_out_t out = {.iq_ref = sign};
        prepare(&loop, &p, 0.0f, 12.0f);
        motor.motor_param.slide_rad_s = sign * 200.0f;
        for (unsigned tick = 0u; tick < 2000u; ++tick)
        {
            cur_loop_run(&loop, &ref, &out);
            assert_voltage_limit(&loop, 12.0f);
            assert(loop.pid_iq.integral == 0.0f);
            assert(fabsf(loop.diag_uq_pi - sign * 0.5f) < 0.0001f);
            assert(fabsf(loop.diag_uq_bemf) > 11.0f);
        }
        /* Opposite integration can cancel excess feedforward while the total
         * voltage is still saturated. Freezing both axes would fail here. */
        out.iq_ref = -sign;
        cur_loop_run(&loop, &ref, &out);
        assert(loop.pid_iq.integral * sign < -0.049f);
        assert_voltage_limit(&loop, 12.0f);
    }
    for (unsigned compensation = 0u; compensation < 2u; ++compensation)
    {
        motor_param_t p = params();
        cur_loop_t loop;
        motor_ref_t ref = {.ctrl_type = REF_CTRL_CURRENT};
        cascade_out_t out = {.iq_ref = 3.0f};
        p.motor_base.flux = 0.0f;
        p.motor_base.lq = 0.004f;
        p.current_loop.deadtime_comp_enable = (uint8_t)compensation;
        p.current_loop.deadtime_comp_v = 7.0f;
        prepare(&loop, &p, 0.0f, 12.0f);
        actual_iq = 2.0f;
        motor.motor_param.slide_rad_s = compensation ? 0.0f : 200.0f;
        cur_loop_run(&loop, &ref, &out);
        assert_voltage_limit(&loop, 12.0f);
        assert(loop.pid_iq.integral == 0.0f);
        assert(fabsf(loop.diag_uq_pi) < 1.0f);
        if (!compensation) assert(fabsf(loop.diag_ud_cross) > 20.0f);
    }
    puts("PASS BEMF/cross/deadtime saturation and integration opposing excess BEMF");
}

static void each_axis_can_unwind(void)
{
    for (unsigned direction = 0u; direction < 2u; ++direction)
    {
        float sign = direction ? -1.0f : 1.0f;
        motor_param_t p = params();
        cur_loop_t loop;
        motor_ref_t ref = {.ctrl_type = REF_CTRL_CURRENT};
        cascade_out_t out = {.id_ref = -sign, .iq_ref = sign};
        prepare(&loop, &p, 0.0f, 12.0f);
        loop.pid_id.integral = loop.pid_iq.integral = sign * 10.0f;
        cur_loop_run(&loop, &ref, &out);
        assert_voltage_limit(&loop, 12.0f);
        assert(fabsf(loop.pid_id.integral - sign * 9.95f) < 0.0001f);
        assert(loop.pid_iq.integral == sign * 10.0f);
        assert(fabsf(loop.diag_ud_pi - sign * 9.45f) < 0.0001f);
        assert(fabsf(loop.diag_uq_pi - sign * 10.5f) < 0.0001f);
    }
    puts("PASS each saturated axis independently holds outward or allows inward integral");
}

static void hold_preserves_pid_dynamics(void)
{
    pid_param_t p = {.kp = 2.0f, .ki = 3.0f, .kd = 4.0f,
        .output_limit = 1000.0f, .integral_limit = 1000.0f,
        .output_filter_alpha = 0.25f,
        .flags = PID_FLAG_ANTI_WINDUP | PID_FLAG_OUTPUT_FILTER |
                 PID_FLAG_DIFFERENTIAL_ON_MEASUREMENT};
    pid_state_t state = {.integral = 5.0f, .prev_error = 0.1f,
        .prev_output = 0.7f, .prev_actual = 0.3f};
    float output = pid_core_calculate_with_ff_conditional(&state, &p,
        0.5f, 0.4f, 1.0f, 0.01f, false);
    assert(state.integral == 5.0f);
    assert(fabsf(output + 7.925f) < 0.0001f);
    assert(state.prev_actual == 0.4f && state.prev_output == output);

    /* In the full current path, restoring the pre-step state must keep the
     * incremental/filter history from advancing twice during a saturated step. */
    motor_param_t motor_p = params();
    cur_loop_t loop;
    motor_ref_t ref = {.ctrl_type = REF_CTRL_CURRENT};
    cascade_out_t out = {.iq_ref = 1.0f};
    prepare(&loop, &motor_p, 0.0f, 12.0f);
    pid_param_t *q = &s_motor_pid_profiles[MOTOR_PID_PROFILE_CURRENT_Q].param;
    q->flags |= PID_FLAG_OUTPUT_FILTER | PID_FLAG_INCREMENTAL;
    q->output_filter_alpha = 0.5f;
    loop.pid_iq.integral = 10.0f;
    loop.pid_iq.prev_output = 6.0f;
    cur_loop_run(&loop, &ref, &out);
    assert(loop.pid_iq.integral == 10.0f);
    assert(fabsf(loop.diag_uq_pi - 11.25f) < 0.0001f);
    assert(fabsf(loop.pid_iq.prev_output - 11.25f) < 0.0001f);
    assert_voltage_limit(&loop, 12.0f);
    puts("PASS integral hold retains I/P/D/feedforward, filter and incremental history");
}

static void saturation_option_and_invalid_bus(void)
{
    motor_param_t p = params();
    cur_loop_t loop;
    motor_ref_t ref = {.ctrl_type = REF_CTRL_CURRENT};
    cascade_out_t out = {.iq_ref = 20.0f};
    prepare(&loop, &p, 0.0f, 12.0f);
    s_motor_pid_profiles[MOTOR_PID_PROFILE_CURRENT_Q].param.flags = PID_FLAG_NONE;
    for (unsigned tick = 0u; tick < 100u; ++tick)
    {
        cur_loop_run(&loop, &ref, &out);
        assert_voltage_limit(&loop, 12.0f);
    }
    assert(loop.pid_iq.integral == p.current_loop.current_integral_limit);
    const float invalid_buses[] = {NAN, INFINITY, -INFINITY};
    for (unsigned i = 0u; i < 3u; ++i)
    {
        prepare(&loop, &p, 0.0f, invalid_buses[i]);
        cur_loop_run(&loop, &ref, &out);
        assert(ccr[0] == 0u && ccr[1] == 0u && ccr[2] == 0u);
        assert(loop.pid_iq.integral == 0.0f);
    }
    puts("PASS anti-windup flag respected; vector limit always active; invalid bus disables PWM");
}

static void finite_norm_overflow(void)
{
    motor_param_t p = params();
    cur_loop_t loop;
    motor_ref_t ref = {.ctrl_type = REF_CTRL_CURRENT};
    cascade_out_t out = {.id_ref = 1e20f, .iq_ref = -1e20f};
    prepare(&loop, &p, 0.0f, 12.0f);
    for (unsigned axis = MOTOR_PID_PROFILE_CURRENT_D; axis <= MOTOR_PID_PROFILE_CURRENT_Q; ++axis)
    {
        s_motor_pid_profiles[axis].param.output_limit = 1e22f;
        s_motor_pid_profiles[axis].param.ki = 0.0f;
    }
    cur_loop_run(&loop, &ref, &out);
    assert_voltage_limit(&loop, 12.0f);
    assert(loop.diag_ud > 4.0f && loop.diag_uq < -4.0f);
    assert(fabsf(loop.diag_ud + loop.diag_uq) < 0.0001f);
    puts("PASS finite voltage requests whose squared norm overflows retain a bounded direction");
}

static void saturation_release_rl(void)
{
    for (unsigned direction = 0u; direction < 2u; ++direction)
    {
        float sign = direction ? -1.0f : 1.0f;
        motor_param_t p = params();
        cur_loop_t loop;
        motor_ref_t ref = {.ctrl_type = REF_CTRL_CURRENT};
        cascade_out_t out = {.iq_ref = sign * 120.0f};
        p.motor_base.peak_current = 300.0f;
        prepare(&loop, &p, 0.0f, 12.0f);
        float decay = expf(-p.motor_base.r * loop.dt / p.motor_base.lq);
        float gain = (1.0f - decay) / p.motor_base.r;
        for (unsigned tick = 0u; tick < 2000u; ++tick)
        {
            float old_q = voltage_q;
            cur_loop_run(&loop, &ref, &out);
            actual_iq = decay * actual_iq + gain * old_q;
            assert_voltage_limit(&loop, 12.0f);
            assert(loop.protection_fault == 0u);
        }
        assert(fabsf(loop.pid_iq.integral) < 0.001f);
        assert(fabsf(actual_iq) > 80.0f && fabsf(actual_iq) < 95.0f);
        out.iq_ref = sign;
        for (unsigned tick = 0u; tick < 500u; ++tick)
        {
            float old_q = voltage_q;
            cur_loop_run(&loop, &ref, &out);
            actual_iq = decay * actual_iq + gain * old_q;
            assert_voltage_limit(&loop, 12.0f);
        }
        assert(fabsf(actual_iq - sign) < 0.03f);
        assert(fabsf(loop.pid_iq.integral) < 0.2f);
    }
    puts("PASS positive/negative unreachable RL references release to 1 A without stored windup");
}

int main(void)
{
    vector_saturation_holds_integral();
    compensated_voltage_saturation();
    each_axis_can_unwind();
    hold_preserves_pid_dynamics();
    saturation_option_and_invalid_bus();
    finite_norm_overflow();
    saturation_release_rl();
    return 0;
}
