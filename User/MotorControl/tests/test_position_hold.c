/* Production cascade/PID/friction/PLL; the mechanical plant is an averaged
 * sensitivity model, without real gearbox compliance, Flash cogging or PWM. */
#include "cascade_control.h"
#include "motor_loop_config.h"
#include "friction_comp.h"
#include "motion_param.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

#define PI 3.14159265358979323846
#define MAX_P2P_RAD (0.2 * PI / 180.0)
static float cogging_current;
float fault_mgr_get_derate(void) { return 1.0f; }
float cogging_comp_current(float angle, uint8_t enabled, float gain)
{ (void)angle; return enabled ? cogging_current * gain : 0.0f; }

static motor_param_t params(void)
{
    motor_param_t p = {0};
#include "position_hold_config.inc"
    p.motor_base.rated_voltage = 48.0f;
    p.position_loop.velocity_ff_gain = 1.0f;
    return p;
}

static motor_ref_t reference(void)
{
    motor_ref_t r = {.ctrl_type = REF_CTRL_POSITION,
        .pos_profile = MOTOR_PID_PROFILE_POSITION,
        .vel_profile = MOTOR_PID_PROFILE_VELOCITY};
    return r;
}

static void prepare(cascade_ctrl_t *c, motor_param_t *p)
{
    cogging_current = 0.0f;
    motor_pid_profile_init(p);
    cascade_control_init(c, p, 0.001f, 0.0005f);
}

static void holding_boundaries(void)
{
    assert(2.0 * MOTOR_LOOP_POS_DEADBAND_HYS_RAD < MAX_P2P_RAD);
    assert(MOTOR_LOOP_POS_DEADBAND_RAD < MOTOR_LOOP_POS_DEADBAND_HYS_RAD);
    const float ratios[] = {1.0f, 19.6f, 100.0f};
    for (unsigned g = 0; g < sizeof(ratios)/sizeof(ratios[0]); ++g) {
        motor_param_t p = params();
        cascade_ctrl_t c;
        cascade_fb_t fb = {0};
        motor_ref_t r = reference();
        prepare(&c, &p);
        cascade_control_run_position(&c, &r, &fb);
        for (int dir = -1; dir <= 1; dir += 2) {
            /* External command/feedback are joint radians; the PID sees motor radians. */
            float joint_error = (float)dir * 0.0008f / ratios[g];
            fb.pos = joint_error * ratios[g];
            cascade_control_run_position(&c, &r, &fb);
            assert(c.pos_in_deadband && c.vel_setpoint == 0.0f);
            fb.pos = (float)dir * 0.0012f;
            cascade_control_run_position(&c, &r, &fb);
            assert(!c.pos_in_deadband);
            assert(fabsf(c.vel_setpoint + p.position_loop.position_kp * fb.pos) < 1e-6f);
            fb.pos = (float)dir * 0.0008f;
            cascade_control_run_position(&c, &r, &fb);
            assert(!c.pos_in_deadband);
            fb.pos = (float)dir * 0.0002f;
            cascade_control_run_position(&c, &r, &fb);
            assert(c.pos_in_deadband && c.vel_setpoint == 0.0f);
        }
    }
    printf("PASS motor-side holding window %.6f deg p-p; ratio 1/19.6/100\n",
           2.0 * MOTOR_LOOP_POS_DEADBAND_HYS_RAD * 180.0 / PI);
}

static void static_position_brakes_motion(void)
{
    const float speeds[] = {-0.4f, -0.1f, -0.01f, 0.01f, 0.1f, 0.4f};
    for (unsigned k = 0; k < sizeof(speeds)/sizeof(speeds[0]); ++k) {
        for (unsigned outside = 0; outside <= 1; ++outside) {
            motor_param_t p = params();
            cascade_ctrl_t c;
            motor_ref_t r = reference();
            cascade_fb_t fb = {0};
            cascade_out_t out;
            prepare(&c, &p);
            cascade_control_run_position(&c, &r, &fb);
            fb.vel = speeds[k];
            fb.pos = outside ? copysignf(0.0012f, fb.vel) : 0.0f;
            cascade_control_run_position(&c, &r, &fb);
            cascade_control_run(&c, &r, &fb, &out);
            float error = c.vel_setpoint - fb.vel;
            float expected = (p.position_loop.speed_kp + p.position_loop.speed_ki * c.dt_vel) * error;
            assert(fabsf(out.iq_ref - expected) < 1e-6f);
            assert(out.iq_ref * fb.vel < 0.0f);
        }
    }
    puts("PASS static position applies braking for +/- velocity noise and boundary corrections");
}

static void holding_torque_and_trajectory(void)
{
    motor_param_t p = params();
    cascade_ctrl_t c;
    motor_ref_t r = reference();
    cascade_fb_t fb = {0};
    cascade_out_t out;
    for (int dir = -1; dir <= 1; dir += 2) {
        prepare(&c, &p);
        cascade_control_run_position(&c, &r, &fb);
        c.pid_vel.integral = (float)dir * 0.5f;
        cogging_current = 0.03f;
        p.position_loop.cogging_comp_enable = 1u;
        p.position_loop.cogging_comp_gain = 1.0f;
        for (unsigned tick = 0; tick < 60000; ++tick) {
            cascade_control_run_position(&c, &r, &fb);
            cascade_control_run(&c, &r, &fb, &out);
            assert(fabsf(c.pid_vel.integral - (float)dir * 0.5f) < 1e-6f);
            assert(fabsf(out.iq_ref - ((float)dir * 0.5f + 0.03f)) < 1e-6f);
        }
    }
    p.position_loop.cogging_comp_enable = 0u;
    for (unsigned turning = 0; turning <= 1; ++turning) {
        prepare(&c, &p);
        r.vel_ff = turning ? 0.0f : 0.3f;
        r.accel = turning ? -1.0f : 0.0f;
        fb.vel = 0.4f;
        cascade_control_run_position(&c, &r, &fb);
        assert(!c.pos_in_deadband);
        cascade_control_run(&c, &r, &fb, &out);
        float expected = (p.position_loop.speed_kp + p.position_loop.speed_ki * c.dt_vel) *
            (c.vel_setpoint - fb.vel) + friction_comp_current(p.motor_base.kt,
                p.position_loop.friction_coulomb, p.position_loop.friction_viscous, fb.vel);
        assert(fabsf(out.iq_ref - expected) < 1e-6f);
    }
    puts("PASS holding integral/cogging retained for 60 s; motion/reversal friction retained");
}

static double quantized(double angle)
{
    const double quantum = 2.0 * PI / 16384.0;
    return round(angle / quantum) * quantum;
}

static void model_sensitivity(void)
{
    const double inertias[] = {0.5, 1.0, 2.0, 4.0};
    const double frictions[] = {0.0, 0.5, 1.0, 2.0};
    const double loads[] = {-0.02, 0.0, 0.02};
    double worst_true = 0.0, worst_measured = 0.0, worst_error = 0.0;
    unsigned cases = 0;
    for (unsigned ji = 0; ji < 4; ++ji)
    for (unsigned fi = 0; fi < 4; ++fi)
    for (unsigned li = 0; li < 3; ++li) {
        motor_param_t p = params();
        cascade_ctrl_t c;
        motor_ref_t r = reference();
        motion_param_t motion;
        motion_param_config_t cfg = {.poles = 14, .update_freq_hz = 2000,
            .vel_method = VEL_METHOD_PLL};
        prepare(&c, &p);
        motion_param_init_cfg(&motion, &cfg);
        r.pos = p.gearbox_param.gear_ratio * 1.0f;
        double theta = r.pos + 0.008, velocity = 0.0, current = 0.0;
        double min_true = 1e30, max_true = -1e30, min_measured = 1e30, max_measured = -1e30;
        double maximum_error = 0.0;
        float command = 0.0f;
        /* Allow the load-reversal transient to settle before the 10 s holding
         * measurement; the high-friction smooth model has slow mechanical poles. */
        for (unsigned tick = 0; tick < 300000; ++tick) {
            const double dt = 0.0001;
            /* Deliberately use the config's coarser 14-bit quantum and +/-1-count
             * deterministic noise; this does not model real sensor noise spectra. */
            double noise = ((tick / 5) % 3 - 1.0) * (2.0 * PI / 16384.0);
            double measured = quantized(theta) + noise;
            if (tick % 5 == 0) {
                float deg = (float)fmod(measured * 180.0 / PI, 360.0);
                if (deg < 0.0f) deg += 360.0f;
                motion.update(&motion, MOTION_TYPE_ELE_VEL_RADIAN, deg);
            }
            cascade_fb_t fb = {.pos = (float)measured, .vel = motion.slide_rad_s};
            if (tick % 10 == 4) cascade_control_run_position(&c, &r, &fb);
            if (tick % 5 == 0) {
                cascade_out_t out;
                cascade_control_run(&c, &r, &fb, &out);
                command = out.iq_ref;
            }
            current += (1.0 - exp(-2.0 * PI * 1000.0 * dt)) * (command - current);
            double load = tick < 20000 ? loads[li] : -loads[li];
            double friction = frictions[fi] * p.position_loop.friction_coulomb * tanh(velocity / 0.05)
                + p.position_loop.friction_viscous * velocity;
            velocity += (p.motor_base.kt * current - friction - load) /
                (p.motor_base.inertia * inertias[ji]) * dt;
            theta += velocity * dt;
            if (tick >= 200000) {
                if (theta < min_true) min_true = theta;
                if (theta > max_true) max_true = theta;
                if (measured < min_measured) min_measured = measured;
                if (measured > max_measured) max_measured = measured;
                if (fabs(theta - r.pos) > maximum_error) maximum_error = fabs(theta - r.pos);
            }
        }
        double true_p2p = max_true - min_true, measured_p2p = max_measured - min_measured;
        if (true_p2p > worst_true) worst_true = true_p2p;
        if (measured_p2p > worst_measured) worst_measured = measured_p2p;
        if (maximum_error > worst_error) worst_error = maximum_error;
        if (true_p2p > MAX_P2P_RAD || measured_p2p > MAX_P2P_RAD) {
            printf("FAIL model Jx%.1f Tfx%.1f load=%+.3f true=%.6f measured=%.6f deg p-p\n",
                   inertias[ji], frictions[fi], loads[li], true_p2p * 180.0 / PI, measured_p2p * 180.0 / PI);
        }
        assert(true_p2p <= MAX_P2P_RAD && measured_p2p <= MAX_P2P_RAD);
        ++cases;
    }
    printf("PASS %u averaged-plant cases, 20-30 s window: worst true=%.6f, measured=%.6f deg p-p, max error=%.6f deg\n",
           cases, worst_true * 180.0 / PI, worst_measured * 180.0 / PI, worst_error * 180.0 / PI);
}

int main(void)
{
    setvbuf(stdout, NULL, _IONBF, 0);
    holding_boundaries();
    static_position_brakes_motion();
    holding_torque_and_trajectory();
    model_sensitivity();
    puts("PASS position-hold software regressions; hardware acceptance remains required");
    return 0;
}
