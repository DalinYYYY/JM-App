/* Host motor plant, linked to production FOC/calibrator/PID/Flash/cascade.
 * Numerical dynamics verify control paths and recovery; no hardware claims. */
#include "dev_motor.h"
#include "calib_mgr.h"
#include "calib_hw.h"
#include "calib_config.h"
#include "motor_info.h"
#include "motor_profile.h"
#include "fault_manager.h"
#include "cogging_comp.h"
#include "dev_flash.h"
#include "cascade_control.h"
#include "utils.h"
#include "motion_param.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <float.h>

extern const calib_level_ops_t calib_level5_ops;
static dev_motor_t motor;
static motor_param_t param;
static motor_info_t info;
static calib_io_t io = { &motor, &param, 0.0001f, 3u };
static unsigned step, progress, flash_writes, adc_reads, primask, ticks;
static calib_fail_reason_e fail_reason;
static calib_detail_e detail;
static unsigned char flash_page[COGGING_FLASH_PAGE_SIZE];
static int sample_nan, missing_bins, flash_fail, stuck, corrupt_write, pwm_off;
static int speed_ripple, speed_spike, speed_sustained, encoder_glitch;
static double theta, velocity, current_d, current_q, observed_velocity;
static double friction_current;
static motion_param_t plant_motion;
static int qh_plant;
static double peak_velocity;
static double plant_inertia_scale;
static int driven_overspeed;
static int high_harmonics;
static float load_amplitude;
static float encoder_counts;
static float velocity_ripple_hz, velocity_ripple_amplitude;
static const float tau = 6.283185307179586f;

uint32_t __get_PRIMASK(void) { return primask; }
void __disable_irq(void) { primask = 1u; }
void __set_PRIMASK(uint32_t mask) { primask = mask; }
u8 drv_flash_read(u32 addr, u64 *data, u32 size)
{
    unsigned offset = addr - COGGING_FLASH_START_ADDR;
    assert(addr >= COGGING_FLASH_START_ADDR && offset + size * 8u <= sizeof(flash_page));
    memcpy(data, flash_page + offset, size * 8u);
    return FLASH_ERR_OK;
}
u8 drv_flash_write(u32 addr, u64 *data, u16 size)
{
    assert(addr == COGGING_FLASH_START_ADDR && size * 8u == sizeof(flash_page));
    if (flash_fail) return 1;
    memcpy(flash_page, data, size * 8u);
    if (corrupt_write) flash_page[32] ^= 0x10u;
    flash_writes++;
    return FLASH_ERR_OK;
}
const calib_io_t *calib_mgr_get_io(void) { return &io; }
void calib_mgr_set_step(uint8_t value) { step = value; }
void calib_mgr_set_progress(uint8_t value)
{ if (value > 99u) value = 99u; if (value > progress) progress = value; }
void calib_mgr_set_progress_ratio(float completed, float total)
{ if (total > 0.0f) calib_mgr_set_progress((uint8_t)(100.0f * completed / total + 0.5f)); }
void calib_mgr_set_fail_reason(calib_fail_reason_e value) { fail_reason = value; }
void calib_mgr_set_detail(calib_detail_e value) { detail = value; }
void calib_mgr_mark_done(uint8_t level, uint8_t submode)
{ assert(level == CALIB_LEVEL5_NONLINEAR && submode == CALIB_L5_COGGING); }
motor_info_t *motor_info_storage_get(void) { return &info; }
float calib_cfg_l2_r_test_voltage_lo_v(void) { return 0.1f; }
float calib_cfg_l2_r_test_voltage_v(void) { return 0.2f; }
uint32_t calib_cfg_l2_r_test_ticks(void) { return 1u; }
uint32_t calib_cfg_l2_r_sample_count(void) { return 1u; }
float calib_cfg_r_min_ohm(void) { return 0.01f; }
float calib_cfg_r_max_ohm(void) { return 100.0f; }
int motor_info_calib_submit_r(float value) { (void)value; return 0; }
int motor_info_calib_submit_deadtime_comp(float value, uint32_t enable)
{ (void)value; (void)enable; return 0; }
float fault_mgr_get_derate(void) { return 1.0f; }
fault_cfg_t *fault_mgr_get_cfg(void) { static fault_cfg_t cfg; return &cfg; }
void fault_mgr_set_enable_mask(const uint64_t mask[3]) { (void)mask; }
float friction_comp_current(float kt, float coulomb, float viscous, float vel)
{ (void)kt; (void)coulomb; (void)viscous; (void)vel; return 0.0f; }

static float reference_current(float angle)
{ return load_amplitude * (0.025f * sinf(12.0f * angle) + 0.012f * cosf(24.0f * angle) +
    (high_harmonics ? 0.040f * sinf(84.0f * angle) + 0.020f * cosf(168.0f * angle) : 0.0f)); }
static float rotor_angle(void) { return motor.motor_param.ele_radian; }
static void adc_update(struct host_phase *p) { (void)p; adc_reads++; }
static void encoder_update(struct host_encoder *p) { (void)p; }
static float raw_angle(struct host_encoder *p) { return p->mechanical_angle; }
static void set_pwm(struct host_bridge *p, unsigned a, unsigned b, unsigned c)
{ p->ccr[0] = a; p->ccr[1] = b; p->ccr[2] = c; pwm_off = (a == 0 && b == 0 && c == 0); }
static focCurrent_t phase_currents(void)
{
    float angle = rotor_angle();
    float id = (float)current_d, iq = sample_nan ? NAN : (float)current_q;
    float alpha = id * cosf(angle) - iq * sinf(angle);
    float beta = id * sinf(angle) + iq * cosf(angle);
    focCurrent_t result = {alpha, -0.5f * alpha + 0.86602540378f * beta,
                                 -0.5f * alpha - 0.86602540378f * beta};
    return result;
}
static void init_fixture(unsigned method)
{
    memset(&motor, 0, sizeof(motor));
    memset(&param, 0, sizeof(param));
    motor_info_init(&info);
    param.motor_base.r = 1.0f;
    param.motor_base.ld = param.motor_base.lq = 0.001f;
    param.motor_base.kt = 0.05f;
    param.motor_base.flux = param.motor_base.kt / (1.5f * 14.0f);
    param.motor_base.inertia = 0.00005f;
    param.motor_base.pole_pairs = 14u;
    param.motor_base.peak_current = 3.0f;
    param.motor_base.max_speed = 50.0f;
    param.motor_base.rated_voltage = 24.0f;
    param.current_loop.current_kp_d = param.current_loop.current_kp_q = 3.0f;
    param.current_loop.current_ki_d = param.current_loop.current_ki_q = 3000.0f;
    param.current_loop.current_integral_limit = 5.0f;
    param.position_loop.speed_kp = 0.08f;
    param.position_loop.speed_ki = 1.0f;
    param.position_loop.speed_integral_limit = 1.0f;
    param.position_loop.position_kp = 10.0f;
    param.position_loop.position_integral_limit = 1.0f;
    param.position_loop.cogging_comp_enable = 0u;
    param.position_loop.cogging_comp_gain = -0.5f;
    param.current_loop.deadtime_comp_enable = 1u;
    info.blocks.motor_calib.current_lim = 3.0f;
    motor.phase_current.update = adc_update;
    motor.encoder.update = encoder_update;
    motor.encoder.get_raw_deg = raw_angle;
    motor.half_bridge.autoreload = (unsigned)PWM_PERIOD;
    motor.half_bridge.set_3pwm = set_pwm;
    motor.ele_radian_callback = rotor_angle;
    foc_init(&motor.foc, phase_currents, rotor_angle);
    motor_pid_profile_init(&param);
    io.method = (uint8_t)method;
    step = progress = ticks = 0u; fail_reason = CALIB_FAIL_NONE; detail = CALIB_DETAIL_NONE;
    theta = 0.37; velocity = current_d = current_q = observed_velocity = 0.0;
    friction_current = 0.03;
    sample_nan = missing_bins = flash_fail = stuck = corrupt_write = speed_ripple = speed_spike = speed_sustained = encoder_glitch = 0; pwm_off = 1;
    cogging_comp_clear_write_state();
    qh_plant = 0; peak_velocity = 0.0; plant_inertia_scale = 1.0; driven_overspeed = high_harmonics = 0;
    load_amplitude = 1.0f;
    encoder_counts = 2097152.0f;
    velocity_ripple_hz = velocity_ripple_amplitude = 0.0f;
}
static void init_qh_fixture(void)
{
    init_fixture(CALIB_COG_POSITION_CRAWL);
    qh_plant = 1;
    param.motor_base.r = 0.085f;
    param.motor_base.ld = 0.000165f; param.motor_base.lq = 0.000175f;
    param.motor_base.kt = 0.106f; param.motor_base.flux = 0.006012f;
    param.motor_base.inertia = 0.00126f;
    param.current_loop.current_kp_d = tau * 500.0f * param.motor_base.ld;
    param.current_loop.current_kp_q = tau * 500.0f * param.motor_base.lq;
    param.current_loop.current_ki_d = param.current_loop.current_ki_q = tau * 500.0f * param.motor_base.r;
    /* Same 30 Hz velocity / 5 Hz position estimates as the boot autotuner. */
    param.position_loop.speed_kp = param.motor_base.inertia * tau * 30.0f / param.motor_base.kt;
    param.position_loop.speed_ki = param.position_loop.speed_kp * tau * 30.0f / 4.0f;
    param.position_loop.position_kp = tau * 5.0f;
    motor_pid_profile_init(&param);
    motion_param_init(&plant_motion, 14u, 10u, NULL);
    plant_motion.set_update_freq(&plant_motion, 2000u);
    plant_motion.set_vel_method(&plant_motion, VEL_METHOD_PLL);
}
static void init_user_fixture(void)
{
    init_qh_fixture();
    /* QH8919_V1.14_20261012.json supplied by the user. */
    param.motor_base.r = 0.0765728f;
    param.motor_base.ld = param.motor_base.lq = 7.09615e-5f;
    param.motor_base.flux = 0.00416236f;
    param.motor_base.kt = 0.096f;
    param.motor_base.inertia = 0.000190845f;
    param.current_loop.current_kp_d = param.current_loop.current_kp_q = 0.5f;
    param.current_loop.current_ki_d = param.current_loop.current_ki_q = 500.0f;
    param.position_loop.speed_kp = 0.2f;
    param.position_loop.speed_ki = 6.0f;
    param.position_loop.position_kp = 10.0f;
    motor_pid_profile_init(&param);
}
static void update_feedback(void)
{
    double angle = fmod(theta, (double)tau);
    if (angle < 0.0) angle += tau;
    double enc = angle;
    if (missing_bins) {
        unsigned bin = (unsigned)(enc * (double)COGGING_TABLE_N / tau);
        enc = (double)(bin & ~1u) * tau / (double)COGGING_TABLE_N;
    }
    motor.encoder.mechanical_angle = (float)(enc * 360.0 / tau);
    /* One impossible single-frame position jump models a transient encoder
     * read glitch.  The calibrator must reject it before the position loop
     * turns the error into a current impulse. */
    if (encoder_glitch && ticks == 45000u)
        motor.encoder.mechanical_angle = (float)fmod(enc + 2.8, tau) * 360.0f / tau;
    motor.motor_param.ele_radian = (float)fmod(angle * 14.0, (double)tau);
    /* First-order observer lag, 30Hz; control does not get ideal velocity. */
    double previous_observed = observed_velocity;
    observed_velocity += (1.0 - exp(-tau * 30.0 * io.dt)) * (velocity - observed_velocity);
    motor.motor_param.slide_rad_s = (float)observed_velocity;
    motor.motor_param.acceleration = (float)((observed_velocity - previous_observed) / io.dt);
    if (qh_plant) {
        /* Production scheduling: PLL advances once every five current ticks,
         * using the quantized 21-bit MT6835 angle instead of ideal velocity. */
        float quantized_deg = roundf(motor.encoder.mechanical_angle * (encoder_counts / 360.0f)) * (360.0f / encoder_counts);
        motor.encoder.mechanical_angle = quantized_deg;
        if (ticks % 5u == 0u)
            plant_motion.update(&plant_motion, MOTION_TYPE_ELE_VEL_RADIAN, quantized_deg);
        motor.motor_param.slide_rad_s = plant_motion.slide_rad_s;
        motor.motor_param.acceleration = plant_motion.acceleration;
    }
    /* V1 captures can show short speed spikes although the mechanical travel is
     * still smooth.  The velocity calibration gate must tolerate this noise. */
    if (speed_ripple && (io.method == CALIB_COG_POSITION_CRAWL || io.method == CALIB_COG_VELOCITY)) {
        float ripple = io.method == CALIB_COG_VELOCITY ? 0.42f : 0.18f;
        motor.motor_param.slide_rad_s += ripple * sinf((float)ticks * 0.04f);
    }
    if (speed_spike && io.method == CALIB_COG_POSITION_CRAWL && (ticks % 1000u) == 0u)
        motor.motor_param.slide_rad_s += 2.5f;
    if (speed_sustained && (io.method == CALIB_COG_POSITION_CRAWL || io.method == CALIB_COG_VELOCITY))
        motor.motor_param.slide_rad_s += 5.0f;
    if (io.method == CALIB_COG_VELOCITY && velocity_ripple_amplitude > 0.0f) {
        float phase = tau * velocity_ripple_hz * ticks * io.dt;
        motor.motor_param.slide_rad_s += velocity_ripple_amplitude * sinf(phase);
        motor.motor_param.acceleration += velocity_ripple_amplitude * tau * velocity_ripple_hz * cosf(phase);
    }
}
static void advance_plant(void)
{
    double ud = pwm_off ? 0.0 : motor.foc.u_dq.d;
    double uq = pwm_off ? 0.0 : motor.foc.u_dq.q;
    double we = 14.0 * velocity;
    double di_d = (ud - param.motor_base.r * current_d + we * param.motor_base.lq * current_q) / param.motor_base.ld;
    double di_q = (uq - param.motor_base.r * current_q - we * (param.motor_base.ld * current_d + param.motor_base.flux)) / param.motor_base.lq;
    current_d += di_d * io.dt;
    current_q += di_q * io.dt;
    double torque = param.motor_base.kt * (current_q - reference_current((float)theta)) - 0.0001 * velocity;
    double friction = param.motor_base.kt * friction_current;
    if (stuck || (fabs(velocity) < 0.0002 && fabs(torque) < friction)) velocity = 0.0;
    else {
        double direction = fabs(velocity) < 0.0002 ? (torque > 0.0 ? 1.0 : -1.0) : (velocity > 0.0 ? 1.0 : -1.0);
        double next = velocity + (torque - direction * friction) / (param.motor_base.inertia * plant_inertia_scale) * io.dt;
        if (next * velocity < 0.0 && fabs(torque) < friction) next = 0.0;
        velocity = next;
    }
    if (driven_overspeed && ticks >= 2000u) velocity = 6.0;
    theta += velocity * io.dt;
    if (fabs(velocity) > peak_velocity) peak_velocity = fabs(velocity);
}
static calib_state_e run_scan(void)
{
    motor_pid_profile_t saved[MOTOR_PID_PROFILE_MAX];
    memcpy(saved, s_motor_pid_profiles, sizeof(saved));
    assert(calib_level5_ops.start(CALIB_L5_COGGING, &param, io.dt));
    calib_state_e state = CALIB_STATE_RUNNING;
    for (ticks = 0u; ticks < 9000000u && state == CALIB_STATE_RUNNING; ticks++) {
        update_feedback();
        state = calib_level5_ops.poll();
        advance_plant();
    }
    if (state != CALIB_STATE_DONE)
        printf("method=%u state=%u fail=%u detail=%u step=%u t=%.3f v=%.4f iq=%.4f progress=%u\n",
               io.method, state, fail_reason, detail, step, ticks * io.dt, (float)velocity, (float)current_q, progress);
    assert(state != CALIB_STATE_RUNNING);
    assert(motor.ele_radian_callback == rotor_angle && motor.foc.ele_radian_callback == rotor_angle);
    assert(param.current_loop.deadtime_comp_enable == 1u && pwm_off);
    assert(memcmp(saved, s_motor_pid_profiles, sizeof(saved)) == 0);
    return state;
}
static float table_error(void)
{
    float err = 0.0f;
    for (unsigned i = 0u; i < COGGING_TABLE_N; i++) {
        float angle = ((float)i + 0.5f) * tau / (float)COGGING_TABLE_N;
        float d = cogging_comp_current(angle, 1u, 1.0f) - reference_current(angle);
        err += d * d;
    }
    return sqrtf(err / (float)COGGING_TABLE_N);
}
static void check_cascade(void)
{
    motor_ref_t ref = {0}; ref.ctrl_type = REF_CTRL_VELOCITY;
    ref.vel = 1.0f; ref.vel_profile = MOTOR_PID_PROFILE_TEST;
    cascade_fb_t fb = {0}; fb.vel = 1.0f; fb.mech_single_rad = 0.125f;
    cascade_ctrl_t ctrl; cascade_out_t out;
    float expected = cogging_comp_current(fb.mech_single_rad, 1u, 1.0f);
    for (unsigned scenario = 0u; scenario < 3u; scenario++) {
        info.blocks.advanced.cogging_comp_enable = scenario < 2u ? 1u : 0u;
        info.blocks.advanced.cogging_comp_gain = scenario == 0u ? 1.0f : -1.0f;
        motor_profile_sync_control_to_param(&param, &info);
        cascade_control_init(&ctrl, &param, 0.001f, 0.0005f);
        cascade_control_run(&ctrl, &ref, &fb, &out);
        float want = scenario == 0u ? expected : scenario == 1u ? -expected : 0.0f;
        assert(fabsf(out.iq_ref - want) < 0.000001f);
    }
}
#include "test_cogging_review_protocol.inc"
static float run_compensation_benchmark(int enable, float speed_goal, double inertia_scale, float amplitude, int user_config)
{
    if (user_config) init_user_fixture();
    else init_qh_fixture();
    high_harmonics = !user_config;
    load_amplitude = amplitude;
    plant_inertia_scale = inertia_scale;
    if (!user_config) {
        param.position_loop.speed_kp = param.motor_base.inertia * tau * 15.0f / param.motor_base.kt;
        param.position_loop.speed_ki = param.position_loop.speed_kp * tau * 15.0f / 4.0f;
    }
    param.position_loop.cogging_comp_enable = (uint8_t)enable;
    param.position_loop.cogging_comp_gain = 1.0f;
    motor_pid_profile_init(&param);
    cascade_ctrl_t ctrl; cascade_out_t out = {0};
    cascade_control_init(&ctrl, &param, 0.001f, 0.0005f);
    pid_state_t current_ps[2] = {{0}};
    motor_ref_t ref = {0}; ref.ctrl_type = REF_CTRL_VELOCITY;
    ref.vel_profile = MOTOR_PID_PROFILE_VELOCITY;
    calib_hw_session_t session = {0}; session.motor = &motor;
    double sum_sq = 0.0; unsigned count = 0;
    for (ticks = 0u; ticks < 350000u; ticks++) {
        update_feedback();
        motor.foc.clarke(&motor.foc); motor.foc.park(&motor.foc);
        if (ticks % 5u == 0u) {
            ref.vel = copysignf(fminf(fabsf(speed_goal), ticks * io.dt * 2.0f), speed_goal);
            cascade_fb_t fb = {0}; fb.vel = motor.motor_param.slide_rad_s;
            fb.iq = motor.foc.i_dq.q;
            fb.mech_single_rad = motor.encoder.mechanical_angle * tau / 360.0f;
            cascade_control_run(&ctrl, &ref, &fb, &out);
        }
        float ud = pid_core_calculate(&current_ps[0], motor_pid_profile_get(MOTOR_PID_PROFILE_CURRENT_D),
            0.0f, motor.foc.i_dq.d, io.dt);
        float uq = pid_core_calculate(&current_ps[1], motor_pid_profile_get(MOTOR_PID_PROFILE_CURRENT_Q),
            out.iq_ref, motor.foc.i_dq.q, io.dt);
        calib_hw_apply_voltage(&session, ud, uq, rotor_angle());
        advance_plant();
        if (ticks >= 50000u) { double err = velocity - speed_goal; sum_sq += err * err; count++; }
    }
    return (float)sqrt(sum_sq / count);
}
static void test_quality(void)
{
    for (unsigned scenario = 0u; scenario < 3u; scenario++) {
        double inertia_scale = scenario == 0u ? 1.0 : scenario == 1u ? 0.5 : 2.0;
        init_qh_fixture(); io.method = CALIB_COG_VELOCITY; high_harmonics = 1;
        plant_inertia_scale = inertia_scale;
        assert(run_scan() == CALIB_STATE_DONE);
        assert(cogging_comp_flush() && cogging_comp_reload());
        float err = table_error();
        printf("QUALITY velocity Jscale=%.1f time=%.2f peak=%.3f table error=%.3f mA\n", inertia_scale, ticks * io.dt, peak_velocity, err * 1000.0f);
        assert(err < 0.020f);
        for (int dir = -1; dir <= 1; dir += 2) {
            float before = run_compensation_benchmark(0, (float)dir, inertia_scale, 1.0f, 0);
            float after = run_compensation_benchmark(1, (float)dir, inertia_scale, 1.0f, 0);
            printf("QUALITY runtime dir=%d speed RMS before=%.6f after=%.6f rad/s ratio=%.3f\n", dir, before, after, after / before);
            assert(after < before * 0.8f);
        }
    }
    init_qh_fixture();
    param.current_loop.current_kp_d = param.current_loop.current_kp_q = 5.5f;
    param.current_loop.current_ki_d = param.current_loop.current_ki_q = 1500.0f;
    motor_pid_profile_init(&param);
    assert(run_scan() == CALIB_STATE_DONE);
    printf("PASS crawl isolates mismatched runtime current PID: peak=%.3f\n", peak_velocity);
}
static void test_qh_pll(void)
{
    for (unsigned scenario = 0u; scenario < 3u; scenario++) {
        init_qh_fixture();
        plant_inertia_scale = scenario == 0u ? 1.0 : scenario == 1u ? 0.5 : 2.0;
        assert(run_scan() == CALIB_STATE_DONE);
        assert(cogging_comp_flush() == 1u && cogging_comp_reload() == 1u);
        float err = table_error();
        printf("PASS QH8919 production PLL: Jscale=%.1f peak=%.4f rad/s table error=%.3f mA\n",
            plant_inertia_scale, peak_velocity, err * 1000.0f);
        assert(peak_velocity < 1.0 && err < 0.008f);
    }
    init_qh_fixture(); driven_overspeed = 1;
    assert(run_scan() == CALIB_STATE_FAILED && fail_reason == CALIB_FAIL_OVER_SPEED);
    assert(detail == CALIB_DETAIL_COG_SPEED_LIMIT && ticks * io.dt < 0.4f);
    assert(cogging_comp_get_write_state() == 0u && !param.position_loop.cogging_comp_enable);
    puts("PASS QH8919 actual mechanical overspeed stops during startup and preserves compensation settings");
    init_qh_fixture(); param.motor_base.inertia = NAN;
    assert(run_scan() == CALIB_STATE_FAILED && detail == CALIB_DETAIL_COG_PARAM_INVALID);
}
static void test_crawl_profiles(void)
{
    const float gains[][2] = {{0.02f, 3.0f}, {0.001f, 1000.0f}, {8.0f, 0.01f}};
    for (unsigned i = 0u; i < 3u; ++i) {
        init_qh_fixture();
        param.position_loop.speed_kp = gains[i][0];
        param.position_loop.speed_ki = gains[i][1];
        motor_pid_profile_init(&param);
        assert(run_scan() == CALIB_STATE_DONE);
        assert(peak_velocity < 0.6);
        printf("PASS crawl independent of runtime Kp=%.3f Ki=%.3f: peak=%.4f rad/s\n",
            gains[i][0], gains[i][1], peak_velocity);
    }
    /* A smaller motor with correct identity must not inherit the heavier
     * motor's old runtime gains. Production profiles are intentionally stale. */
    init_qh_fixture(); param.motor_base.inertia *= 0.1f;
    calib_state_e small_state = run_scan();
    assert(small_state == CALIB_STATE_DONE && peak_velocity < 0.6);
    printf("PASS crawl smaller actual/configured J with stale runtime profiles: peak=%.4f\n", peak_velocity);
}
static void test_user_crawl(void)
{
    for (unsigned scenario = 0u; scenario < 4u; ++scenario) {
        init_user_fixture();
        load_amplitude = scenario == 0u ? 1.0f : scenario == 2u ? 8.0f : 4.0f;
        if (scenario == 3u) encoder_counts = 16384.0f;
        theta = 0.49;
        assert(run_scan() == CALIB_STATE_DONE);
        assert(peak_velocity < 0.8);
        assert(cogging_comp_flush() && cogging_comp_reload());
        printf("USER crawl cog amplitude=%.1f encoder=%.0f peak=%.4f table error=%.3f mA\n",
            load_amplitude, encoder_counts, peak_velocity, table_error() * 1000.0f);
        assert(table_error() < 0.020f);
        if (scenario == 1u) {
            for (int dir = -1; dir <= 1; dir += 2) {
                float before = run_compensation_benchmark(0, (float)dir, 1.0, 4.0f, 1);
                float after = run_compensation_benchmark(1, (float)dir, 1.0, 4.0f, 1);
                printf("USER runtime dir=%d RMS before=%.6f after=%.6f ratio=%.3f\n", dir, before, after, after / before);
                assert(after < before * 0.8f);
            }
        }
    }
    /* Uniform scan remains a separately measured reference with the same
     * electrical identity and known load, not an assumed hardware result. */
    init_user_fixture(); io.method = CALIB_COG_VELOCITY; load_amplitude = 4.0f; theta = 0.49;
    assert(run_scan() == CALIB_STATE_DONE);
    assert(cogging_comp_flush() && cogging_comp_reload());
    printf("USER velocity reference peak=%.4f table error=%.3f mA\n", peak_velocity, table_error() * 1000.0f);
    for (int dir = -1; dir <= 1; dir += 2) {
        float before = run_compensation_benchmark(0, (float)dir, 1.0, 4.0f, 1);
        float after = run_compensation_benchmark(1, (float)dir, 1.0, 4.0f, 1);
        printf("USER velocity table runtime dir=%d RMS before=%.6f after=%.6f\n", dir, before, after);
        assert(after < before * 0.8f);
    }
}
static void test_velocity_settle(void)
{
    for (unsigned scenario = 0u; scenario < 9u; ++scenario) {
        init_user_fixture(); io.method = CALIB_COG_VELOCITY;
        load_amplitude = 4.0f; theta = 0.49;
        velocity_ripple_amplitude = 0.3f + 0.2f * (scenario % 3u);
        velocity_ripple_hz = scenario / 3u == 0u ? 5.0f : scenario / 3u == 1u ? 10.0f : 20.0f;
        assert(run_scan() == CALIB_STATE_DONE);
        assert(ticks * io.dt < 95.0f && peak_velocity < 1.0);
        assert(cogging_comp_flush() == 1u && cogging_comp_reload() == 1u);
        float err = table_error();
        printf("PASS velocity settle: PLL ripple=%.1f rad/s at %.0f Hz, time=%.2f s peak=%.3f table error=%.3f mA\n",
               velocity_ripple_amplitude, velocity_ripple_hz, ticks * io.dt, peak_velocity, err * 1000.0f);
        assert(err < 0.020f);
    }
    init_user_fixture(); io.method = CALIB_COG_VELOCITY;
    encoder_counts = 16384.0f; load_amplitude = 4.0f; theta = 0.49;
    assert(run_scan() == CALIB_STATE_DONE && peak_velocity < 1.0);
    assert(cogging_comp_flush() == 1u && cogging_comp_reload() == 1u && table_error() < 0.020f);
    puts("PASS velocity local feedback with 14-bit encoder quantization");

    init_user_fixture(); io.method = CALIB_COG_VELOCITY; speed_sustained = 1;
    assert(run_scan() == CALIB_STATE_FAILED && fail_reason == CALIB_FAIL_OVER_SPEED);
    assert(detail == CALIB_DETAIL_COG_SPEED_LIMIT && ticks * io.dt < 0.02f);
    assert(peak_velocity < 0.1); /* A bad PLL initial value must not drive an impulse. */
    assert(cogging_comp_get_write_state() == 0u);
    puts("PASS raw PLL sustained overspeed still stops velocity calibration within 10 ms");

    init_user_fixture(); io.method = CALIB_COG_VELOCITY; driven_overspeed = 1;
    assert(run_scan() == CALIB_STATE_FAILED && fail_reason == CALIB_FAIL_OVER_SPEED);
    assert(detail == CALIB_DETAIL_COG_SPEED_LIMIT && ticks * io.dt < 0.4f);
    assert(cogging_comp_get_write_state() == 0u);
    puts("PASS actual mechanical overspeed still stops velocity calibration during startup");

    init_user_fixture(); io.method = CALIB_COG_VELOCITY; stuck = 1;
    assert(run_scan() == CALIB_STATE_FAILED && fail_reason == CALIB_FAIL_MOTOR_STUCK);
    assert(cogging_comp_get_write_state() == 0u && ticks * io.dt < 1.5f);
    puts("PASS velocity calibration still rejects a stalled rotor without queuing a table");
}
int main(int argc, char **argv)
{
    setvbuf(stdout, NULL, _IONBF, 0);
    if (argc > 1 && strcmp(argv[1], "--settle") == 0) {
        test_velocity_settle();
        return 0;
    }
    if (argc > 1 && strcmp(argv[1], "--user") == 0) {
        test_user_crawl();
        return 0;
    }
    if (argc > 1 && strcmp(argv[1], "--crawl") == 0) {
        test_crawl_profiles();
        return 0;
    }
    if (argc > 1 && strcmp(argv[1], "--quality") == 0) {
        test_quality();
        return 0;
    }
    if (argc > 1 && strcmp(argv[1], "--qh") == 0) {
        test_qh_pll();
        return 0;
    }
    memset(flash_page, 0xFF, sizeof(flash_page));
    assert(cogging_comp_reload() == 0u);
    /* An independently generated table at known bin centers isolates lookup phase. */
    int16_t table[COGGING_TABLE_N];
    for (unsigned i = 0u; i < COGGING_TABLE_N; i++)
        table[i] = (int16_t)roundf(1000.0f * reference_current(((float)i + 0.5f) * tau / COGGING_TABLE_N));
    assert(cogging_comp_flash_write(table) == 1u);
    assert(table_error() < 0.0004f);
    float zero = cogging_comp_current(0.0f, 1u, 1.0f);
    assert(fabsf(zero - cogging_comp_current(tau, 1u, 1.0f)) < 0.000002f);
    assert(fabsf(cogging_comp_current(-0.2f, 1u, 1.0f) - cogging_comp_current(tau - 0.2f, 1u, 1.0f)) < 0.000002f);
    assert(cogging_comp_current(NAN, 1u, 1.0f) == 0.0f);
    assert(isfinite(cogging_comp_current(FLT_MAX, 1u, 1.0f)));
    puts("PASS half-bin centers, zero/2pi seam, negative angles, nonfinite/large inputs");
    test_cogging_review_protocol();
    for (unsigned method = 1u; method <= 3u; method++) {
        init_fixture(method);
#if !CALIB_CFG_L5_COG_STATIC_ENABLE
        if (method == CALIB_COG_STATIC_POINT) {
            unsigned writes = flash_writes;
            assert(!calib_level5_ops.start(CALIB_L5_COGGING, &param, io.dt));
            assert(flash_writes == writes && !motor.foc.calib_raw_mode);
            assert(param.position_loop.cogging_comp_gain == -0.5f);
            puts("PASS static method rejected before hardware or compensation changes");
            continue;
        }
#endif
        assert(run_scan() == CALIB_STATE_DONE);
        assert(cogging_comp_get_write_state() == 1u);
        assert(cogging_comp_flush() == 1u && cogging_comp_reload() == 1u);
        cogging_comp_diag_t diag;
        cogging_comp_get_diagnostics(&diag, 1u, 1.0f);
        assert(diag.method == method && diag.rms_ma > 5u && diag.asym_ma > 15u);
        motor_info_t saved_info = info;
        param.position_loop.cogging_comp_enable = 1u;
        param.position_loop.cogging_comp_gain = 1.0f;
        motor_profile_sync_cogging_diagnostics(&param);
        assert(memcmp(&saved_info, &info, sizeof(info)) == 0);
        assert(param.cogging_diag.cogging_comp_mode == method &&
               param.cogging_diag.cogging_comp_rms_ma == diag.rms_ma &&
               param.cogging_diag.cogging_comp_crc32 == diag.crc32);
        assert((diag.status & 3u) == 3u && (diag.status >> 8) == method);
        float err = table_error();
        printf("PASS plant method=%u: time=%.2fs, table RMS=%umA, asym=%umA, query error=%.3fmA\n",
               method, ticks * io.dt, diag.rms_ma, diag.asym_ma, err * 1000.0f);
        assert(err < (method == 3u ? 0.008f : 0.0025f));
        check_cascade();
    }
    init_fixture(CALIB_COG_VELOCITY); speed_ripple = 1;
    assert(run_scan() == CALIB_STATE_DONE);
    assert(cogging_comp_flush() == 1u && cogging_comp_reload() == 1u);
    puts("PASS velocity method tolerates V1-like speed feedback spikes during settle");
    init_fixture(CALIB_COG_POSITION_CRAWL); speed_ripple = 1;
    assert(run_scan() == CALIB_STATE_DONE);
    assert(cogging_comp_flush() == 1u && cogging_comp_reload() == 1u);
    puts("PASS position crawl tolerates V1-like speed feedback spikes during settle");
    init_fixture(CALIB_COG_POSITION_CRAWL); speed_spike = 1; param.motor_base.max_speed = 2.0f;
    assert(run_scan() == CALIB_STATE_DONE);
    assert(cogging_comp_flush() == 1u && cogging_comp_reload() == 1u);
    puts("PASS position crawl debounces isolated speed spikes without adding PI feedback lag");
    init_fixture(CALIB_COG_POSITION_CRAWL); speed_sustained = 1; param.motor_base.max_speed = 2.0f;
    assert(run_scan() == CALIB_STATE_FAILED && fail_reason == CALIB_FAIL_OVER_SPEED);
    puts("PASS position crawl still rejects sustained PLL overspeed within 10 ms");
    init_fixture(CALIB_COG_POSITION_CRAWL); encoder_glitch = 1;
    assert(run_scan() == CALIB_STATE_DONE);
    assert(cogging_comp_flush() == 1u && cogging_comp_reload() == 1u);
    puts("PASS position crawl rejects a single impossible encoder angle jump");
    /* Opt-in review holds the active table/settings, and exports real signed bins. */
    cogging_comp_clear_write_state();
    cogging_result_info_t active, candidate, changed;
    cogging_comp_result_info(0u, &active);
    int16_t old_bins[100], new_bins[100];
    assert(cogging_comp_result_read(0u, active.token, 0u, 100u, old_bins));
    unsigned review_writes = flash_writes;
    init_fixture(3u);
    assert(cogging_comp_review_prepare(3u));
    assert(run_scan() == CALIB_STATE_DONE);
    assert(cogging_comp_get_write_state() == 4u && cogging_comp_review_pending());
    assert(param.position_loop.cogging_comp_gain == -0.5f && !param.position_loop.cogging_comp_enable);
    assert(!cogging_comp_flush() && flash_writes == review_writes);
    cogging_comp_result_info(1u, &candidate);
    assert(candidate.count == COGGING_TABLE_N && candidate.rms_ma > 5u && candidate.method == 3u);
    assert(candidate.token != active.token && (candidate.flags & 0x41u) == 0x41u);
    assert(cogging_comp_result_read(0u, active.token, 0u, 100u, new_bins));
    assert(memcmp(old_bins, new_bins, sizeof(old_bins)) == 0);
    assert(cogging_comp_result_read(1u, candidate.token, 0u, 100u, new_bins));
    assert(!cogging_comp_result_read(1u, active.token, 0u, 100u, new_bins));
    assert(!cogging_comp_result_read(1u, candidate.token, 1000u, 100u, new_bins));
    assert(!cogging_comp_review_prepare(2u) && !cogging_comp_review_commit(active.token));
    assert(cogging_comp_review_discard(candidate.token) && !cogging_comp_review_pending());
    assert(!cogging_comp_flush() && flash_writes == review_writes);
    cogging_comp_result_info(0u, &changed);
    assert(changed.token == active.token && changed.data_crc32 == active.data_crc32);
    assert(cogging_comp_review_prepare(2u));
    cogging_comp_request_write_ex(table, 2u, 12u);
    cogging_comp_result_info(1u, &changed);
    assert(changed.token != candidate.token && !cogging_comp_review_commit(candidate.token));
    assert(cogging_comp_review_commit(changed.token) && !cogging_comp_review_discard(changed.token));
    flash_fail = 1;
    assert(!cogging_comp_flush() && cogging_comp_review_write());
    cogging_comp_clear_write_state();
    assert(cogging_comp_get_write_state() == 4u && cogging_comp_review_pending());
    assert(cogging_comp_review_commit(changed.token));
    flash_fail = 0;
    assert(cogging_comp_flush());
    cogging_comp_clear_write_state();
    assert(!cogging_comp_review_pending());
    cogging_comp_result_info(0u, &active);
    assert(active.data_crc32 == changed.data_crc32 && active.method == 2u && active.asym_ma == 12u);
    puts("PASS reviewed readback, previous table preserved, discard, stale token, bounds, retry and verified commit");
#if CALIB_CFG_L5_COG_STATIC_ENABLE
    init_fixture(2u); friction_current = 0.0;
    assert(run_scan() == CALIB_STATE_DONE && cogging_comp_flush() == 1u);
    printf("PASS static without stiction: time=%.2fs, query error=%.3fmA\n", ticks * io.dt, table_error() * 1000.0f);
    assert(table_error() < 0.0025f);
#endif
    unsigned saved_writes = flash_writes;
    init_fixture(3u); sample_nan = 1;
    assert(run_scan() == CALIB_STATE_FAILED && fail_reason == CALIB_FAIL_SAMPLE_ABNORMAL);
    assert(cogging_comp_get_write_state() == 0u && flash_writes == saved_writes);
    init_fixture(3u); param.motor_base.inertia = NAN;
    assert(run_scan() == CALIB_STATE_FAILED && detail == CALIB_DETAIL_COG_PARAM_INVALID);
    assert(param.position_loop.cogging_comp_gain == -0.5f);
    init_fixture(3u); missing_bins = 1;
    assert(run_scan() == CALIB_STATE_FAILED && detail == CALIB_DETAIL_COG_BIN_MISSING);
    init_fixture(3u); stuck = 1;
    assert(run_scan() == CALIB_STATE_FAILED && fail_reason == CALIB_FAIL_MOTOR_STUCK);
#if CALIB_CFG_L5_COG_STATIC_ENABLE
    init_fixture(2u); stuck = 1;
    assert(run_scan() == CALIB_STATE_FAILED && detail == CALIB_DETAIL_COG_POINT_TIMEOUT);
#endif
    /* Abort restores callbacks/compensation and never submits a table. */
    for (unsigned method = 1; method <= 3; method++) {
#if !CALIB_CFG_L5_COG_STATIC_ENABLE
        if (method == CALIB_COG_STATIC_POINT) continue;
#endif
        init_fixture(method); update_feedback();
        assert(calib_level5_ops.start(1u, &param, io.dt));
        assert(calib_level5_ops.poll() == CALIB_STATE_RUNNING);
        assert(param.position_loop.cogging_comp_enable == 0u);
        calib_level5_ops.abort();
        assert(param.position_loop.cogging_comp_gain == -0.5f && param.current_loop.deadtime_comp_enable == 1u);
        assert(motor.ele_radian_callback == rotor_angle && !motor.foc.calib_raw_mode);
        assert(cogging_comp_get_write_state() == 0u);
    }
    puts("PASS invalid input, missing bins, stuck/point timeout, abort and PID restoration");
    float old = cogging_comp_current(0.125f, 1u, 1.0f);
    cogging_comp_diag_t before, after;
    cogging_comp_get_diagnostics(&before, 1u, 1.0f);
    memset(table, 0, sizeof(table));
    cogging_comp_request_write_ex(table, 2u, 1u);
    cogging_comp_get_diagnostics(&after, 1u, 1.0f);
    assert(after.method == before.method && (after.status & (1u << 5)));
    flash_fail = 1;
    assert(cogging_comp_flush() == 0u && cogging_comp_is_valid());
    cogging_comp_clear_write_state();
    cogging_comp_get_diagnostics(&after, 1u, 1.0f);
    assert((after.status & (1u << 2)) && after.method == before.method);
    assert(cogging_comp_current(0.125f, 1u, 1.0f) == old);
    /* Staging alone cannot clear an earlier active-table persistence failure. */
    assert(cogging_comp_review_prepare(2u));
    cogging_comp_request_write_ex(table, 2u, 1u);
    cogging_comp_result_info(0u, &active); cogging_comp_result_info(1u, &candidate);
    assert((active.flags & (1u << 2)) && !(candidate.flags & (1u << 2)));
    assert(cogging_comp_review_discard(candidate.token));
    cogging_comp_get_diagnostics(&after, 1u, 1.0f);
    assert(after.status & (1u << 2));
    flash_fail = 0; corrupt_write = 1;
    cogging_comp_request_write_ex(table, 1u, 0u);
    assert(cogging_comp_flush() == 0u && cogging_comp_is_valid());
    assert(cogging_comp_current(0.125f, 1u, 1.0f) == old);
    corrupt_write = 0;
    assert(cogging_comp_flash_write(table) == 1u);
    /* Metadata mutation is covered by CRC; old method=0 v2 still accepted. */
    flash_page[20] ^= 0x01u;
    assert(cogging_comp_reload() == 0u);
    cogging_comp_get_diagnostics(&after, 1u, 1.0f);
    assert(after.status & (1u << 4));
    assert(cogging_comp_flash_write(table) == 1u);
    flash_page[14] = 1u; /* version low byte, beyond 8B page flag */
    assert(cogging_comp_reload() == 0u);
    cogging_comp_get_diagnostics(&after, 1u, 1.0f);
    assert(after.status & (1u << 3));
    puts("PASS persistence, metadata CRC, old format rejection and write/readback failure preserves RAM");
    uint8_t raw[8] = {0}, type, len;
    for (unsigned pid = 186u; pid <= 190u; pid++) {
        assert(motor_info_dispatch_read(pid, &info, raw, &type, &len) != 0);
        assert(motor_info_dispatch_write(pid, &info, raw, 4u) != 0);
    }
    assert(sizeof(motor_info_t) == 1024u);
    assert(adc_reads > 0u && primask == 0u);
    puts("PASS diagnostics absent from config IDs, runtime refresh leaves config unchanged, 1024B layout preserved");
    test_qh_pll();
    test_quality();
    test_crawl_profiles();
    test_user_crawl();
    test_velocity_settle();
    return 0;
}
