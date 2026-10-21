/* Execute production manager/L2/L3/L7 with prescribed feedback, no motor plant.
 * Check progress against elapsed waits, accepted samples and scan travel. */
#include "calib_mgr.h"
#include "calib_config.h"
#include "calib_config_runtime.h"
#include "calib_ac_injection.h"
#include "motor_info_calib.h"
#include "dev_motor.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static dev_motor_t motor;
static motor_param_t param;
static calib_motor_ident_t ident = {1.0f, 0.001f, 0.001f, 0.01f, 14u, 3.0f, 200.0f, 0, 10000};
static float applied_ud, raw_angle, sample_current, sample_increment;
static float target_speed = 50.0f;
static int inductance_axis, flux_feedback;
static unsigned calibrated;
static const float tau = 6.283185307f;

static bool accept(uint8_t sub, motor_param_t *p, float dt)
{ (void)sub; (void)p; (void)dt; return true; }
static calib_state_e done(void) { return CALIB_STATE_DONE; }
const calib_level_ops_t calib_level1_ops = {accept, done, NULL};
const calib_level_ops_t calib_level4_ops = {accept, done, NULL};
const calib_level_ops_t calib_level5_ops = {accept, done, NULL};
const calib_level_ops_t calib_level6_ops = {accept, done, NULL};

const calib_motor_ident_t *calib_motor_ident_get(void) { return &ident; }
bool calib_is_low_r(void) { return ident.r < 0.5f; }
#define FLOAT_CFG(name, value) float name(void) { return value; }
#define COUNT_CFG(name, value) uint32_t name(void) { return value; }
FLOAT_CFG(calib_cfg_l2_r_test_voltage_lo_v, 1.0f)
FLOAT_CFG(calib_cfg_l2_r_test_voltage_v, 2.0f)
COUNT_CFG(calib_cfg_l2_r_test_ticks, 1000u)
COUNT_CFG(calib_cfg_l2_r_sample_count, CALIB_CFG_L2_R_SAMPLE_COUNT)
FLOAT_CFG(calib_cfg_l2_ld_test_voltage_v, 2.0f)
FLOAT_CFG(calib_cfg_l2_lq_test_voltage_v, 2.0f)
COUNT_CFG(calib_cfg_l2_ld_sample_count, CALIB_CFG_L2_LD_SAMPLE_COUNT)
COUNT_CFG(calib_cfg_l2_lq_sample_count, CALIB_CFG_L2_LQ_SAMPLE_COUNT)
FLOAT_CFG(calib_cfg_r_min_ohm, 0.001f)
FLOAT_CFG(calib_cfg_r_max_ohm, 100.0f)
FLOAT_CFG(calib_cfg_ld_min_h, 1.0e-9f)
FLOAT_CFG(calib_cfg_ld_max_h, 1.0f)
FLOAT_CFG(calib_cfg_lq_min_h, 1.0e-9f)
FLOAT_CFG(calib_cfg_lq_max_h, 1.0f)
FLOAT_CFG(calib_cfg_flux_min_wb, 1.0e-5f)
FLOAT_CFG(calib_cfg_flux_max_wb, 1.0f)
FLOAT_CFG(calib_cfg_l2_flux_target_speed_clamped_rad_s, target_speed)
FLOAT_CFG(calib_test_current_actual_a, 1.0f)
FLOAT_CFG(calib_deadtime_voltage_v, 0.0f)
COUNT_CFG(calib_cfg_l2_flux_sample_count, CALIB_CFG_L2_FLUX_SAMPLE_COUNT)
FLOAT_CFG(calib_cfg_l2_phase_seq_voltage_v, 1.0f)
FLOAT_CFG(calib_cfg_l2_pole_pairs_voltage_v, 1.0f)
COUNT_CFG(calib_cfg_l2_phase_seq_align_ticks, 10000u)
COUNT_CFG(calib_cfg_l2_pole_pairs_align_ticks, 10000u)
FLOAT_CFG(calib_cfg_l2_phase_seq_scan_target_rad, 2.0f * tau)
FLOAT_CFG(calib_cfg_l2_pole_pairs_target_rad, 21.0f * tau)
FLOAT_CFG(calib_cfg_l2_pole_pairs_dtheta_rad, 2.0f * tau / CALIB_TICKS_PER_SEC)
FLOAT_CFG(calib_cfg_l3_align_voltage_v, 1.0f)
FLOAT_CFG(calib_cfg_l3_dir_voltage_v, 1.0f)
COUNT_CFG(calib_cfg_l3_align_ticks, 20000u)
COUNT_CFG(calib_cfg_l3_dir_ticks, 10000u)
COUNT_CFG(calib_cfg_l3_sample_count, CALIB_CFG_L3_SAMPLE_COUNT)

#define SUBMIT(name, type) int name(type value) { (void)value; return 0; }
SUBMIT(motor_info_calib_submit_r, float)
SUBMIT(motor_info_calib_submit_ld, float)
SUBMIT(motor_info_calib_submit_lq, float)
SUBMIT(motor_info_calib_submit_flux, float)
SUBMIT(motor_info_calib_submit_direction, uint32_t)
SUBMIT(motor_info_calib_submit_pole_pairs, uint32_t)
SUBMIT(motor_info_calib_submit_enc_direction, int32_t)
int motor_info_calib_submit_enc_zero(float bias, float offset, int32_t dir)
{ (void)bias; (void)offset; (void)dir; return 0; }
int motor_info_calib_mark_calibrated(void) { calibrated++; return 0; }
motor_info_t *motor_info_storage_get(void) { return NULL; }

void calib_hw_enter(calib_hw_session_t *s, struct dev_motor *m) { s->motor = m; }
void calib_hw_exit(calib_hw_session_t *s) { s->motor = NULL; }
void calib_hw_apply_zero(struct dev_motor *m) { (void)m; }
void calib_hw_apply_voltage(calib_hw_session_t *s, float ud, float uq, float theta)
{
    (void)s; applied_ud = ud;
    if (uq != 0.0f) raw_angle += 0.001f;
    else raw_angle = fmodf(10.0f + theta * 360.0f / (tau * 14.0f), 360.0f);
}
float calib_hw_get_encoder_raw_deg(struct dev_motor *m) { (void)m; return raw_angle; }
float calib_hw_get_encoder_mech_angle(struct dev_motor *m) { (void)m; return raw_angle; }
bool calib_hw_get_voltage_dq(const struct dev_motor *m, float dt, float *ud, float *uq)
{
    (void)dt; *ud = 0.0f;
    *uq = ident.flux * m->motor_param.slide_rad_s * (float)ident.pole_pairs;
    return true;
}
void calib_ac_injection_init(calib_ac_injection_t *ctx, calib_hw_session_t *s)
{ memset(ctx, 0, sizeof(*ctx)); ctx->session = s; ctx->total_ticks = 1000u; }
void calib_ac_injection_poll(calib_ac_injection_t *ctx) { ctx->tick++; }
void calib_ac_injection_result(const calib_ac_injection_t *ctx, float *r, float *ld)
{ (void)ctx; *r = ident.r; *ld = ident.ld; }
static void set_dir(struct host_encoder *e, int8_t dir) { (void)e; (void)dir; }
static void set_offset(struct host_encoder *e, float offset) { (void)e; (void)offset; }
static void update(struct host_phase *p) { (void)p; }
static void park(struct foc *f) { (void)f; }
static void clarke(struct foc *f)
{
    if (inductance_axis) sample_current += sample_increment;
    f->i_dq.d = flux_feedback ? 0.0f : inductance_axis == 1 ? sample_current : applied_ud / ident.r;
    f->i_dq.q = inductance_axis == 2 ? sample_current : 0.0f;
}

static unsigned progress(void) { return calib_mgr_get_status().progress; }
static void poll_n(unsigned count)
{
    for (unsigned i = 0; i < count; i++) {
        unsigned before = progress();
        assert(calib_mgr_poll() == CALIB_STATE_RUNNING);
        assert(progress() >= before && progress() <= 99u);
    }
}
static void until_step(unsigned step, unsigned limit)
{
    while (calib_mgr_get_status().step != step && limit > 0u) { poll_n(1u); limit--; }
    assert(calib_mgr_get_status().step == step);
}
static void finish(unsigned limit)
{
    while (calib_mgr_get_status().state == CALIB_STATE_RUNNING && limit-- > 0u) {
        unsigned before = progress();
        calib_mgr_poll();
        assert(progress() >= before && progress() <= 100u);
    }
    assert(calib_mgr_get_status().state == CALIB_STATE_DONE && progress() == 100u);
}

int main(void)
{
    param.motor_base.inertia = 0.0001f; param.motor_base.kt = 0.1f;
    motor.encoder.set_dir = set_dir; motor.encoder.set_offset = set_offset;
    motor.phase_current.update = update; motor.foc.clarke = clarke; motor.foc.park = park;
    motor.phase_current.lpf_alpha = 0.9f;
    motor.motor_param.poles = ident.pole_pairs;
    calib_mgr_init(&motor, &param, 0.0001f);

    assert(calib_mgr_start(2u, 3u)); poll_n(1u); poll_n(750u);
    assert(progress() == 25u); until_step(3u, 1000u); assert(progress() == 50u);
    finish(2000u);
    for (unsigned axis = 1u; axis <= 2u; axis++) {
        inductance_axis = (int)axis; sample_current = sample_increment = 0.0f;
        assert(calib_mgr_start(2u, (uint8_t)(axis + 3u)));
        unsigned previous = 0u;
        for (unsigned t = 0u; t < 30000u && calib_mgr_get_status().state == CALIB_STATE_RUNNING; t++) {
            calib_mgr_poll(); assert(progress() >= previous); previous = progress();
        }
        /* This fixture has no AC voltage/current response. Reject it in finite time.
         * Independent RL/PMSM fixtures exercise successful Ld/Lq progress. */
        assert(calib_mgr_get_status().state == CALIB_STATE_FAILED && progress() < 100u);
        assert(motor.phase_current.lpf_alpha == 0.9f);
    }
    inductance_axis = 0;
    ident.r = 0.1f;
    for (unsigned sub = 3u; sub <= 4u; sub++) {
        assert(calib_mgr_start(2u, (uint8_t)sub)); poll_n(501u);
        assert(progress() == 50u); finish(600u);
    }
    ident.r = 1.0f;
    assert(calib_mgr_start(2u, 1u)); poll_n(5001u); assert(progress() == 25u);
    finish(16000u);
    assert(calib_mgr_start(2u, 2u)); poll_n(5001u); assert(progress() == 4u);
    finish(120000u);
    puts("PASS DC/AC resistance, bounded Ld/Lq rejection, phase and pole-pair scan progress");

    assert(calib_mgr_start(3u, 1u));
    unsigned seen[100] = {0};
    do { seen[progress()] = 1u; poll_n(1u); } while (calib_mgr_get_status().step < 3u);
    for (unsigned p = 0u; p < 100u; p++) assert(seen[p] || progress() == p);
    finish(2u);
    assert(calib_mgr_start(3u, 2u)); poll_n(10001u); assert(progress() == 33u);
    until_step(3u, 11000u); poll_n(5000u); assert(progress() == 83u); finish(6000u);

    flux_feedback = 1; motor.motor_param.slide_rad_s = target_speed;
    assert(calib_mgr_start(2u, 6u)); until_step(2u, 22000u); assert(progress() == 80u);
    poll_n(2500u); assert(progress() == 90u);
    motor.motor_param.slide_rad_s = 40.0f; poll_n(1u);
    assert(calib_mgr_get_status().step == 1u && progress() == 90u);
    motor.motor_param.slide_rad_s = target_speed; until_step(2u, 2000u);
    assert(progress() == 90u); finish(6000u);
    ident.pole_pairs = motor.motor_param.poles = 1u;
    target_speed = motor.motor_param.slide_rad_s = 5.0f;
    assert(calib_mgr_start(2u, 6u)); until_step(2u, 22000u); poll_n(5000u);
    assert(calib_mgr_get_status().step == 2u && progress() < 70u);
    finish(26000u);
    puts("PASS every 1% in encoder alignment, direction timing, flux retry and minimum-cycle gating");

    flux_feedback = 0; ident.pole_pairs = motor.motor_param.poles = 14u;
    assert(calib_mgr_start(7u, 1u)); assert(calib_mgr_get_status().step_total == 4u);
    unsigned boundaries = 0u;
    for (unsigned i = 0u; i < 200000u && calib_mgr_get_status().state == CALIB_STATE_RUNNING; i++) {
        calib_status_t before = calib_mgr_get_status();
        calib_mgr_poll(); calib_status_t after = calib_mgr_get_status();
        assert(after.level == 7u && after.step_total == 4u && after.step <= 4u);
        assert(after.progress >= before.progress);
        if (after.step != before.step) {
            boundaries++;
            assert(after.progress == 25u * after.step);
        }
        if (after.state == CALIB_STATE_RUNNING) assert(after.progress <= 99u);
    }
    assert(calibrated == 1u && boundaries == 4u && progress() == 100u);
    assert(calib_mgr_start(3u, 1u));
    assert(progress() == 0u && calib_mgr_get_status().step_total == 0u);
    calib_mgr_abort();
    puts("PASS real L7 sequence, child progress aggregation, step isolation and next-session reset");
    return 0;
}
