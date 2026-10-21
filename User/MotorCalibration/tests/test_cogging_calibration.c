/* Prescribed-current regression. Real calibration/FOC/storage/cascade sources
 * are linked; ADC, encoder, Flash driver and manager are host substitutes. */
#include "dev_motor.h"
#include "calib_mgr.h"
#include "calib_hw.h"
#include "calib_config.h"
#include "calib_config_runtime.h"
#include "motor_info.h"
#include "motor_profile.h"
#include "fault_manager.h"
#include "cogging_comp.h"
#include "dev_flash.h"
#include "cascade_control.h"
#include "utils.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

extern const calib_level_ops_t calib_level5_ops;
static dev_motor_t motor;
static motor_param_t param;
static motor_info_t info;
static calib_io_t io = { &motor, &param, 0.0001f, 0u };
static unsigned step, flash_writes, adc_reads, primask;
static calib_fail_reason_e fail_reason;
static unsigned char flash_page[COGGING_FLASH_PAGE_SIZE];
static int sample_nan, missing_bins, flash_fail;
static float amplitude = 1.0f;
static const float pi = 3.14159265358979323846f;

uint32_t __get_PRIMASK(void) { return primask; }
void __disable_irq(void) { primask = 1u; }
void __set_PRIMASK(uint32_t mask) { primask = mask; }
u8 drv_flash_read(u32 addr, u64 *data, u32 size)
{
    assert(addr >= COGGING_FLASH_START_ADDR);
    unsigned offset = addr - COGGING_FLASH_START_ADDR;
    assert(offset + size * 8u <= sizeof(flash_page));
    memcpy(data, flash_page + offset, size * 8u);
    return FLASH_ERR_OK;
}
u8 drv_flash_write(u32 addr, u64 *data, u16 size)
{
    assert(addr == COGGING_FLASH_START_ADDR && size * 8u == sizeof(flash_page));
    if (flash_fail) return 1;
    memcpy(flash_page, data, size * 8u);
    flash_writes++;
    return FLASH_ERR_OK;
}
const calib_io_t *calib_mgr_get_io(void) { return &io; }
void calib_mgr_set_step(uint8_t value) { step = value; }
void calib_mgr_set_fail_reason(calib_fail_reason_e value) { fail_reason = value; }
void calib_mgr_mark_done(uint8_t level, uint8_t submode)
{ assert(level == CALIB_LEVEL5_NONLINEAR && submode == CALIB_L5_COGGING); }
motor_info_t *motor_info_storage_get(void) { return &info; }
/* L5.3 is linked but not exercised by this fixture. */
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

static float reference_current(float theta)
{ return amplitude * (0.025f * sinf(12.0f * theta) + 0.012f * cosf(24.0f * theta)); }
static float rotor_angle(void) { return motor.motor_param.ele_radian; }
static void adc_update(struct host_phase *p) { (void)p; adc_reads++; }
static void encoder_update(struct host_encoder *p) { (void)p; }
static float raw_angle(struct host_encoder *p) { return p->mechanical_angle; }
static void set_pwm(struct host_bridge *p, unsigned a, unsigned b, unsigned c)
{ p->ccr[0] = a; p->ccr[1] = b; p->ccr[2] = c; }

static focCurrent_t phase_currents(void)
{
    /* Deliberately include an alignment current. With a 90-degree drive/rotor
     * displacement, forced-frame Iq is constant 0.3 A and contains no cogging;
     * rotor-frame Iq retains the harmonic load plus reversible friction/DC. */
    float theta = rotor_angle();
    float mech = motor.encoder.mechanical_angle * pi / 180.0f;
    float dir = (step <= 2u) ? 1.0f : -1.0f;
    float id = 0.3f;
    float iq = sample_nan ? NAN : reference_current(mech) + dir * 0.03f + 0.013f;
    float alpha = id * cosf(theta) - iq * sinf(theta);
    float beta = id * sinf(theta) + iq * cosf(theta);
    focCurrent_t result = {alpha, -0.5f * alpha + 0.86602540378f * beta,
                                 -0.5f * alpha - 0.86602540378f * beta};
    return result;
}
static void init_fixture(void)
{
    memset(&motor, 0, sizeof(motor));
    memset(&param, 0, sizeof(param));
    memset(&info, 0, sizeof(info));
    param.motor_base.r = 1.0f;
    param.motor_base.flux = 0.01f;
    param.motor_base.pole_pairs = 14u;
    param.motor_base.peak_current = 3.0f;
    param.position_loop.cogging_comp_enable = 0u;
    param.position_loop.cogging_comp_gain = -0.5f;
    param.current_loop.deadtime_comp_enable = 1u;
    motor.phase_current.update = adc_update;
    motor.encoder.update = encoder_update;
    motor.encoder.get_raw_deg = raw_angle;
    motor.half_bridge.autoreload = (unsigned)PWM_PERIOD;
    motor.half_bridge.set_3pwm = set_pwm;
    motor.ele_radian_callback = rotor_angle;
    foc_init(&motor.foc, phase_currents, rotor_angle);
    step = 0u; fail_reason = CALIB_FAIL_NONE;
    sample_nan = missing_bins = flash_fail = 0; amplitude = 1.0f;
    cogging_comp_clear_write_state();
}
static void update_feedback(void)
{
    float forced = motor.ele_radian_callback();
    motor.motor_param.ele_radian = forced + pi * 0.5f;
    float mech = fmodf(motor.motor_param.ele_radian / 14.0f, 2.0f * pi);
    if (mech < 0.0f) mech += 2.0f * pi;
    if (missing_bins) {
        unsigned bin = (unsigned)(mech * (float)COGGING_TABLE_N / (2.0f * pi));
        mech = (float)(bin & ~1u) * (2.0f * pi / (float)COGGING_TABLE_N);
    }
    motor.encoder.mechanical_angle = mech * 180.0f / pi;
    motor.motor_param.slide_rad_s = (step <= 2u) ? 1.0f : -1.0f;
}
static calib_state_e run_scan(void)
{
    assert(calib_level5_ops.start(CALIB_L5_COGGING, &param, io.dt));
    calib_state_e state = CALIB_STATE_RUNNING;
    for (unsigned tick = 0u; tick < 1800000u && state == CALIB_STATE_RUNNING; tick++) {
        update_feedback();
        state = calib_level5_ops.poll();
    }
    assert(state != CALIB_STATE_RUNNING);
    assert(motor.ele_radian_callback == rotor_angle);
    assert(motor.foc.ele_radian_callback == rotor_angle);
    assert(param.current_loop.deadtime_comp_enable == 1u);
    return state;
}
static float table_error(float *rms)
{
    float sum = 0.0f, err = 0.0f;
    for (unsigned i = 0u; i < COGGING_TABLE_N; i++) {
        float theta = (float)i * (2.0f * pi / (float)COGGING_TABLE_N);
        float value = cogging_comp_current(theta, 1u, 1.0f);
        float delta = value - reference_current(theta);
        sum += value * value; err += delta * delta;
    }
    *rms = sqrtf(sum / (float)COGGING_TABLE_N);
    return sqrtf(err / (float)COGGING_TABLE_N);
}
static void check_cascade(void)
{
    motor_pid_profile_init(&param);
    motor_ref_t ref = {0};
    ref.ctrl_type = REF_CTRL_VELOCITY;
    ref.vel = 1.0f; ref.vel_profile = MOTOR_PID_PROFILE_TEST;
    cascade_fb_t fb = {0}; fb.vel = 1.0f; fb.mech_single_rad = 0.125f;
    cascade_ctrl_t ctrl; cascade_out_t out;
    float expected = cogging_comp_current(fb.mech_single_rad, 1u, 1.0f);
    for (unsigned scenario = 0u; scenario < 3u; scenario++) {
        info.blocks.advanced.cogging_comp_enable = scenario < 2u ? 1u : 0u;
        info.blocks.advanced.cogging_comp_gain = scenario == 0u ? 1.0f : -1.0f;
        param.position_loop.cogging_comp_enable = 0u;
        param.position_loop.cogging_comp_gain = 0.0f;
        motor_profile_sync_control_to_param(&param, &info);
        cascade_control_init(&ctrl, &param, 0.001f, 0.0005f);
        cascade_control_run(&ctrl, &ref, &fb, &out);
        float want = scenario == 0u ? expected : scenario == 1u ? -expected : 0.0f;
        assert(fabsf(out.iq_ref - want) < 0.000001f);
        printf("PASS velocity 1 rad/s, enable=%u gain=%+.0f: Iq_ff=%+.3f mA\n",
               param.position_loop.cogging_comp_enable,
               param.position_loop.cogging_comp_gain, out.iq_ref * 1000.0f);
    }
}
int main(int argc, char **argv)
{
    setvbuf(stdout, NULL, _IONBF, 0);
    memset(flash_page, 0xFF, sizeof(flash_page));
    assert(cogging_comp_reload() == 0u);
    init_fixture();
    assert(run_scan() == CALIB_STATE_DONE);
    assert(info.blocks.advanced.cogging_comp_enable == 1u &&
           info.blocks.advanced.cogging_comp_gain == 1.0f);
    assert(cogging_comp_get_write_state() == 1u && flash_writes == 0u);
    assert(cogging_comp_flush() == 1u && flash_writes == 1u);
    assert(cogging_comp_reload() == 1u && cogging_comp_is_valid() == 1u);
    float rms;
    float error = table_error(&rms);
    if (argc > 1 && strcmp(argv[1], "--expect-broken") == 0) {
        assert(rms < 0.001f);
        printf("PASS negative control: original forced-frame table RMS %.3f mA (known load RMS 19.609 mA)\n", rms * 1000.0f);
        return 0;
    }
    assert(rms > 0.018f && rms < 0.021f && error < 0.0025f);
    printf("PASS rotor-frame scan/Flash/reload: RMS %.3f mA, error %.3f mA\n", rms * 1000.0f, error * 1000.0f);
    check_cascade();
    cogging_comp_clear_write_state();
    init_fixture(); missing_bins = 1;
    assert(run_scan() == CALIB_STATE_FAILED && fail_reason == CALIB_FAIL_SAMPLE_ABNORMAL);
    assert(cogging_comp_get_write_state() == 0u && flash_writes == 1u);
    assert(param.position_loop.cogging_comp_gain == -0.5f);
    puts("PASS missing forward/reverse bins rejected without replacing the saved table");
    init_fixture(); sample_nan = 1;
    assert(run_scan() == CALIB_STATE_FAILED && fail_reason == CALIB_FAIL_SAMPLE_ABNORMAL);
    assert(cogging_comp_get_write_state() == 0u && flash_writes == 1u);
    puts("PASS nonfinite current rejected and original angle callbacks restored");
    init_fixture(); amplitude = 150.0f;
    assert(run_scan() == CALIB_STATE_FAILED && fail_reason == CALIB_FAIL_OUT_OF_RANGE);
    assert(cogging_comp_get_write_state() == 0u && flash_writes == 1u);
    puts("PASS excessive table amplitude rejected before int16 conversion");
    init_fixture(); param.motor_base.r = NAN;
    assert(run_scan() == CALIB_STATE_FAILED && fail_reason == CALIB_FAIL_SAMPLE_ABNORMAL);
    assert(param.position_loop.cogging_comp_gain == -0.5f);
    puts("PASS invalid initialization preserves pre-calibration configuration");
    /* Preserve a valid table while a new Flash write fails. */
    int16_t replacement[COGGING_TABLE_N] = {0};
    cogging_comp_request_write(replacement);
    flash_fail = 1;
    assert(cogging_comp_flush() == 0u && cogging_comp_get_write_state() == 3u);
    assert(cogging_comp_is_valid() == 1u && flash_writes == 1u);
    puts("PASS Flash write failure reported without replacing the valid RAM table");
    cogging_comp_clear_write_state();
    /* Old version with a valid CRC must still be rejected for its coordinates. */
    unsigned char saved_page[sizeof(flash_page)];
    memcpy(saved_page, flash_page, sizeof(flash_page));
    u64 header, crc;
    memcpy(&header, flash_page + 8, 8);
    header = (header & 0x0000FFFFFFFFFFFFULL) | ((u64)(COGGING_VER - 1u) << 48);
    memcpy(flash_page + 8, &header, 8);
    memset(flash_page + 16, 0, 8);
    crc = utils_crc32c(flash_page + 8, 2032u);
    memcpy(flash_page + 16, &crc, 8);
    assert(cogging_comp_reload() == 0u && cogging_comp_is_valid() == 0u);
    memcpy(flash_page, saved_page, sizeof(flash_page));
    assert(cogging_comp_reload() == 1u);
    puts("PASS old forced-frame table rejected even with valid CRC");
    flash_page[24] ^= 0x01u;
    assert(cogging_comp_reload() == 0u && cogging_comp_current(0.125f, 1u, 1.0f) == 0.0f);
    puts("PASS corrupted Flash table rejected and compensation bypassed");
    assert(adc_reads > 0u && primask == 0u);
    return 0;
}
