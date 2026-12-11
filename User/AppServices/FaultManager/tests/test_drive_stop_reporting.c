/* Real current/FOC/PID/fault-manager code; peripheral and state actions stubbed. */
#include "current_loop.h"
#include "fault_manager.h"
#include "system_state.h"
#include "runtime_param.h"
#include "motor_info.h"
#include "jm_cmd_def.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

sys_data_t usr;
host_power_t dev_power_monitor = {48.0f};
typedef struct {
    system_state_t sys;
    cur_loop_t current;
    cascade_out_t out;
    dev_motor_t motor;
} host_loop_t;
static host_loop_t loop;
static float sampled_d;
static uint32_t pwm_value[3];

void top_fsm_switch(system_state_t *sys, top_fsm_e state)
{ sys->top_state = state; sys->motor.ref.ctrl_type = REF_CTRL_IDLE; }
void fault_detect_fast_init_cycles(fault_mgr_t *fm, float dt) { (void)fm; (void)dt; }
void fault_detect_fast(fault_mgr_t *fm) { (void)fm; }
void fault_detect_slow(fault_mgr_t *fm) { (void)fm; }
void fault_detect_phase_sum(fault_mgr_t *fm, uint8_t a, uint8_t v, uint8_t r, float s)
{ (void)fm; (void)a; (void)v; (void)r; (void)s; }
void dev_dwt_counter_start(uint8_t slot) { (void)slot; }
void dev_dwt_counter_stop(uint8_t slot) { (void)slot; }
static void motor_loop_sync_state(host_loop_t *m) { (void)m; }
static void sample(host_phase_t *p)
{ p->current.a = sampled_d; p->current.b = p->current.c = -0.5f * sampled_d; }
static focCurrent_t phase_current(void)
{
    return (focCurrent_t){loop.motor.phase_current.current.a,
        loop.motor.phase_current.current.b, loop.motor.phase_current.current.c};
}
static float electrical_angle(void) { return 0.0f; }
static int pwm(host_bridge_t *bridge, uint32_t a, uint32_t b, uint32_t c)
{ (void)bridge; pwm_value[0] = a; pwm_value[1] = b; pwm_value[2] = c; return 0; }
#include "drive_stop_under_test.inc"

static motor_info_t fixture_info;
static motor_info_t *motor_info_storage_get(void) { return &fixture_info; }
#define JM_PROTO_HAS_FAULT_MANAGER 1
#include "calibrated_enable_under_test.inc"

static void test_calibrated_enable_recovery(void)
{
    fault_mgr_init();
    memset(&fixture_info, 0, sizeof(fixture_info));
    assert(app_enable_calibration_check() == JM_ERR_STATE_DENY);
    assert(fault_mgr_deny_enable() && fault_mgr_get_top_fault() == FAULT_NOT_CALIB);
    assert(fault_mgr_history_count() == 1u);
    fixture_info.blocks.motor_calib.is_calibrated = 1u;
    assert(app_enable_calibration_check() == JM_ERR_OK);
    assert(!fault_mgr_deny_enable() && fault_mgr_active_count() == 0u);
    assert(fault_mgr_history_count() == 1u); /* Recovery keeps the diagnostic history. */
    fixture_info.blocks.motor_calib.is_calibrated = 0u;
    assert(app_enable_calibration_check() == JM_ERR_STATE_DENY);
    fault_mgr_report(FAULT_FET_UNDER_TEMP, -30.0f);
    fixture_info.blocks.motor_calib.is_calibrated = 1u;
    assert(app_enable_calibration_check() == JM_ERR_STATE_DENY);
    assert(fault_mgr_deny_enable() && fault_mgr_get_top_fault() == FAULT_FET_UNDER_TEMP);
    assert(fault_mgr_active_count() == 1u && fault_mgr_history_count() == 2u);
    fault_mgr_resolve(FAULT_FET_UNDER_TEMP);
    assert(app_enable_calibration_check() == JM_ERR_OK);
    fault_mgr_report_drive_stop(FAULT_MOTOR_OVER_SPEED, 360.0f);
    fault_mgr_resolve(FAULT_MOTOR_OVER_SPEED);
    assert(fault_mgr_get_top_fault() == FAULT_MOTOR_OVER_SPEED && g_fault_mgr.fault_latched != 0u);
    puts("PASS production enable check recovers after flag 0->1, preserves history, other DENY faults and stop latches");
}

static void prepare_case(motor_param_t *param, float speed, float d, uint16_t code, int enabled)
{
    memset(param, 0, sizeof(*param));
    memset(&loop, 0, sizeof(loop));
    memset(&g_fault_mgr, 0, sizeof(g_fault_mgr));
    fault_mgr_init();
    param->motor_base.peak_current = 60.0f;
    param->protection_param.protect_over_current = 40.0f;
    param->protection_param.protect_enable = 1u;
    param->motor_base.max_speed = 270.0f;
    param->motor_base.pole_pairs = 14u;
    param->motor_base.rated_voltage = 48.0f;
    param->current_loop.current_kp_d = param->current_loop.current_kp_q = 0.32f;
    param->current_loop.current_ki_d = param->current_loop.current_ki_q = 333.0f;
    param->current_loop.current_integral_limit = 30.0f;
    loop.sys.motor.param = param;
    loop.sys.motor.dt = 0.0001f;
    loop.sys.top_state = TOP_FSM_RUN;
    fault_mgr_attach(&loop.sys);
    uint64_t masks[3] = {0xFFFFF8DDFC8F7FFFULL, 0x4040u, 0u};
    int idx = fault_code_to_index(code);
    uint64_t bit = 1ULL << FAULT_META_LEVEL_BIT(&fault_meta_table[idx]);
    masks[0] = enabled ? (masks[0] | bit) : (masks[0] & ~bit);
    fault_mgr_set_enable_mask(masks);
    assert(fault_mgr_is_enabled(code) == (enabled ? 1u : 0u));
    loop.motor.phase_current.update = sample;
    loop.motor.half_bridge.set_3pwm = pwm;
    loop.motor.motor_param.slide_rad_s = 120.0f;
    loop.motor.motor_param.raw_rad_s = speed;
    foc_init(&loop.motor.foc, phase_current, electrical_angle);
    motor_pid_profile_init(param);
    cur_loop_init(&loop.current, &loop.motor, param, 0.0001f);
    sampled_d = d;
}

static void run_case(const char *label, float speed, float d, uint16_t code, int enabled)
{
    motor_param_t param;
    prepare_case(&param, speed, d, code, enabled);
    uint64_t saved_mask = g_fault_mgr.cfg.enable_mask[0];
    motor_ref_t ref = {.ctrl_type = REF_CTRL_VELOCITY};
    for (unsigned i = 0; i < 60u && loop.current.protection_fault == 0u; ++i)
        cur_loop_run(&loop.current, &ref, &loop.out);
    assert(loop.current.protection_fault == code);
    assert(pwm_value[0] == 0u && pwm_value[1] == 0u && pwm_value[2] == 0u);
    assert(fault_mgr_active_count() == 0u && fault_mgr_history_count() == 0u);
    usr.sys.info.uptime_ms = 1234u;
    submit_drive_stop(&loop);
    if (loop.sys.top_state != TOP_FSM_FAULT || loop.sys.fault_code == 0u)
        fprintf(stderr, "stop diagnostic %s code=%04X state=%u compat=%08X active=%u hist=%u drive=%u latched=%u\n",
            label, code, loop.sys.top_state, (unsigned)g_fault_mgr.compat_mask,
            g_fault_mgr.active_cnt, g_fault_mgr.hist_count, g_fault_mgr.drive_stop_mask,
            (unsigned)g_fault_mgr.fault_latched);
    /* The ISR must publish the compat mask on this same protection beat. */
    assert(loop.sys.top_state == TOP_FSM_FAULT && loop.sys.fault_code != 0u);
    assert(fault_mgr_active_count() == 1u && fault_mgr_history_count() == 1u);
    assert(fault_mgr_get_top_fault() == code);
    uint16_t active_code = 0u;
    const fault_rec_t *active = fault_mgr_get_active(0u, &active_code);
    assert(active != NULL && active_code == code);
    assert(fault_mgr_is_enabled(code) == (enabled ? 1u : 0u));
    assert(g_fault_mgr.cfg.enable_mask[0] == saved_mask);
    const fault_hist_t *history = fault_mgr_get_history(0u);
    assert(history != NULL && history->code == code && history->last_ms == 1234u);
    if (code == FAULT_I_OVER_PEAK || (code == FAULT_ALGO_DIVERGE && isfinite(d)))
        assert(fabsf(history->value - fabsf(d)) < 0.001f);
    else if (code == FAULT_ALGO_DIVERGE)
        assert(history->value == 0.0f);
    else
        assert(history->value == speed);
    float saved_value = history->value;
    cur_loop_reset(&loop.current);
    assert(loop.current.protection_fault == 0u);
    assert(fault_mgr_get_top_fault() == code);
    assert(fault_mgr_get_history(0u)->value == saved_value);
    usr.sys.info.uptime_ms = 1235u;
    fault_mgr_report_drive_stop(code, 88.0f);
    assert(active->first_value == saved_value && active->value == 88.0f);
    assert(history->first_value == saved_value && history->value == 88.0f);
    /* Even an all-off detector mask and a LOG policy cannot erase an actual stop. */
    const uint64_t off[3] = {0u, 0u, 0u};
    g_fault_mgr.cfg.action_policy[0] = FAULT_ACTION_LOG;
    fault_mgr_set_enable_mask(off);
    fault_mgr_internal_clear(code);
    fault_mgr_poll_fast();
    fault_mgr_sync_compat(&loop.sys);
    assert(fault_mgr_get_top_fault() == code && loop.sys.fault_code != 0u);
    assert(g_fault_mgr.drive_stop_mask != 0u);
    fault_mgr_clear(FAULT_CLEAR_LATCHED);
    fault_mgr_sync_compat(&loop.sys);
    assert(fault_mgr_active_count() == 0u && loop.sys.fault_code == 0u);
    assert(fault_mgr_history_count() == 1u && g_fault_mgr.drive_stop_mask == 0u);
    fault_mgr_report(code, 99.0f);
    assert(fault_mgr_active_count() == 0u); /* Normal reports still honor masks. */
    fault_mgr_report_drive_stop(code, 42.0f);
    assert(fault_mgr_active_count() == 1u && fault_mgr_get_top_fault() == code);
    assert(active->first_value == 42.0f);
    assert(fault_mgr_get_history(0u)->first_value == saved_value);
    assert(fault_mgr_get_history(0u)->value == 42.0f);
    fault_mgr_clear(FAULT_CLEAR_HISTORY);
    assert(fault_mgr_history_count() == 0u && fault_mgr_active_count() == 1u);
    fault_mgr_clear(FAULT_CLEAR_LATCHED);
    assert(fault_mgr_active_count() == 0u);
    fault_mgr_report_drive_stop(FAULT_VBUS_OVER, 70.0f);
    fault_mgr_report_drive_stop(0xFFFFu, 0.0f);
    assert(fault_mgr_active_count() == 0u && g_fault_mgr.drive_stop_mask == 0u);
    printf("PASS %s: 0x%04X recorded despite masks; survives reset/policy/reload; clear/retrigger OK\n",
        label, code);
}

/* Real manager mask lookup and actual current/FOC guards, in both compile variants. */
static void test_algo_enable_matrix(void)
{
    for (unsigned kind = 0; kind < 3u; ++kind)
    for (unsigned enabled = 0; enabled < 2u; ++enabled)
    for (unsigned total = 0; total < 2u; ++total)
    {
        motor_param_t param;
        prepare_case(&param, 120.0f, kind == 1u ? NAN : 11.57f,
                     FAULT_ALGO_DIVERGE, enabled);
        param.motor_base.peak_current = 20.0f;
        param.protection_param.protect_enable = total;
        if (kind == 2u) loop.motor.motor_param.raw_rad_s = INFINITY;
        motor_ref_t ref = {.ctrl_type = REF_CTRL_CURRENT};
        for (unsigned i = 0; i < 100u; ++i) cur_loop_run(&loop.current, &ref, &loop.out);
        int expected = FAULT_DET_EN_ALGO_DIVERGE && enabled && total;
        assert(loop.current.protection_fault == (expected ? FAULT_ALGO_DIVERGE : 0u));
        if (expected) {
            assert(pwm_value[0] == 0u && pwm_value[1] == 0u && pwm_value[2] == 0u);
            assert(fabsf(loop.current.protection_value - (kind == 0u ? 11.57f : 0.0f)) < 0.001f);
            submit_drive_stop(&loop);
            assert(fault_mgr_get_top_fault() == FAULT_ALGO_DIVERGE);
            assert(loop.sys.top_state == TOP_FSM_FAULT && fault_mgr_history_count() == 1u);
        } else {
            assert(loop.current.current_excess_time == 0.0f);
            submit_drive_stop(&loop);
            assert(loop.sys.top_state == TOP_FSM_RUN);
            assert(fault_mgr_active_count() == 0u && fault_mgr_history_count() == 0u);
            if (kind != 0u) {
                assert(pwm_value[0] == 0u && pwm_value[1] == 0u && pwm_value[2] == 0u);
                /* Invalid feedback never reaches/poisons PI; valid samples can recover. */
                sampled_d = 0.0f;
                loop.motor.motor_param.raw_rad_s = 120.0f;
                cur_loop_run(&loop.current, &ref, &loop.out);
            }
            if (pwm_value[0] == 0u && pwm_value[1] == 0u && pwm_value[2] == 0u)
                fprintf(stderr, "recovery kind=%u mask=%u total=%u id=%g iq=%g speed=%g raw=%g ud=%g uq=%g pid=%g/%g\n",
                    kind, enabled, total, loop.motor.foc.i_dq.d, loop.motor.foc.i_dq.q,
                    loop.motor.motor_param.slide_rad_s, loop.motor.motor_param.raw_rad_s,
                    loop.current.diag_ud, loop.current.diag_uq,
                    loop.current.pid_id.integral, loop.current.pid_iq.integral);
            assert(pwm_value[0] != 0u || pwm_value[1] != 0u || pwm_value[2] != 0u);
        }
    }
    printf("PASS 0x810A compile=%u x mask x protect_enable: 11.57A tracking and NaN/Inf; masked invalid PWM safely suppressed, no records\n",
           (unsigned)FAULT_DET_EN_ALGO_DIVERGE);
}

#if FAULT_DET_EN_ALGO_DIVERGE
static void test_algo_debounce_after_mask(void)
{
    motor_param_t param;
    prepare_case(&param, 120.0f, 11.57f, FAULT_ALGO_DIVERGE, 1);
    param.motor_base.peak_current = 20.0f;
    motor_ref_t ref = {.ctrl_type = REF_CTRL_CURRENT};
    for (unsigned i = 0; i < 20u; ++i) cur_loop_run(&loop.current, &ref, &loop.out);
    assert(loop.current.protection_fault == 0u && loop.current.current_excess_time > 0.0f);
    uint64_t mask[3];
    memcpy(mask, g_fault_mgr.cfg.enable_mask, sizeof(mask));
    /* 0x810A is critical-level bit42 = PID155 bit10. */
    mask[0] &= ~(1ULL << 42u);
    fault_mgr_set_enable_mask(mask);
    assert(!fault_mgr_is_enabled(FAULT_ALGO_DIVERGE));
    for (unsigned i = 0; i < 50u; ++i) cur_loop_run(&loop.current, &ref, &loop.out);
    assert(loop.current.protection_fault == 0u && loop.current.current_excess_time == 0.0f);
    mask[0] |= 1ULL << 42u;
    fault_mgr_set_enable_mask(mask);
    for (unsigned i = 0; i < 20u; ++i) cur_loop_run(&loop.current, &ref, &loop.out);
    assert(loop.current.protection_fault == 0u); /* Must not reuse the earlier 2 ms. */
    for (unsigned i = 0; i < 15u; ++i) cur_loop_run(&loop.current, &ref, &loop.out);
    assert(loop.current.protection_fault == FAULT_ALGO_DIVERGE);
    puts("PASS single-bit mask resets continuous 3ms debounce; re-enable starts a new confirmation window");
}
#endif

int main(void)
{
    test_calibrated_enable_recovery();
    run_case("masked raw overspeed", 360.0f, 0.0f, FAULT_MOTOR_OVER_SPEED, 0);
    test_algo_enable_matrix();
#if FAULT_DET_EN_ALGO_DIVERGE
    test_algo_debounce_after_mask();
    run_case("enabled nonfinite current", 120.0f, NAN, FAULT_ALGO_DIVERGE, 1);
    run_case("enabled d-current tracking loss", 120.0f, 20.0f, FAULT_ALGO_DIVERGE, 1);
#endif
    run_case("masked true overcurrent", 120.0f, 45.0f, FAULT_I_OVER_PEAK, 0);
    run_case("enabled overspeed comparison", 360.0f, 0.0f, FAULT_MOTOR_OVER_SPEED, 1);
    return 0;
}
