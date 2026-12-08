/* Production detectors/arbitration/state/modes/transitions; only peripherals and
 * calibration are stubbed. This validates control references, not motor physics. */
#include "fault_manager.h"
#include "system_state.h"
#include "runtime_param.h"
#include "dev_power_monitor.h"
#include "motor_info.h"
#include "motor_profile.h"
#include "calib_mgr.h"
#include "cogging_comp.h"
#include "thread_config.h"
#include <assert.h>
#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>

sys_data_t usr;
static system_state_t sys;
static motor_param_t param;
static uint32_t raw[2];
static int sensor[2];
static uint32_t get_raw(dev_power_monitor_t *p, pm_channel_type_e ch)
{ (void)p; return raw[ch]; }
dev_power_monitor_t dev_power_monitor = {get_raw};
int dev_power_monitor_has_temp_sensor(pm_channel_type_e ch) { return sensor[ch]; }
void dev_dwt_counter_start(uint8_t slot) { (void)slot; }
void dev_dwt_counter_stop(uint8_t slot) { (void)slot; }
void calib_mgr_init(struct dev_motor *m, motor_param_t *p, float dt)
{ (void)m; (void)p; (void)dt; }
calib_state_e calib_mgr_poll(void) { return CALIB_STATE_IDLE; }
void calib_mgr_abort(void) {}
uint8_t cogging_comp_get_write_state(void) { return 0u; }
uint8_t cogging_comp_review_write(void) { return 0u; }
void cogging_comp_get_diagnostics(cogging_comp_diag_t *diag, uint8_t enable, float gain)
{ (void)enable; (void)gain; memset(diag, 0, sizeof(*diag)); }

static int active(uint8_t idx) { return g_fault_mgr.rec[idx].status == FAULT_STATUS_ACTIVE; }
static void slow(float motor, float fet, float ibus, unsigned ticks)
{
    usr.motor_state[M1].thermal.temp_motor = motor;
    usr.motor_state[M1].thermal.temp_fet = fet;
    usr.motor_state[M1].power.i_bus = ibus;
    for (unsigned i = 0; i < ticks; ++i) {
        usr.sys.info.uptime_ms += THREAD_DELAY_PERIOD;
        fault_mgr_poll_slow();
    }
}
static void reset(void)
{
    memset(&usr, 0, sizeof(usr));
    memset(&g_fault_mgr, 0, sizeof(g_fault_mgr));
    motor_param_init(&param);
    param.gearbox_param.gear_ratio = 1.0f;
    param.motor_base.max_speed = 400.0f;
    param.motor_base.kt = 0.1f;
    param.motor_base.peak_torque = 5.0f;
    param.protection_param.protect_enable = 1u;
    param.protection_param.protect_over_voltage = 58.0f;
    param.protection_param.protect_under_voltage = 15.0f;
    param.protection_param.protect_over_current = 100.0f;
    param.protection_param.protect_over_speed = 400.0f;
    fault_mgr_init();
    system_state_init(&sys, NULL, &param, 0.0001f);
    sys.motor.fb.bus_voltage = 48.0f;
    sys.motor.fb.position_valid = true;
    raw[0] = raw[1] = 2000u;
    sensor[0] = sensor[1] = 1;
    g_fault_mgr.cfg.temp_motor_hot_d = 140.0f;
    g_fault_mgr.cfg.temp_motor_over_d = 160.0f;
    slow(25.0f, 25.0f, 0.0f, 1u);
}
static void run_mode(run_state_e mode, ref_ctrl_type_e ref_type, float value)
{
    top_fsm_switch(&sys, TOP_FSM_READY);
    top_fsm_switch(&sys, TOP_FSM_RUN);
    sys.motor.run_state = mode;
    sys.trans_mgr.target_run_state = mode;
    sys.motor.ref.ctrl_type = ref_type;
    sys.motor.ref.vel = sys.motor.cmd.vel = value;
    sys.motor.ref.torque = sys.motor.cmd.torque = value;
    sys.motor.ref.iq = sys.motor.cmd.iq = value;
    sys.motor.fb.vel = value;
    sys.trans_mgr.smooth_cfg.enable = false; /* Fault ramp must still execute. */
    sys.trans_mgr.smooth_cfg.vel_rate = 100.0f;
    sys.trans_mgr.smooth_cfg.torque_rate = 10.0f;
    sys.trans_mgr.smooth_cfg.current_rate = 20.0f;
}

static void test_thermal_bands(void)
{
    reset();
    slow(130.0f, 25.0f, 0.0f, 10u); /* No trigger merely by entering the band. */
    assert(!active(FAULT_IDX_WINDING_HOT));
    slow(140.0f, 25.0f, 0.0f, 1u);
    assert(fault_mgr_get_derate() == 1.0f);
    slow(140.1f, 25.0f, 0.0f, 1u);
    assert(active(FAULT_IDX_WINDING_HOT) && fault_mgr_get_derate() == 1.0f);
    for (unsigned i = 0; i < 100u; ++i) {
        slow(i % 2 ? 139.9f : 140.1f, 25.0f, 0.0f, 1u);
        assert(active(FAULT_IDX_WINDING_HOT));
    }
    slow(120.0f, 25.0f, 0.0f, 1u);
    fault_mgr_clear(FAULT_CLEAR_LATCHED | FAULT_CLEAR_HISTORY);
    assert(active(FAULT_IDX_WINDING_HOT) && fault_mgr_get_derate() == 1.0f);
    slow(119.9f, 25.0f, 0.0f, 1u);
    assert(!active(FAULT_IDX_WINDING_HOT) && fault_mgr_get_derate() == 1.0f);
    slow(130.1f, 25.0f, 0.0f, 1u);
    assert(active(FAULT_IDX_MOTOR_TEMP_WARN));
    slow(125.0f, 25.0f, 0.0f, 1u);
    assert(active(FAULT_IDX_MOTOR_TEMP_WARN));
    slow(124.9f, 25.0f, 0.0f, 1u);
    assert(!active(FAULT_IDX_MOTOR_TEMP_WARN));

    slow(25.0f, 85.1f, 0.0f, 1u);
    assert(active(FAULT_IDX_FET_OVER_TEMP) && fault_mgr_get_derate() == 1.0f);
    slow(25.0f, 65.0f, 0.0f, 1u);
    assert(active(FAULT_IDX_FET_OVER_TEMP));
    slow(25.0f, 64.9f, 0.0f, 1u);
    assert(!active(FAULT_IDX_FET_OVER_TEMP) && fault_mgr_get_derate() == 1.0f);
    slow(25.0f, 75.1f, 0.0f, 1u);
    assert(active(FAULT_IDX_FET_TEMP_WARN));
    slow(25.0f, 70.0f, 0.0f, 1u);
    assert(active(FAULT_IDX_FET_TEMP_WARN));
    slow(25.0f, 69.9f, 0.0f, 1u);
    assert(!active(FAULT_IDX_FET_TEMP_WARN));
    slow(25.0f, -20.1f, 0.0f, 1u);
    assert(fault_mgr_deny_enable());
    slow(25.0f, -15.0f, 0.0f, 1u);
    fault_mgr_clear(FAULT_CLEAR_LATCHED);
    process_ctrl_cmd(&sys, CONTROL_MODE_ENABLE);
    assert(sys.top_state == TOP_FSM_IDLE && fault_mgr_deny_enable());
    slow(25.0f, -14.9f, 0.0f, 1u);
    process_ctrl_cmd(&sys, CONTROL_MODE_ENABLE);
    assert(sys.top_state == TOP_FSM_READY && !fault_mgr_deny_enable());
    puts("PASS winding 140/120C, FET 85/65C, warnings 5C and low-temperature 5C bands; clear cannot bypass");
}

static void test_ibus_timing_and_bands(void)
{
    for (int sign = -1; sign <= 1; sign += 2) {
        reset();
        run_mode(RUN_STATE_CURRENT, REF_CTRL_CURRENT, 4.0f);
        unsigned confirm = (unsigned)(g_fault_mgr.cfg.ibus_cont_time_s /
                                      ((float)THREAD_DELAY_PERIOD * 0.001f));
        slow(25.0f, 25.0f, sign * 16.0f, confirm - 1u);
        assert(!active(FAULT_IDX_IBUS_CONT));
        slow(25.0f, 25.0f, sign * 15.0f, 1u);
        assert(g_fault_mgr.ibus_cont_cycles == 0u);
        slow(25.0f, 25.0f, sign * 16.0f, confirm - 1u);
        assert(!active(FAULT_IDX_IBUS_CONT));
        slow(25.0f, 25.0f, sign * 16.0f, 1u);
        assert(active(FAULT_IDX_IBUS_CONT) && fault_mgr_get_derate() == 1.0f);
        slow(25.0f, 25.0f, sign * 14.9f, confirm * 2u);
        assert(g_fault_mgr.ibus_cont_cycles == 0u && active(FAULT_IDX_IBUS_CONT));
        slow(25.0f, 25.0f, sign * 12.0f, 1u);
        fault_mgr_clear(FAULT_CLEAR_LATCHED);
        assert(active(FAULT_IDX_IBUS_CONT));
        slow(25.0f, 25.0f, sign * 11.9f, 1u);
        assert(!active(FAULT_IDX_IBUS_CONT) && fault_mgr_get_derate() == 1.0f);
        slow(25.0f, 25.0f, sign * 16.0f, confirm - 1u);
        assert(!active(FAULT_IDX_IBUS_CONT));
        slow(140.1f, 85.1f, sign * 16.0f, 1u);
        assert(active(FAULT_IDX_IBUS_CONT) && active(FAULT_IDX_WINDING_HOT));
        assert(active(FAULT_IDX_FET_OVER_TEMP) && fault_mgr_get_derate() == 1.0f);
        assert(g_fault_mgr.fault_latched == 0u && !fault_mgr_deny_enable());
        assert(fault_mgr_active_count() == 5u && fault_mgr_history_count() == 5u);
        assert(fault_mgr_get_top_fault() == FAULT_IBUS_CONT);
        fault_check(&sys, true);
        assert(sys.top_state == TOP_FSM_RUN);
        assert(sys.motor.ref.ctrl_type == REF_CTRL_CURRENT && sys.motor.ref.iq == 4.0f);
        slow(119.9f, 64.9f, sign * 14.0f, 1u);
        assert(!active(FAULT_IDX_WINDING_HOT) && !active(FAULT_IDX_FET_OVER_TEMP));
        assert(active(FAULT_IDX_IBUS_CONT) && fault_mgr_get_derate() == 1.0f);
        slow(119.9f, 64.9f, sign * 11.9f, 1u);
        assert(fault_mgr_active_count() == 0u && fault_mgr_history_count() == 5u);
    }
    puts("PASS continuous 10s overcurrent and thermal reports overlap without changing RUN/current; history survives recovery");
}

static void test_fault_stop_and_clear(void)
{
    const run_state_e modes[] = {RUN_STATE_VELOCITY, RUN_STATE_TORQUE, RUN_STATE_CURRENT};
    const ref_ctrl_type_e refs[] = {REF_CTRL_VELOCITY, REF_CTRL_TORQUE, REF_CTRL_CURRENT};
    for (unsigned mode = 0; mode < 3u; ++mode) {
        reset();
        float value = mode == 0u ? 20.0f : 1.0f;
        run_mode(modes[mode], refs[mode], value);
        slow(160.1f, 25.0f, 0.0f, 1u);
        assert(active(FAULT_IDX_MOTOR_OVER_TEMP) && fault_mgr_ramp_stop_active());
        assert(sys.top_state == TOP_FSM_RUN); /* Not an immediate power cut. */
        fault_check(&sys, false);
        assert(sys.trans_mgr.stop_pending && sys.trans_mgr.force_stop_ramp);
        process_ctrl_cmd(&sys, CONTROL_MODE_VELOCITY);
        assert(sys.ctrl_mode == CONTROL_MODE_STOP);
        motor_control_loop(&sys, false);
        float previous = mode == 0u ? sys.motor.ref.vel :
                         mode == 1u ? sys.motor.ref.torque : sys.motor.ref.iq;
        assert(previous > 0.0f && previous < value);
        /* Rapid cooling cannot cancel a fault stop or clear the RUN latch. */
        slow(119.0f, 25.0f, 0.0f, 1u);
        fault_mgr_clear(FAULT_CLEAR_LATCHED);
        assert(active(FAULT_IDX_MOTOR_OVER_TEMP));
        for (unsigned tick = 0; tick < 10000u && sys.top_state == TOP_FSM_RUN; ++tick) {
            fault_check(&sys, false);
            motor_control_loop(&sys, false);
            float current = mode == 0u ? sys.motor.ref.vel :
                            mode == 1u ? sys.motor.ref.torque : sys.motor.ref.iq;
            if (sys.top_state == TOP_FSM_RUN) {
                assert(current >= -1e-6f && current <= previous + 1e-6f);
                previous = current;
            }
        }
        assert(sys.top_state == TOP_FSM_FAULT && sys.motor.ref.ctrl_type == REF_CTRL_IDLE);
        assert(active(FAULT_IDX_MOTOR_OVER_TEMP)); /* Cooling never restarts it. */
        slow(140.0f, 25.0f, 0.0f, 1u);
        process_ctrl_cmd(&sys, CONTROL_MODE_CLEAR_FAULT);
        assert(sys.top_state == TOP_FSM_FAULT); /* Exactly the recovery line. */
        slow(NAN, 25.0f, 0.0f, 1u);
        process_ctrl_cmd(&sys, CONTROL_MODE_CLEAR_FAULT);
        assert(sys.top_state == TOP_FSM_FAULT);
        slow(139.9f, 25.0f, 0.0f, 1u);
        unsigned history = fault_mgr_history_count();
        process_ctrl_cmd(&sys, CONTROL_MODE_CLEAR_FAULT);
        assert(sys.top_state == TOP_FSM_IDLE && !active(FAULT_IDX_MOTOR_OVER_TEMP));
        assert(fault_mgr_history_count() == history);
    }
    reset();
    run_mode(RUN_STATE_VELOCITY, REF_CTRL_VELOCITY, 20.0f);
    slow(160.1f, 25.0f, 0.0f, 1u);
    fault_check(&sys, false);
    fault_mgr_report(FAULT_VBUS_OVER, 60.0f);
    assert(sys.top_state == TOP_FSM_FAULT && !fault_mgr_ramp_stop_active());
    reset();
    run_mode(RUN_STATE_MIT, REF_CTRL_TORQUE, 1.0f);
    slow(160.1f, 25.0f, 0.0f, 1u);
    fault_check(&sys, false);
    assert(sys.top_state == TOP_FSM_FAULT); /* Unsupported ramp mode fails closed. */
    puts("PASS 0x4101 velocity/torque/current gradual stop, completion latch/cooling/manual clear and immediate-fault preemption");
}

static void test_sensor_masks_and_policy(void)
{
    reset();
    slow(140.1f, 25.0f, 0.0f, 1u);
    raw[PM_CH_TEMP_MOTOR] = 0u;
    slow(-40.0f, 25.0f, 0.0f, 1u);
    fault_mgr_clear(FAULT_CLEAR_LATCHED);
    assert(active(FAULT_IDX_WINDING_HOT)); /* Bad samples cannot clear the report. */
    slow(-40.0f, 25.0f, 0.0f, 100u / THREAD_DELAY_PERIOD);
    assert(active(FAULT_IDX_MOTOR_TEMP_SAMPLE) && sys.top_state == TOP_FSM_FAULT);
    process_ctrl_cmd(&sys, CONTROL_MODE_CLEAR_FAULT);
    assert(active(FAULT_IDX_MOTOR_TEMP_SAMPLE));
    raw[PM_CH_TEMP_MOTOR] = 2000u;
    slow(119.0f, 25.0f, 0.0f, 1u);
    process_ctrl_cmd(&sys, CONTROL_MODE_CLEAR_FAULT);
    assert(sys.top_state == TOP_FSM_IDLE && fault_mgr_active_count() == 0u);
    reset();
    sensor[PM_CH_TEMP_MOTOR] = 0;
    slow(230.0f, 25.0f, 0.0f, 100u);
    assert(!active(FAULT_IDX_MOTOR_OVER_TEMP) && !active(FAULT_IDX_WINDING_HOT));
    reset();
    uint64_t masks[3] = {~0ULL, ~0ULL, ~0ULL};
    masks[0] &= ~(1ULL << FAULT_META_LEVEL_BIT(&fault_meta_table[FAULT_IDX_MOTOR_OVER_TEMP]));
    fault_mgr_set_enable_mask(masks);
    slow(170.0f, 25.0f, 0.0f, 1u);
    assert(!active(FAULT_IDX_MOTOR_OVER_TEMP) && active(FAULT_IDX_WINDING_HOT));
    assert(fault_mgr_get_derate() == 1.0f);
    masks[1] = 0u;
    fault_mgr_set_enable_mask(masks);
    assert(!active(FAULT_IDX_WINDING_HOT) && fault_mgr_get_derate() == 1.0f);
    masks[1] = ~0ULL;
    fault_mgr_set_enable_mask(masks);
    slow(130.0f, 25.0f, 0.0f, 1u);
    assert(!active(FAULT_IDX_WINDING_HOT)); /* A disabled condition left no stale latch. */
    reset();
    g_fault_mgr.cfg.action_policy[1] = FAULT_ACTION_STOP_IDLE;
    slow(140.1f, 25.0f, 0.0f, 1u);
    assert(sys.top_state == TOP_FSM_FAULT);
    slow(130.0f, 25.0f, 0.0f, 1u);
    fault_mgr_clear(FAULT_CLEAR_LATCHED);
    assert(active(FAULT_IDX_WINDING_HOT));
    slow(119.9f, 25.0f, 0.0f, 1u);
    fault_mgr_clear(FAULT_CLEAR_LATCHED);
    assert(!active(FAULT_IDX_WINDING_HOT));
    reset();
    g_fault_mgr.cfg.action_policy[0] = FAULT_ACTION_LOG;
    slow(160.1f, 25.0f, 0.0f, 1u);
    assert(!fault_mgr_ramp_stop_active() && sys.top_state == TOP_FSM_IDLE);
    slow(139.9f, 25.0f, 0.0f, 1u);
    assert(!active(FAULT_IDX_MOTOR_OVER_TEMP));
    puts("PASS NTC invalid/missing handling, per-code/level masks and STOP/LOG policy recovery");
}

static void test_macro_configuration(void)
{
    reset();
    motor_info_t info;
    motor_info_init(&info);
    motor_profile_apply_info_default(&info);
    assert(sizeof(info) == 1024u && sizeof(ProtectCommParam_t) == 128u);
    assert(offsetof(motor_info_t, blocks.protect_comm.mask_critical1) == 0x2C4u);
    assert(offsetof(motor_info_t, blocks.protect_comm.mask_warning2) == 0x2D8u);
    assert(offsetof(motor_info_t, blocks.protect_comm.reserved) == 0x2DCu);
    assert(sizeof(info.blocks.protect_comm.reserved) == 36u);
    assert(offsetof(motor_info_t, blocks.advanced) == 0x300u);
    assert(MOTOR_INFO_PARAM_COUNT == 114u);
    const motor_info_t before = info;
    for (uint16_t pid = 145u; pid <= 147u; ++pid) {
        float value = 25.0f;
        uint8_t type = 0u, length = 0u;
        assert(motor_info_dispatch_write(pid, &info, (const uint8_t *)&value, 4u) != 0);
        assert(motor_info_dispatch_read(pid, &info, (uint8_t *)&value, &type, &length) != 0);
    }
    assert(memcmp(&info, &before, sizeof(info)) == 0);
    /* Reserved bytes cannot override the compiled margins, even if a previous
     * trial firmware saved values there. Existing trigger settings still load. */
    const float ignored[] = {30.0f, 0.3f, 3.0f};
    memcpy(info.blocks.protect_comm.reserved, ignored, sizeof(ignored));
    info.blocks.protect_comm.temp_motor_hot_d = 140.0f;
    info.blocks.protect_comm.temp_motor_over_d = 160.0f;
    assert(motor_info_validate(&info) == 0);
    motor_profile_sync_fault_cfg_reload(&info);
    slow(140.1f, 25.0f, 0.0f, 1u);
    assert(active(FAULT_IDX_WINDING_HOT) && fault_mgr_get_derate() == 1.0f);
    slow(119.9f, 25.0f, 0.0f, 1u);
    assert(!active(FAULT_IDX_WINDING_HOT) && fault_mgr_get_derate() == 1.0f);
    puts("PASS macro-only margins: motor_info stays 114 fields/1024 bytes, 36-byte reserve and PIDs 145-147 unavailable");
}

static void test_undervoltage_recovery(void)
{
    const float thresholds[] = {15.0f, 36.0f};
    for (unsigned i = 0; i < 2u; ++i) {
        reset();
        param.protection_param.protect_under_voltage = thresholds[i];
        const float recovery = thresholds[i] + 9.6f;
        sys.motor.fb.bus_voltage = thresholds[i] - 0.1f;
        fault_mgr_poll_fast();
        assert(!active(FAULT_IDX_VBUS_UNDER)); /* Initial IDLE is not armed. */
        top_fsm_switch(&sys, TOP_FSM_READY);
        fault_mgr_poll_fast();
        assert(active(FAULT_IDX_VBUS_UNDER) && sys.top_state == TOP_FSM_FAULT);
        sys.motor.fb.bus_voltage = thresholds[i] + 1.0f;
        fault_mgr_poll_fast();
        process_ctrl_cmd(&sys, CONTROL_MODE_CLEAR_FAULT);
        assert(active(FAULT_IDX_VBUS_UNDER) && sys.top_state == TOP_FSM_FAULT);
        sys.motor.fb.bus_voltage = recovery;
        fault_mgr_poll_fast();
        process_ctrl_cmd(&sys, CONTROL_MODE_CLEAR_FAULT);
        assert(active(FAULT_IDX_VBUS_UNDER)); /* Equal to recovery is not enough. */
        sys.motor.fb.bus_voltage = recovery + 0.1f;
        fault_mgr_poll_fast();
        assert(active(FAULT_IDX_VBUS_UNDER) && sys.top_state == TOP_FSM_FAULT);
        /* Guard the latest feedback too, including a dip between detector ticks. */
        const float unsafe[] = {recovery - 0.1f, 0.0f, NAN, INFINITY, -INFINITY};
        for (unsigned j = 0; j < sizeof(unsafe) / sizeof(unsafe[0]); ++j) {
            sys.motor.fb.bus_voltage = unsafe[j];
            fault_mgr_clear(FAULT_CLEAR_LATCHED);
            assert(active(FAULT_IDX_VBUS_UNDER));
        }
        sys.motor.fb.bus_voltage = recovery + 0.1f;
        process_ctrl_cmd(&sys, CONTROL_MODE_CLEAR_FAULT);
        assert(sys.top_state == TOP_FSM_IDLE && !active(FAULT_IDX_VBUS_UNDER));
        top_fsm_switch(&sys, TOP_FSM_READY);
        sys.motor.fb.bus_voltage = thresholds[i] + 1.0f;
        fault_mgr_poll_fast();
        assert(!active(FAULT_IDX_VBUS_UNDER)); /* Fresh entry to band is healthy. */
        sys.motor.fb.bus_voltage = thresholds[i] - 0.1f;
        fault_mgr_poll_fast();
        assert(active(FAULT_IDX_VBUS_UNDER)); /* A second true undervoltage trips. */
    }
    puts("PASS undervoltage 48V*20%=9.6V recovery: 15/24.6V and 36/45.6V, manual latch, exact line, invalid/stale samples");
}

#if FAULT_DET_EN_VBUS_MID
static void test_voltage_detector_variant(void)
{
    reset();
    top_fsm_switch(&sys, TOP_FSM_READY);
    sys.motor.fb.bus_voltage = 56.1f;
    fault_mgr_poll_fast();
    assert(active(FAULT_IDX_VBUS_OVER_MID));
    sys.motor.fb.bus_voltage = 54.0f;
    fault_mgr_poll_fast();
    assert(active(FAULT_IDX_VBUS_OVER_MID));
    fault_mgr_clear(FAULT_CLEAR_LATCHED);
    assert(active(FAULT_IDX_VBUS_OVER_MID));
    sys.motor.fb.bus_voltage = 53.9f;
    fault_mgr_poll_fast();
    assert(!active(FAULT_IDX_VBUS_OVER_MID));
    sys.motor.fb.bus_voltage = 16.9f;
    fault_mgr_poll_fast();
    assert(active(FAULT_IDX_VBUS_UNDER_MID));
    sys.motor.fb.bus_voltage = 19.0f;
    fault_mgr_poll_fast();
    assert(active(FAULT_IDX_VBUS_UNDER_MID));
    sys.motor.fb.bus_voltage = g_fault_mgr.cfg.uv_mid_v + 9.6f;
    fault_mgr_poll_fast();
    assert(active(FAULT_IDX_VBUS_UNDER_MID));
    sys.motor.fb.bus_voltage += 0.1f;
    fault_mgr_poll_fast();
    assert(!active(FAULT_IDX_VBUS_UNDER_MID));
    sys.motor.fb.bus_voltage = 57.0f;
    fault_mgr_poll_fast();
    assert(active(FAULT_IDX_VBUS_OVER_MID));
    param.protection_param.protect_enable = 0u;
    fault_mgr_poll_fast();
    assert(!active(FAULT_IDX_VBUS_OVER_MID));
    puts("PASS isolated voltage-detector flag variant: over 56/54V, under 17/26.6V; production remains disabled/reserved");
}
#endif

#if FAULT_DET_EN_SOFT_LIMIT
static void test_soft_limit_warning_variant(void)
{
    reset();
    run_mode(RUN_STATE_POSITION, REF_CTRL_POSITION, 0.0f);
    g_fault_mgr.cfg.soft_limit_min_rad = -1.0f;
    g_fault_mgr.cfg.soft_limit_max_rad = 1.0f;
    for (int sign = -1; sign <= 1; sign += 2) {
        sys.motor.fb.pos = sign * 0.95f;
        fault_mgr_poll_fast();
        assert(active(FAULT_IDX_NEAR_SOFT_LIMIT));
        sys.motor.fb.pos = sign * 0.90f;
        fault_mgr_poll_fast();
        assert(active(FAULT_IDX_NEAR_SOFT_LIMIT));
        sys.motor.fb.pos = sign * 0.89f;
        fault_mgr_poll_fast();
        assert(!active(FAULT_IDX_NEAR_SOFT_LIMIT));
        sys.motor.fb.pos = sign * 0.90f;
        fault_mgr_poll_fast();
        assert(!active(FAULT_IDX_NEAR_SOFT_LIMIT));
    }
    puts("PASS isolated soft-limit warning variant: both directions retain warning until 20% farther inside; production remains disabled/reserved");
}
#endif

static void test_overcurrent_trigger_vector(void)
{
    const float thresholds[] = {30.0f, 40.0f};
    for (unsigned i = 0; i < 2u; ++i) {
        reset();
        param.protection_param.protect_over_current = thresholds[i];
        sys.motor.fb.id = 24.0f;
        sys.motor.fb.iq = -24.0f;
        for (unsigned tick = 0; tick < 100u; ++tick) fault_mgr_poll_fast();
        assert(active(FAULT_IDX_I_OVER_PEAK) == (i == 0u));
        if (i == 0u) {
            assert(fabsf(g_fault_mgr.rec[FAULT_IDX_I_OVER_PEAK].value - sqrtf(1152.0f)) < 0.001f);
            const fault_hist_t *history = fault_mgr_get_history(0u);
            assert(history && history->code == FAULT_I_OVER_PEAK);
            assert(fabsf(history->value - sqrtf(1152.0f)) < 0.001f);
        }
    }
    puts("PASS regular overcurrent stores dq magnitude, not abs(Iq), with PID129=30/40");
}

static void test_algo_detector_enable(void)
{
    for (unsigned enabled = 0; enabled < 2u; ++enabled)
    for (unsigned total = 0; total < 2u; ++total) {
        reset();
        uint64_t mask[3];
        memcpy(mask, g_fault_mgr.cfg.enable_mask, sizeof(mask));
        if (!enabled) mask[0] &= ~(1ULL << 42u);
        fault_mgr_set_enable_mask(mask);
        param.protection_param.protect_enable = total;
        sys.motor.fb.id = NAN;
        fault_detect_diverge(&g_fault_mgr);
        fault_mgr_poll_fast();
        assert(active(FAULT_IDX_ALGO_DIVERGE) ==
               (FAULT_DET_EN_ALGO_DIVERGE && enabled && total));
        if (!(FAULT_DET_EN_ALGO_DIVERGE && enabled && total))
            assert(fault_mgr_history_count() == 0u);
    }
    puts("PASS regular NaN detector obeys compile switch, per-code mask and master protection enable");
}

static void test_cyclic_following_error(void)
{
    reset();
    param.encoder_param.enc_lines = 16384u;
    param.gearbox_param.gear_ratio = 10.0f;
    param.protection_param.protect_pos_error = 1000;
    run_mode(RUN_STATE_CYCLIC_POSITION, REF_CTRL_POSITION, 0.0f);
    sys.motor.ref.pos = 0.02f; /* 1000*2*pi/16384/10 = 0.03835 rad */
    fault_mgr_poll_fast();
    assert(!active(FAULT_IDX_FOLLOW_ERR));
    sys.motor.ref.pos = 0.04f;
    fault_mgr_poll_fast();
    assert(active(FAULT_IDX_FOLLOW_ERR));
    assert(sys.top_state == TOP_FSM_FAULT);
    reset();
    param.encoder_param.enc_lines = 16384u;
    param.gearbox_param.gear_ratio = 10.0f;
    param.protection_param.protect_pos_error = 1000;
    run_mode(RUN_STATE_PVT, REF_CTRL_POSITION, 0);
    param.protection_param.protect_enable = 0u;
    sys.motor.ref.pos = 1.0f;
    fault_mgr_poll_fast();
    assert(!active(FAULT_IDX_FOLLOW_ERR));
    puts("PASS CSP/PVT following error converts encoder counts/gear to output rad and obeys master enable");
}

static void test_phase_sum_unbalance(void)
{
    const fault_meta_t *meta = &fault_meta_table[FAULT_IDX_I_UNBALANCE];
    assert(meta->code == FAULT_I_UNBALANCE);
    assert(FAULT_META_LEVEL(meta) == FAULT_LEVEL_EXCEPTION);
    assert(FAULT_META_ACTION(meta) == FAULT_ACTION_STOP_IDLE);
    assert(FAULT_META_PHASE(meta) == FAULT_PHASE_P1);
    assert(FAULT_META_LEVEL_BIT(meta) == FAULT_BIT_I_UNBALANCE);

    /* 1. Short glitch (<20 beats) does not trip; valid!=7 holds bucket; clean beats drain to 0. */
    reset();
    run_mode(RUN_STATE_CURRENT, REF_CTRL_CURRENT, 10.0f);
    for (unsigned i = 0; i < 19u; ++i)
        fault_mgr_poll_phase_sum(1u, 7u, 1u, 11.5f);
    assert(!active(FAULT_IDX_I_UNBALANCE) && sys.top_state == TOP_FSM_RUN);
    assert(g_fault_mgr.phase_sum_bucket == 38u);
    /* Two-phase reconstruction beats (valid!=7) hold bucket unchanged regardless of rejected flag. */
    fault_mgr_poll_phase_sum(1u, 3u, 1u, 25.0f);
    fault_mgr_poll_phase_sum(1u, 5u, 0u, 0.0f);
    fault_mgr_poll_phase_sum(1u, 0u, 1u, 99.0f);
    assert(g_fault_mgr.phase_sum_bucket == 38u && !active(FAULT_IDX_I_UNBALANCE));
    for (unsigned i = 0; i < 38u; ++i)
        fault_mgr_poll_phase_sum(1u, 7u, 0u, 0.2f);
    assert(g_fault_mgr.phase_sum_bucket == 0u && !active(FAULT_IDX_I_UNBALANCE));

    /* 2. Continuous 20 beats (2ms) trips 0x4201, latches TOP_FSM_FAULT, records signed sum, survives non-RUN reset, clears cleanly. */
    for (unsigned i = 0; i < 20u; ++i)
    {
        usr.sys.info.uptime_ms += 1u;
        fault_mgr_poll_phase_sum(1u, 7u, 1u, -13.25f);
    }
    assert(active(FAULT_IDX_I_UNBALANCE) && sys.top_state == TOP_FSM_FAULT);
    assert(fault_mgr_get_top_fault() == FAULT_I_UNBALANCE);
    assert((fault_mgr_level_active() & (1u << 1)) != 0u);
    assert(fabsf(g_fault_mgr.rec[FAULT_IDX_I_UNBALANCE].value - (-13.25f)) < 1e-4f);
    const fault_hist_t *h = fault_mgr_get_history(0u);
    assert(h != NULL && h->code == FAULT_I_UNBALANCE && fabsf(h->value - (-13.25f)) < 1e-4f);
    /* Non-RUN beat resets leaky bucket to 0 without clearing the STOP_IDLE latch. */
    fault_mgr_poll_phase_sum(0u, 0u, 0u, 0.0f);
    assert(g_fault_mgr.phase_sum_bucket == 0u && active(FAULT_IDX_I_UNBALANCE));
    assert(sys.top_state == TOP_FSM_FAULT);
    unsigned hist_before = fault_mgr_history_count();
    process_ctrl_cmd(&sys, CONTROL_MODE_CLEAR_FAULT);
    assert(sys.top_state == TOP_FSM_IDLE && !active(FAULT_IDX_I_UNBALANCE));
    assert(g_fault_mgr.phase_sum_bucket == 0u && fault_mgr_history_count() == hist_before);

    /* 3. Intermittent single-phase gain failure (2 rejected + 1 clean = 67% duty) still trips. */
    reset();
    run_mode(RUN_STATE_CURRENT, REF_CTRL_CURRENT, 15.0f);
    for (unsigned i = 0; i < 60u && sys.top_state == TOP_FSM_RUN; ++i)
    {
        uint8_t rej = (i % 3u) != 2u ? 1u : 0u;
        fault_mgr_poll_phase_sum(1u, 7u, rej, rej ? 9.5f : 0.1f);
    }
    assert(active(FAULT_IDX_I_UNBALANCE) && sys.top_state == TOP_FSM_FAULT);
    assert(fabsf(g_fault_mgr.rec[FAULT_IDX_I_UNBALANCE].value - 9.5f) < 1e-4f);

    /* 4. Respects protect_enable=0, PID156 bit11 mask, active=0, and non-finite sum_a. */
    reset();
    run_mode(RUN_STATE_CURRENT, REF_CTRL_CURRENT, 10.0f);
    param.protection_param.protect_enable = 0u;
    for (unsigned i = 0; i < 30u; ++i)
        fault_mgr_poll_phase_sum(1u, 7u, 1u, 12.0f);
    assert(!active(FAULT_IDX_I_UNBALANCE) && g_fault_mgr.phase_sum_bucket == 0u);
    param.protection_param.protect_enable = 1u;
    uint64_t masks[3] = {~0ULL, ~0ULL, ~0ULL};
    masks[1] &= ~(1ULL << FAULT_BIT_I_UNBALANCE);
    fault_mgr_set_enable_mask(masks);
    for (unsigned i = 0; i < 30u; ++i)
        fault_mgr_poll_phase_sum(1u, 7u, 1u, 12.0f);
    assert(!active(FAULT_IDX_I_UNBALANCE) && g_fault_mgr.phase_sum_bucket == 0u);
    masks[1] |= (1ULL << FAULT_BIT_I_UNBALANCE);
    fault_mgr_set_enable_mask(masks);
    /* Non-reconstructing mode (active=0) never accumulates. */
    for (unsigned i = 0; i < 30u; ++i)
        fault_mgr_poll_phase_sum(0u, 7u, 1u, 12.0f);
    assert(!active(FAULT_IDX_I_UNBALANCE) && g_fault_mgr.phase_sum_bucket == 0u);
    /* Non-finite sum stores 0.0f safely. */
    for (unsigned i = 0; i < 20u; ++i)
        fault_mgr_poll_phase_sum(1u, 7u, 1u, NAN);
    assert(active(FAULT_IDX_I_UNBALANCE) && g_fault_mgr.rec[FAULT_IDX_I_UNBALANCE].value == 0.0f);

    /* 5. LOG debug policy stays in RUN and drains hysteresis down to 0 before auto-clearing. */
    reset();
    run_mode(RUN_STATE_CURRENT, REF_CTRL_CURRENT, 10.0f);
    g_fault_mgr.cfg.action_policy[1] = FAULT_ACTION_LOG;
    for (unsigned i = 0; i < 20u; ++i)
        fault_mgr_poll_phase_sum(1u, 7u, 1u, 10.0f);
    assert(active(FAULT_IDX_I_UNBALANCE) && sys.top_state == TOP_FSM_RUN);
    for (unsigned i = 0; i < 39u; ++i)
    {
        fault_mgr_poll_phase_sum(1u, 7u, 0u, 0.0f);
        assert(active(FAULT_IDX_I_UNBALANCE));
    }
    fault_mgr_poll_phase_sum(1u, 7u, 0u, 0.0f);
    assert(g_fault_mgr.phase_sum_bucket == 0u && !active(FAULT_IDX_I_UNBALANCE));
    puts("PASS 0x4201 phase-sum unbalance leaky bucket: glitch filter, valid!=7 hold, 2ms/intermittent latch, clear, masks, LOG policy");
}

int main(void)
{
    test_phase_sum_unbalance();
    test_cyclic_following_error();
    test_algo_detector_enable();
    test_overcurrent_trigger_vector();
    test_thermal_bands();
    test_ibus_timing_and_bands();
    test_fault_stop_and_clear();
    test_sensor_masks_and_policy();
    test_macro_configuration();
    test_undervoltage_recovery();
#if FAULT_DET_EN_VBUS_MID
    test_voltage_detector_variant();
#endif
#if FAULT_DET_EN_SOFT_LIMIT
    test_soft_limit_warning_variant();
#endif
    return 0;
}
