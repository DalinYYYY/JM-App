/* Host regression: run_homing_return_zero.py builds the actual mode, state-machine
 * and transition sources. Protocol functions are extracted verbatim into the
 * generated include; hardware, calibration, storage and fault peripherals are
 * stubbed. Feedback follows the reference here; this is not a physical motor test. */
#include "motor_mode.h"
#include "motor_position.h"
#include "system_state.h"
#include "jm_proto.h"
#include "motor_info.h"
#include "calib_mgr.h"
#include "fault_manager.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

typedef struct {
    system_state_t sys;
    motor_position_t position;
    bool position_config_busy;
} host_loop_t;
static host_loop_t s_motor_loop;
static motor_param_t host_param;
static motor_info_t host_info;
static uint32_t host_primask;
static unsigned command_commits;
fault_mgr_t g_fault_mgr;

static host_loop_t *motor_loop_get(void) { return &s_motor_loop; }
static motor_info_t *motor_info_storage_get(void) { return &host_info; }
static void motor_loop_sync_state(host_loop_t *loop) { (void)loop; command_commits++; }
static uint32_t __get_PRIMASK(void) { return host_primask; }
static void __disable_irq(void) { host_primask = 1u; }
static void __set_PRIMASK(uint32_t mask) { host_primask = mask; }
static struct { bool active; } s_pid_debug;
static void app_pid_debug_abort(void) { s_pid_debug.active = false; }
static jm_err_e app_param_save(void) { return JM_ERR_NOT_SUPPORTED; }
#define JM_RATE_CHECK(last_tick, min_ms) (1)

/* Only the active PP configuration and replay metadata are read by set_mode. */
static struct { float value[JM_PROFILE_FIELD_MAX + 1u]; } s_profile_active;
static uint16_t s_profile_revision;
static uint8_t s_profile_pp_valid, s_pp_last_seq_valid, s_pp_last_seq, s_pp_last_flags;
static float s_pp_last_pos;

void calib_mgr_init(struct dev_motor *m, motor_param_t *p, float dt)
{ (void)m; (void)p; (void)dt; }
bool calib_mgr_start(uint8_t level, uint8_t submode)
{ (void)level; (void)submode; return false; }
calib_status_t calib_mgr_get_status(void) { calib_status_t result = {0}; return result; }
calib_state_e calib_mgr_poll(void) { return CALIB_STATE_IDLE; }
void calib_mgr_abort(void) {}
void fault_mgr_attach(struct system_state_s *sys) { (void)sys; }
void fault_mgr_poll_fast(void) {}
void fault_detect_diverge(fault_mgr_t *fm) { (void)fm; }
void fault_mgr_sync_compat(struct system_state_s *sys) { (void)sys; }
void fault_mgr_clear(uint8_t flags) { (void)flags; }
uint8_t fault_mgr_deny_enable(void) { return 0u; }
uint8_t fault_mgr_ramp_stop_active(void) { return 0u; }
uint8_t cogging_comp_get_write_state(void) { return 0u; }
void dev_dwt_counter_start(uint8_t slot) { (void)slot; }
void dev_dwt_counter_stop(uint8_t slot) { (void)slot; }

#include "homing_protocol_under_test.inc"

static int near(float a, float b) { return fabsf(a - b) < 2.0e-5f; }

static void init(float joint_position)
{
    memset(&s_motor_loop, 0, sizeof(s_motor_loop));
    memset(&host_param, 0, sizeof(host_param));
    memset(&host_info, 0, sizeof(host_info));
    memset(&s_profile_active, 0, sizeof(s_profile_active));
    host_param.gearbox_param.gear_ratio = 10.0f;
    host_param.motor_base.max_speed = 380.0f;
    host_info.blocks.advanced.homing_speed = 0.4f;
    host_info.blocks.device.device_zero = 0.12f;
    host_info.blocks.motor_calib.is_calibrated = 1u;
    s_profile_revision = 0u;
    s_profile_pp_valid = s_pp_last_seq_valid = 0u;
    host_primask = command_commits = 0u;
    system_state_init(&s_motor_loop.sys, NULL, &host_param, 0.001f);
    g_run_state_trans_count = 40u;
    s_motor_loop.position.ready = s_motor_loop.position.valid = true;
    s_motor_loop.sys.motor.fb.pos = joint_position;
    process_ctrl_cmd(&s_motor_loop.sys, CONTROL_MODE_ENABLE);
    assert(s_motor_loop.sys.top_state == TOP_FSM_READY);
}

static jm_err_e home(void)
{
    const uint8_t payload[] = {0u};
    return app_set_mode(JM_CMD_HOMING, payload, sizeof(payload));
}

static void follow_reference(void)
{
    motor_ctrl_t *ctrl = &s_motor_loop.sys.motor;
    ctrl->fb.pos = ctrl->ref.pos;
    ctrl->fb.vel = ctrl->ref.vel_ff;
}

static void test_protocol_and_stale_targets(void)
{
    init(1.7f);
    motor_ctrl_t *ctrl = &s_motor_loop.sys.motor;
    ctrl->cmd.pos = 8.0f;
    ctrl->cmd.vel_ff = 3.0f;
    ctrl->cmd.torque_ff = 4.0f;
    ctrl->cmd.pp_flags = JM_PP_FLAG_RELATIVE | JM_PP_FLAG_S_CURVE;
    ctrl->pp.active = 1u;
    ctrl->pp.target = 50.0f;
    s_pp_last_seq_valid = 1u;
    assert(home() == JM_ERR_OK);
    assert(s_motor_loop.sys.ctrl_mode == CONTROL_MODE_HOMING);
    assert(ctrl->pp.active == 0u);
    assert(near(ctrl->cmd.pos, 0.0f));
    assert(near(ctrl->cmd.vel, 0.4f));
    assert(near(ctrl->cmd.acc, 1.0f) && near(ctrl->cmd.dec, 1.0f));
    assert(ctrl->cmd.pp_flags == 0u && s_pp_last_seq_valid == 0u);
    assert(near(ctrl->cmd.vel_ff, 0.0f) && near(ctrl->cmd.torque_ff, 0.0f));
    assert(near(host_info.blocks.device.device_zero, 0.12f));
    assert(host_primask == 0u && command_commits == 1u);
    puts("PASS 0x54 method=0 accepted; old target/relative flags/feedforward cleared; zero preserved");
}

static void expect_rejected(jm_err_e expected, const uint8_t *payload, uint16_t length)
{
    motor_cmd_t before = s_motor_loop.sys.motor.cmd;
    unsigned before_commits = command_commits;
    assert(app_set_mode(JM_CMD_HOMING, payload, length) == expected);
    assert(memcmp(&before, &s_motor_loop.sys.motor.cmd, sizeof(before)) == 0);
    assert(command_commits == before_commits && host_primask == 0u);
}

static void test_rejections(void)
{
    const uint8_t zero[] = {0u}, unknown[] = {1u}, extra[] = {0u, 0u};
    init(1.0f);
    expect_rejected(JM_ERR_LENGTH, NULL, 0u);
    expect_rejected(JM_ERR_LENGTH, NULL, 1u);
    expect_rejected(JM_ERR_LENGTH, extra, 2u);
    expect_rejected(JM_ERR_NOT_SUPPORTED, unknown, 1u);
    s_motor_loop.position.valid = false;
    expect_rejected(JM_ERR_STATE_DENY, zero, 1u);
    s_motor_loop.position.valid = true;
    s_motor_loop.position_config_busy = true;
    expect_rejected(JM_ERR_BUSY, zero, 1u);
    s_motor_loop.position_config_busy = false;
    s_motor_loop.sys.top_state = TOP_FSM_IDLE;
    expect_rejected(JM_ERR_STATE_DENY, zero, 1u);
    s_motor_loop.sys.top_state = TOP_FSM_READY;
    host_info.blocks.advanced.homing_speed = NAN;
    expect_rejected(JM_ERR_OUT_OF_RANGE, zero, 1u);
    host_info.blocks.advanced.homing_speed = 0.0f;
    expect_rejected(JM_ERR_OUT_OF_RANGE, zero, 1u);
    puts("PASS malformed/unsupported/state/busy/invalid-speed requests leave command unchanged");
}

static void test_gear_limit_and_profile_config(void)
{
    init(2.0f);
    host_info.blocks.advanced.homing_speed = 100.0f;
    s_profile_pp_valid = 1u;
    s_profile_active.value[JM_PROFILE_PP_ACC] = 2.5f;
    s_profile_active.value[JM_PROFILE_PP_DEC] = 3.5f;
    assert(home() == JM_ERR_OK);
    assert(near(s_motor_loop.sys.motor.cmd.vel, 38.0f));
    assert(near(s_motor_loop.sys.motor.cmd.acc, 2.5f));
    assert(near(s_motor_loop.sys.motor.cmd.dec, 3.5f));
    puts("PASS G=10 caps output speed to 380/10; committed PP acceleration/deceleration used");
}

static void test_motion(float start)
{
    init(start);
    assert(home() == JM_ERR_OK);
    motor_ctrl_t *ctrl = &s_motor_loop.sys.motor;
    unsigned steps;
    for (steps = 0u; steps < 15000u; steps++)
    {
        transition_mgr_step(&s_motor_loop.sys.trans_mgr, &s_motor_loop.sys);
        follow_reference();
        assert(fabsf(ctrl->pp.vel) <= 0.40001f);
        if (ctrl->run_state == RUN_STATE_HOMING && near(ctrl->ref.pos, 0.0f) &&
            near(ctrl->ref.vel_ff, 0.0f))
            break;
    }
    assert(steps < 15000u);
    assert(ctrl->ref.ctrl_type == REF_CTRL_POSITION && near(ctrl->pp.target, 0.0f));
    assert(near(host_info.blocks.device.device_zero, 0.12f));
    ctrl->fb.pos = 0.15f; /* 扰动不能把固定零目标改为实时反馈位置。 */
    transition_mgr_step(&s_motor_loop.sys.trans_mgr, &s_motor_loop.sys);
    assert(near(ctrl->ref.pos, 0.0f));
    printf("PASS starts at %.1f rad, reaches and holds output zero in %u host steps\n", start, steps + 1u);
}

static void test_mode_entry_and_stop(void)
{
    init(2.0f);
    s_motor_loop.sys.trans_mgr.smooth_cfg.pos_thresh = 0.0f;
    assert(home() == JM_ERR_OK);
    for (unsigned i = 0u; i < 40u; i++)
    {
        transition_mgr_step(&s_motor_loop.sys.trans_mgr, &s_motor_loop.sys);
        follow_reference();
    }
    assert(s_motor_loop.sys.motor.run_state == RUN_STATE_HOMING);
    for (unsigned i = 0u; i < 200u; i++)
    {
        transition_mgr_step(&s_motor_loop.sys.trans_mgr, &s_motor_loop.sys);
        follow_reference();
    }
    assert(app_set_mode(JM_CMD_STOP, NULL, 0u) == JM_ERR_OK);
    assert(s_motor_loop.sys.trans_mgr.stop_pending);
    for (unsigned i = 0u; i < 2000u && s_motor_loop.sys.top_state == TOP_FSM_RUN; i++)
    {
        transition_mgr_step(&s_motor_loop.sys.trans_mgr, &s_motor_loop.sys);
        follow_reference();
    }
    assert(s_motor_loop.sys.top_state == TOP_FSM_READY);
    assert(s_motor_loop.sys.motor.pp.target > 1.0f); /* STOP 取消回零而不是继续奔向 0。 */
    assert(home() == JM_ERR_OK);
    assert(s_motor_loop.sys.motor.pp.active == 0u);
    puts("PASS dynamic mode entry completes; STOP interrupts return; re-entry replans");
}

static void test_saved_zero_geometry(void)
{
    motor_position_t position;
    motor_position_init(&position, 10.0f, 0.12f, true);
    motor_position_update(&position, 0.0f, 3.2f, 0.0f, true);
    assert(near(position.pos, 0.2f));
    /* 输出坐标 0 对应原始电机角 G*device_zero，而不是编码器角 0。 */
    motor_position_update(&position, -2.0f, 1.2f, 0.0f, true);
    assert(near(position.pos, 0.0f) && near(position.raw_motor, 1.2f));
    assert(near(position.zero, 0.12f) && position.saved);
    puts("PASS output zero uses saved offset at G=10; motor angle is not reset to zero");
}

int main(void)
{
    test_protocol_and_stale_targets();
    test_rejections();
    test_gear_limit_and_profile_config();
    test_motion(1.7f);
    test_motion(-1.7f);
    test_motion(0.0f);
    test_mode_entry_and_stop();
    test_saved_zero_geometry();
    puts("ALL HOMING HOST REGRESSIONS PASSED (peripheral stubs, no physical plant)");
    return 0;
}
