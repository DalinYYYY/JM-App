/* Host regression: run_homing_return_zero.py builds the actual mode, state-machine
 * and transition sources. Protocol functions are extracted verbatim into the
 * generated include; hardware, calibration, storage and fault peripherals are
 * stubbed. Reference tests use ideal feedback; the ISR test also exercises real
 * quantized encoder/PLL/multiturn feedback with an approximate mechanical plant.
 * Neither replaces a physical motor test. */
#include "motor_mode.h"
#include "motor_position.h"
#include "system_state.h"
#include "jm_proto.h"
#include "motor_info.h"
#include "calib_mgr.h"
#include "fault_manager.h"
#include "cascade_control.h"
#include "motor_loop_config.h"
#include "friction_comp.h"
#include "cogging_comp.h"
#include "runtime_param.h"
#include "motion_param.h"
#include "multiturn_counter.h"
#include "motor_profile.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

typedef struct {
    float mechanical_angle;
    void (*update)(void *);
    uint16_t (*get_err_cnt)(void *);
    uint8_t (*get_health)(void *);
} host_encoder_t;
typedef struct { struct { float d, q; } i_dq; void (*clarke)(void *); void (*park)(void *); } host_foc_t;
typedef struct { void (*update)(void *); } host_phase_t;
typedef struct { void (*set_3pwm)(void *, int, int, int); } host_bridge_t;
typedef struct { float dt; } host_current_t;
typedef struct {
    system_state_t sys;
    motor_position_t position;
    bool position_config_busy;
    unsigned sched_cnt;
    cascade_ctrl_t cascade;
    cascade_out_t out;
    host_current_t current;
    struct {
        host_encoder_t encoder;
        motion_param_t motor_param;
        multiturn_t multiturn;
        host_foc_t foc;
        host_phase_t phase_current;
        host_bridge_t half_bridge;
    } motor;
} host_loop_t;
typedef host_loop_t motor_loop_t;
static host_loop_t s_motor_loop;
sys_data_t usr;
static double plant_pos, plant_vel, plant_iq;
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
void cogging_comp_get_diagnostics(cogging_comp_diag_t *diag, uint8_t enable, float gain)
{ (void)enable; (void)gain; memset(diag, 0, sizeof(*diag)); }
float fault_mgr_get_derate(void) { return 1.0f; }
fault_cfg_t *fault_mgr_get_cfg(void) { static fault_cfg_t cfg; return &cfg; }
void fault_mgr_set_enable_mask(const uint64_t mask[3]) { (void)mask; }
float friction_comp_current(float kt, float coulomb, float viscous, float vel)
{ (void)kt; (void)coulomb; (void)viscous; (void)vel; return 0.0f; }
float cogging_comp_current(float angle, uint8_t enable, float gain)
{ (void)angle; (void)enable; (void)gain; return 0.0f; }
void dev_dwt_counter_start(uint8_t slot) { (void)slot; }
void dev_dwt_counter_stop(uint8_t slot) { (void)slot; }
void fault_mgr_clamp_pos(float *pos) { (void)pos; }

static void host_encoder_update(void *opaque)
{
    host_encoder_t *encoder = opaque;
    double phase = plant_pos / 6.283185307179586;
    phase -= floor(phase);
    phase = floor(phase * 16384.0) / 16384.0;
    encoder->mechanical_angle = (float)(phase * 360.0);
}
static void host_noop(void *opaque) { (void)opaque; }
static void host_pwm(void *opaque, int a, int b, int c)
{ (void)opaque; (void)a; (void)b; (void)c; }
static void cur_loop_reset(host_current_t *current) { (void)current; }
static void cur_loop_run(host_current_t *current, const motor_ref_t *ref, const cascade_out_t *out)
{
    /* Approximate current response/mechanics, not the physical FOC/PWM chain.
     * Kt/J come from the supplied QH8919 V1.14 configuration. Friction and
     * current response are assumed, so this test cannot validate board stability. */
    (void)ref;
    double dt = current->dt;
    plant_iq += (1.0 - exp(-dt / 0.0002)) * (out->iq_ref - plant_iq);
    double friction = 0.0002 * plant_vel + 0.025 * tanh(plant_vel / 0.1);
    plant_vel += (0.0874096 * plant_iq - friction) / 0.000260139 * dt;
    plant_pos += plant_vel * dt;
    s_motor_loop.motor.foc.i_dq.q = (float)plant_iq;
}

#include "homing_protocol_under_test.inc"

static int near(float a, float b) { return fabsf(a - b) < 2.0e-5f; }

static void init(float joint_position)
{
    memset(&s_motor_loop, 0, sizeof(s_motor_loop));
    assert(motor_param_init(&host_param) == 0);
    motor_profile_apply_param(&host_param);
    memset(&host_info, 0, sizeof(host_info));
    host_info.blocks.control.vff = 1.0f;
    motor_profile_sync_control_to_param(&host_param, &host_info);
    memset(&s_profile_active, 0, sizeof(s_profile_active));
    host_param.gearbox_param.gear_ratio = 10.0f;
    host_param.motor_base.max_speed = 380.0f;
    host_param.motor_base.peak_current = 20.0f;
    host_param.motor_base.kt = 0.5f;
    host_param.position_loop.position_kp = 10.0f;
    host_param.position_loop.speed_kp = 0.08f;
    host_param.position_loop.speed_ki = 0.8f;
    host_param.position_loop.speed_integral_limit = 20.0f;
    motor_pid_profile_init(&host_param);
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

static void test_feedforward_config_loading(void)
{
    motor_param_t param;
    motor_info_t info = {0};
    assert(motor_param_init(&param) == 0);
    motor_profile_apply_param(&param);
    assert(near(param.position_loop.velocity_ff_gain, 1.0f));
    motor_profile_apply_info_default(&info);
    assert(near(info.blocks.control.vff, 1.0f));

    /* 真实裁剪启动链路，不再直接给运行期速度前馈手工赋值。 */
    assert(motor_param_init(&param) == 0);
    motor_profile_apply_param(&param);
    info.blocks.control.vff = 0.75f;
    motor_profile_sync_to_param(&param, &info);
    assert(near(param.position_loop.velocity_ff_gain, 0.75f));
    info.blocks.control.vff = 0.0f; /* 显式关闭须保留，不能零值 fallback。 */
    motor_profile_sync_control_to_param(&param, &info);
    assert(near(param.position_loop.velocity_ff_gain, 0.0f));
    info.blocks.control.vff = 1.0f;
    motor_profile_sync_control_to_param(&param, &info);
    assert(near(param.position_loop.velocity_ff_gain, 1.0f));
    puts("PASS zero-default startup / persisted vff / runtime sync / explicit vff=0 preserved");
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

static void test_moving_position_deadband(void)
{
    init(1.0f);
    cascade_ctrl_t cascade;
    cascade_out_t out;
    cascade_fb_t fb = {.pos = 1.0f};
    motor_ref_t ref = {.ctrl_type = REF_CTRL_POSITION,
        .pos_profile = MOTOR_PID_PROFILE_POSITION, .vel_profile = MOTOR_PID_PROFILE_VELOCITY};
    cascade_control_init(&cascade, &host_param, 0.001f, 0.0005f);
    cascade_control_run(&cascade, &ref, &fb, &out);
    const float errors[] = {0.0f, 0.001f, -0.004f, 0.006f, -0.015f, 0.021f};
    for (int direction = -1; direction <= 1; direction += 2)
    {
        cascade.pos_in_deadband = 1u;
        cascade.pid_vel.integral = 0.6f;
        ref.vel_ff = (float)direction * 3.0f;
        for (unsigned i = 0u; i < sizeof(errors) / sizeof(errors[0]); i++)
        {
            ref.pos = fb.pos + errors[i];
            cascade_control_run_position(&cascade, &ref, &fb);
            assert(fabsf(cascade.vel_setpoint - (ref.vel_ff + 10.0f * errors[i])) < 2.0e-5f);
            assert(cascade.pos_in_deadband == 0u);
            assert(near(cascade.pid_vel.integral, 0.6f));
        }
    }
    ref.pos = fb.pos;
    ref.vel_ff = 0.0f;
    ref.accel = -1.0f; /* 换向零速拍仍然处于运动轨迹。 */
    cascade_control_run_position(&cascade, &ref, &fb);
    assert(cascade.pos_in_deadband == 0u && near(cascade.pid_vel.integral, 0.6f));
    ref.accel = 0.0f;
    ref.pos = fb.pos + 0.001f;
    cascade_control_run_position(&cascade, &ref, &fb);
    assert(cascade.pos_in_deadband == 1u && near(cascade.vel_setpoint, 0.0f));
    assert(near(cascade.pid_vel.integral, 0.594f));
    ref.pos = fb.pos + 0.01f;
    cascade_control_run_position(&cascade, &ref, &fb);
    assert(cascade.pos_in_deadband == 1u && near(cascade.vel_setpoint, 0.0f));
    ref.pos = fb.pos + 0.021f;
    cascade_control_run_position(&cascade, &ref, &fb);
    assert(cascade.pos_in_deadband == 0u && fabsf(cascade.vel_setpoint - 0.21f) < 2.0e-5f);
    puts("PASS moving references retain feedforward through deadband; stationary hysteresis/leak preserved");
}

static void test_cascade_entry_order(void)
{
    for (unsigned pos_first = 0u; pos_first <= 1u; pos_first++)
    {
        init(1.0f);
        cascade_ctrl_t cascade;
        cascade_out_t out;
        cascade_fb_t fb = {.pos = 1.0f, .vel = 1.0f, .iq = 0.1f};
        motor_ref_t ref = {.ctrl_type = REF_CTRL_VELOCITY, .vel = 1.0f,
            .pos_profile = MOTOR_PID_PROFILE_POSITION, .vel_profile = MOTOR_PID_PROFILE_VELOCITY};
        cascade_control_init(&cascade, &host_param, 0.001f, 0.0005f);
        cascade_control_run(&cascade, &ref, &fb, &out);
        cascade.pid_vel.integral = 0.37f;
        cascade.pos_in_deadband = 1u;
        ref.ctrl_type = REF_CTRL_POSITION;
        ref.pos = fb.pos + 0.001f;
        ref.vel_ff = 1.2f;
        if (!pos_first)
        {
            cascade_control_run(&cascade, &ref, &fb, &out);
            assert(near(cascade.vel_setpoint, fb.vel));
            assert(near(cascade.pid_vel.integral, 0.37f));
        }
        cascade_control_run_position(&cascade, &ref, &fb);
        assert(fabsf(cascade.vel_setpoint - 1.21f) < 2.0e-5f);
        cascade_control_run(&cascade, &ref, &fb, &out);
        assert(fabsf(cascade.vel_setpoint - 1.21f) < 2.0e-5f);
        assert(fabsf(cascade.pid_vel.integral - (0.37f + 0.8f * 0.21f * 0.0005f)) < 2.0e-5f);
        cascade_control_reset(&cascade);
        assert(cascade.last_ctrl_type == REF_CTRL_IDLE);
    }
    /* 带积分的位置 PID 只预装载前馈之外的速度，避免初速被叠加两次。 */
    init(1.0f);
    s_motor_pid_profiles[MOTOR_PID_PROFILE_POSITION].param.ki = 1.0f;
    s_motor_pid_profiles[MOTOR_PID_PROFILE_POSITION].param.integral_limit = 10.0f;
    cascade_ctrl_t cascade;
    cascade_fb_t fb = {.pos = 1.0f, .vel = 2.0f};
    motor_ref_t ref = {.ctrl_type = REF_CTRL_POSITION, .pos = 1.0f, .vel_ff = 2.0f,
        .pos_profile = MOTOR_PID_PROFILE_POSITION, .vel_profile = MOTOR_PID_PROFILE_VELOCITY};
    cascade_control_init(&cascade, &host_param, 0.001f, 0.0005f);
    cascade_control_run_position(&cascade, &ref, &fb);
    assert(near(cascade.vel_setpoint, 2.0f) && near(cascade.pid_pos.integral, 0.0f));
    puts("PASS both staggered entry orders preserve position output and existing velocity PI");
}

static void test_velocity_to_homing(float start, float velocity, float ratio, unsigned phase, float pos_kp)
{
    init(start);
    host_param.position_loop.position_kp = pos_kp;
    motor_pid_profile_init(&host_param);
    motor_ctrl_t *ctrl = &s_motor_loop.sys.motor;
    cascade_ctrl_t cascade;
    cascade_out_t out;
    host_param.gearbox_param.gear_ratio = ratio;
    host_info.blocks.advanced.homing_speed = 5.0f;
    ctrl->dt = s_motor_loop.sys.trans_mgr.dt = 0.0001f;
    s_motor_loop.sys.top_state = TOP_FSM_RUN;
    s_motor_loop.sys.ctrl_mode = CONTROL_MODE_VELOCITY;
    ctrl->run_state = RUN_STATE_VELOCITY;
    ctrl->fb.vel = ctrl->ref.vel = velocity;
    ctrl->ref.ctrl_type = REF_CTRL_VELOCITY;
    s_motor_loop.sys.trans_mgr.trans.state = TRANSITION_IDLE;
    cascade_control_init(&cascade, &host_param, 0.001f, 0.0005f);
    cascade_fb_t fb = {.pos = start * ratio, .vel = velocity * ratio};
    motor_ref_t initial_ref = ctrl->ref;
    initial_ref.vel *= ratio;
    cascade_control_run(&cascade, &initial_ref, &fb, &out);
    assert(home() == JM_ERR_OK);
    float prev_vel = velocity, prev_pos = start, prev_setpoint = velocity;
    float max_jump = 0.0f, max_moving_jump = 0.0f;
    unsigned i, vel_ticks = 0u, hold_ticks = 0u;
    for (i = 0u; i < 200000u; i++)
    {
        unsigned beat = (i + phase) % MOTOR_LOOP_POS_DIV;
        if (beat == MOTOR_SCHED_POS_BEAT)
        {
            ctrl->fb.pos = prev_pos; /* 按真实位置环节拍保持反馈。 */
            fb.pos = prev_pos * ratio;
        }
        ctrl->fb.vel = prev_vel;
        fb.vel = prev_vel * ratio;
        transition_mgr_step(&s_motor_loop.sys.trans_mgr, &s_motor_loop.sys);
        assert(fabsf(ctrl->ref.pos - ctrl->pp.pos) < 2.0e-5f);
        assert(fabsf(ctrl->ref.vel_ff - ctrl->pp.vel) < 2.0e-5f);
        bool arrived = near(ctrl->ref.pos, 0.0f) && near(ctrl->ref.vel_ff, 0.0f);
        if (!arrived)
            assert(fabsf(ctrl->ref.vel_ff - prev_vel) <= 0.00011f);
        else
            assert(fabsf(ctrl->ref.vel_ff - prev_vel) < 0.2f); /* 已有终点吸附，不冒充连续制动。 */
        motor_ref_t motor_ref = ctrl->ref;
        motor_ref.pos *= ratio;
        motor_ref.vel_ff *= ratio;
        motor_ref.accel *= ratio;
        if (beat == MOTOR_SCHED_POS_BEAT)
            cascade_control_run_position(&cascade, &motor_ref, &fb);
        if (beat == 0u || beat == MOTOR_LOOP_VEL_DIV)
        {
            cascade_control_run(&cascade, &motor_ref, &fb, &out);
            float setpoint = cascade.vel_setpoint / ratio;
            float jump = fabsf(setpoint - prev_setpoint);
            if (jump > max_jump) max_jump = jump;
            if (!arrived)
            {
                if (jump > max_moving_jump) max_moving_jump = jump;
                assert(jump < 0.08f); /* 运动参考禁止因位置死区归零。 */
            }
            else
                assert(jump < 0.2f);
            prev_setpoint = setpoint;
            vel_ticks++;
        }
        prev_pos = ctrl->ref.pos;
        prev_vel = ctrl->ref.vel_ff; /* 理想跟踪，仅验证参考链，不模拟物理电机。 */
        hold_ticks = arrived ? hold_ticks + 1u : 0u;
        if (i > 100u && hold_ticks >= 20u && ctrl->run_state == RUN_STATE_HOMING)
            break;
    }
    assert(i < 200000u && vel_ticks > 0u);
    printf("PASS VEL->HOMING start=%g v=%g G=%g phase=%u; moving max step=%.6f, incl. endpoint=%.6f rad/s\n",
        start, velocity, ratio, phase, max_moving_jump, max_jump);
}

static void test_noisy_velocity_entry(void)
{
    init(13.0f);
    cascade_ctrl_t cascade;
    cascade_out_t out;
    cascade_fb_t fb = {.pos = 13.0f, .vel = 1.0f};
    motor_ctrl_t *ctrl = &s_motor_loop.sys.motor;
    ctrl->run_state = RUN_STATE_VELOCITY;
    ctrl->ref.ctrl_type = REF_CTRL_VELOCITY;
    ctrl->ref.vel = 1.0f;
    ctrl->fb.vel = 1.8f;
    cascade_control_init(&cascade, &host_param, 0.001f, 0.0005f);
    cascade_control_run(&cascade, &ctrl->ref, &fb, &out);
    s_motor_loop.sys.top_state = TOP_FSM_RUN;
    s_motor_loop.sys.ctrl_mode = CONTROL_MODE_VELOCITY;
    s_motor_loop.sys.trans_mgr.trans.state = TRANSITION_IDLE;
    assert(home() == JM_ERR_OK);
    transition_mgr_step(&s_motor_loop.sys.trans_mgr, &s_motor_loop.sys);
    assert(near(ctrl->ref.vel_ff, 0.999f));
    assert(near(ctrl->ref.accel, -1.0f));
    fb.vel = 1.8f;
    cascade_control_run(&cascade, &ctrl->ref, &fb, &out);
    assert(near(cascade.vel_setpoint, 1.0f)); /* 位置拍之前也不拿噪声重置目标。 */
    cascade_control_run_position(&cascade, &ctrl->ref, &fb);
    assert(fabsf(cascade.vel_setpoint - 1.0f) < 0.02f);
    puts("PASS velocity entry continues applied 1 rad/s reference despite 1.8 rad/s feedback sample");
}

/* Same 10 kHz ISR and 2/1 kHz velocity/position scheduling as the board. */
static void test_homing_with_encoder_feedback(unsigned phase, float direction)
{
    init(22.0f * direction);
    host_param.motor_base.kt = 0.0874096f;
    host_param.motor_base.peak_current = 30.0f;
    host_param.position_loop.speed_kp = 0.2f;
    host_param.position_loop.speed_ki = 6.0f;
    host_param.position_loop.speed_integral_limit = 45.0f;
    motor_pid_profile_init(&host_param);
    host_info.blocks.advanced.homing_speed = 10.0f;
    host_info.blocks.device.device_zero = 3.594f;
    host_info.blocks.advanced.softstart_valid = 1u;
    host_info.blocks.advanced.softstart_enable = 1u;
    host_info.blocks.advanced.softstart_shape = 1u;
    host_info.blocks.advanced.softstart_duration = 500u;
    host_info.blocks.advanced.softstart_pos_rate = 3.0f;
    host_info.blocks.advanced.softstart_vel_rate = 10.0f;
    host_loop_t *m = &s_motor_loop;
    const float ratio = 10.0f;
    plant_pos = (22.0 * direction + 3.594) * ratio;
    plant_vel = direction * ratio;
    plant_iq = 0.3 * direction;
    m->motor.encoder.update = host_encoder_update;
    m->motor.phase_current.update = host_noop;
    m->motor.foc.clarke = m->motor.foc.park = host_noop;
    m->motor.half_bridge.set_3pwm = host_pwm;
    host_encoder_update(&m->motor.encoder);
    motion_param_config_t mc = {.poles=14, .update_freq_hz=2000,
        .slide_window_size=10, .vel_method=VEL_METHOD_PLL};
    motion_param_init_cfg(&m->motor.motor_param, &mc);
    m->motor.motor_param.vel_initialized = true;
    m->motor.motor_param.pll_theta = m->motor.encoder.mechanical_angle;
    m->motor.motor_param.pll_omega = (float)(plant_vel * 57.2957795131);
    multiturn_config_t mtc = {.mode=MULTITURN_MODE_SOFT, .settle_ticks=1};
    multiturn_init(&m->motor.multiturn, &mtc);
    m->motor.multiturn.pos_settle_ticks = 1;
    m->motor.multiturn.position = (float)plant_pos;
    m->motor.multiturn.last_single_rad = m->motor.encoder.mechanical_angle * 0.01745329252f;
    motor_position_init(&m->position, ratio, 3.594f, true);
    m->position.ready = m->position.valid = true;
    cascade_control_init(&m->cascade, &host_param, 0.001f, 0.0005f);
    m->current.dt = m->sys.motor.dt = m->sys.trans_mgr.dt = 0.0001f;
    m->sys.top_state = TOP_FSM_RUN;
    m->sys.ctrl_mode = CONTROL_MODE_VELOCITY;
    m->sys.motor.run_state = RUN_STATE_VELOCITY;
    m->sys.motor.cmd.vel = direction;
    m->sys.motor.ref.ctrl_type = REF_CTRL_VELOCITY;
    m->sys.trans_mgr.trans.state = TRANSITION_IDLE;
    transition_mgr_apply_softstart(&m->sys.trans_mgr, &host_info);
    g_run_state_trans_count = 500u;
    for (unsigned i=0; i<40000u + phase; i++) motor_loop_isr();
    float old_setpoint = m->cascade.vel_setpoint / ratio;
    assert(near(old_setpoint, direction));
    assert(home() == JM_ERR_OK);
    float max_jump = 0.0f;
    for (unsigned i=0; i<160000u; i++)
    {
        motor_loop_isr();
        float sp = m->cascade.vel_setpoint / ratio;
        if (i < 500u)
            assert(sp * direction > 0.90f && sp * direction < 1.02f);
        if (m->sys.motor.pp.vel != 0.0f)
        {
            float jump = fabsf(sp - old_setpoint);
            if (jump > max_jump) max_jump = jump;
            assert(jump < 0.02f);
        }
        old_setpoint = sp;
    }
    assert(fabsf(m->position.pos) < 0.001f && fabsf(m->position.vel) < 0.01f);
    printf("PASS QH8919 G=10 encoder/PLL/ISR simulation direction=%g phase=%u; moving max step=%.6f rad/s\n",
        direction, phase, max_jump);
}

int main(int argc, char **argv)
{
    setvbuf(stdout, NULL, _IONBF, 0);
    /* 允许单独执行新回归，以验证每个问题在修复前确实失败。 */
    if (argc == 2)
    {
        if (strcmp(argv[1], "deadband") == 0) test_moving_position_deadband();
        else if (strcmp(argv[1], "entry") == 0) test_cascade_entry_order();
        else if (strcmp(argv[1], "switch") == 0) test_velocity_to_homing(21.0f, 2.0f, 1.0f, 4u, 10.0f);
        else if (strcmp(argv[1], "noise") == 0) test_noisy_velocity_entry();
        else if (strcmp(argv[1], "feedback") == 0) test_homing_with_encoder_feedback(0u, 1.0f);
        else if (strcmp(argv[1], "config") == 0) test_feedforward_config_loading();
        else return 2;
        return 0;
    }
    test_protocol_and_stale_targets();
    test_rejections();
    test_gear_limit_and_profile_config();
    test_motion(1.7f);
    test_motion(-1.7f);
    test_motion(0.0f);
    test_mode_entry_and_stop();
    test_saved_zero_geometry();
    test_moving_position_deadband();
    test_cascade_entry_order();
    test_noisy_velocity_entry();
    test_feedforward_config_loading();
    for (unsigned phase = 0u; phase < MOTOR_LOOP_POS_DIV; phase++)
    {
        test_velocity_to_homing(21.0f, 2.0f, 1.0f, phase, 10.0f);
        test_velocity_to_homing(-13.0f, -1.0f, 10.0f, phase, 10.0f);
        test_velocity_to_homing(13.0f, -1.0f, 1.0f, phase, 10.0f);
        /* 本次 4820 采样的条件：直驱、约 1 rad/s、位置比例约 6。
         * 此处为理想反馈的参考链回归，不把它当作该实板机械模型。 */
        test_velocity_to_homing(15.0f, 1.0f, 1.0f, phase, 6.0f);
        test_velocity_to_homing(-15.0f, -1.0f, 1.0f, phase, 6.0f);
        test_homing_with_encoder_feedback(phase, 1.0f);
        test_homing_with_encoder_feedback(phase, -1.0f);
    }
    puts("ALL HOMING HOST REGRESSIONS PASSED (peripheral stubs/approximate plant, no hardware validation)");
    return 0;
}
