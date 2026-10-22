/* Production command/storage/coordinate functions; only EEPROM and control-reset
 * peripherals are simulated. No physical motor is driven by this fixture. */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <stddef.h>
#include <float.h>
#include "motor_loop.h"
#include "motor_info_storage.h"
#include "motor_profile.h"
#include "fault_manager.h"
#include "cogging_comp.h"
#include "jm_cmd_def.h"
#include "runtime_param.h"
#include "multiturn_counter.h"

static motor_loop_t s_motor_loop;
sys_data_t usr;
static uint8_t memory[PARAM_AREA_SIZE];
static unsigned writes, resyncs, resets;
static int fail_write, bad_readback, drop_write, rate_allowed = 1;
static float drift_during_write;
static uint32_t primask;
static uint8_t s_pp_last_seq_valid;
motor_loop_t *motor_loop_get(void) { return &s_motor_loop; }
static uint32_t __get_PRIMASK(void) { return primask; }
static void __disable_irq(void) { primask = 1u; }
static void __set_PRIMASK(uint32_t mask) { primask = mask; }
static float jm_rd_f32(const uint8_t *p) { float v; memcpy(&v, p, 4); return v; }
static void jm_wr_f32(uint8_t *p, float v) { memcpy(p, &v, 4); }
#define JM_RATE_CHECK(last, interval) (rate_allowed)
static void transition_mgr_on_top_fsm_change(transition_mgr_t *mgr, top_fsm_e state)
{ (void)mgr; assert(state == TOP_FSM_IDLE); }
void cascade_control_reset(cascade_ctrl_t *ctrl) { memset(ctrl, 0, sizeof(*ctrl)); resets++; }
static void motor_observer_position_resync(const motor_loop_t *m)
{ (void)m; resyncs++; }
fault_cfg_t *fault_mgr_get_cfg(void) { static fault_cfg_t cfg; return &cfg; }
void fault_mgr_set_enable_mask(const uint64_t mask[3]) { (void)mask; }
void cogging_comp_get_diagnostics(cogging_comp_diag_t *diag, uint8_t enable, float gain)
{ (void)enable; (void)gain; memset(diag, 0, sizeof(*diag)); }
motor_info_storage_status_t jm_app_motor_info_storage_save(const motor_info_t *, uint32_t);
static void app_motor_info_sync_control(void) {}
static void app_motor_info_sync_timing(void) {}
static uint32_t g_run_state_trans_count;
void transition_mgr_apply_softstart(transition_mgr_t *mgr, const motor_info_t *cfg) { (void)mgr; (void)cfg; }
void ref_smooth_cfg_init_defaults(ref_smooth_cfg_t *cfg) { (void)cfg; }
#include "position_protocol_under_test.inc"

static bool ready(dev_eeprom_t *dev) { (void)dev; return true; }
static int read_eeprom(dev_eeprom_t *dev, uint32_t addr, uint8_t *data, uint32_t len)
{
    (void)dev; assert(addr + len <= sizeof(memory));
    memcpy(data, memory + addr, len);
    if (bad_readback) data[0] ^= 1u;
    return DEV_EOK;
}
static int write_eeprom(dev_eeprom_t *dev, uint32_t addr, const uint8_t *data, uint32_t len)
{
    (void)dev; writes++; assert(addr + len <= sizeof(memory));
    /* Before the initial boot save there is no command transaction. */
    if (s_motor_loop.position_config_busy) {
        assert(app_position_stopped_check() == JM_ERR_BUSY);
        assert(primask == 0u); /* EEPROM IO must leave control interrupts enabled. */
        assert(s_motor_loop.position.zero == motor_info_storage_get()->blocks.device.device_zero);
    }
    if (fail_write) return DEV_ERROR;
    if (!drop_write) memcpy(memory + addr, data, len);
    if (drift_during_write != 0.0f) {
        motor_position_t *p = &s_motor_loop.position;
        motor_position_update(p, p->cumulative_motor + drift_during_write,
            p->single_motor + drift_during_write, 0.0f, true);
    }
    return DEV_EOK;
}
static int near(float a, float b) { return fabsf(a - b) < 0.0002f; }
#define TAU 6.2831853071795864769f
static float phase(float angle) { float r = fmodf(angle, TAU); return r < 0.0f ? r + TAU : r; }
static void sample(float raw, float ratio)
{
    motor_loop_t *m = &s_motor_loop;
    m->sys.top_state = TOP_FSM_READY;
    m->motor.motor_param.slide_rad_s = 0.0f;
    usr.motor_param[M1].gearbox_param.gear_ratio = ratio;
    motor_info_storage_get()->blocks.motor_calib.gear_ratio = ratio;
    motor_loop_position_load(m, motor_info_storage_get());
    motor_position_update(&m->position, 0.0f, 1.25f, 0.0f, true);
    motor_position_update(&m->position, raw - 1.25f, phase(raw), 0.0f, true);
    m->sys.motor.cmd.pos = m->sys.motor.ref.pos = 99.0f;
    m->sys.motor.cmd.vel_ff = m->sys.motor.ref.vel_ff = 5.0f;
    m->sys.motor.pp.active = 1u;
    s_pp_last_seq_valid = 1u;
}
static void test_zero(float raw, float ratio)
{
    uint8_t request = 1u, reply[8];
    motor_loop_t *m = &s_motor_loop;
    motor_info_t *cfg = motor_info_storage_get();
    sample(raw, ratio);
    float previous_pos = m->position.pos;
    fault_mgr_get_cfg()->soft_limit_min_rad = -100.0f;
    fault_mgr_get_cfg()->soft_limit_max_rad = 100.0f;
    unsigned old_writes = writes, old_resyncs = resyncs;
    uint32_t count = cfg->blocks.system.save_count;
    jm_err_e result = app_position_config(&request, 1u, reply);
    if (result != JM_ERR_OK) printf("zero at raw=%g G=%g returned NACK 0x%02X\n", raw, ratio, result);
    assert(result == JM_ERR_OK);
    float expected = phase(raw) / ratio;
    assert(writes == old_writes + 1u && resyncs == old_resyncs + 1u);
    assert(resets == resyncs && primask == 0u && !m->position_config_busy);
    assert(reply[0] == 1u && reply[1] == 15u && reply[2] == 0u && reply[3] == 0u);
    assert(near(jm_rd_f32(reply + 4), expected) && near(cfg->blocks.device.device_zero, expected));
    assert(m->position.valid && m->position.saved && near(m->position.pos, 0.0f));
    assert(m->sys.motor.fb.position_valid && near(m->sys.motor.fb.pos, 0.0f));
    assert(near(m->sys.motor.cmd.pos, 0.0f) && near(m->sys.motor.ref.pos, 0.0f));
    assert(m->sys.motor.cmd.vel_ff == 0.0f && m->sys.motor.ref.vel_ff == 0.0f);
    assert(m->sys.motor.pp.active == 0u && s_pp_last_seq_valid == 0u);
    assert(near(usr.motor_state[M1].motion.position_rad, 0.0f));
    assert(near(usr.motor_state[M1].setpoint.pos_rad, 0.0f));
    assert(near(fault_mgr_get_cfg()->soft_limit_min_rad, -100.0f - previous_pos));
    assert(near(fault_mgr_get_cfg()->soft_limit_max_rad, 100.0f - previous_pos));
    assert(cfg->blocks.system.save_count == count + 1u);
    motor_info_t persisted; memcpy(&persisted, memory, sizeof(persisted));
    assert(persisted.blocks.device.device_zero == cfg->blocks.device.device_zero);
    assert(persisted.blocks.device.device_zero_reference == MOTOR_POSITION_REF_SINGLE_TURN);
    /* Next ISR still uses the new zero; no reboot or reanchor is needed. */
    motor_position_update(&m->position, raw - 1.25f + ratio * 0.5f, 1.25f, 0.0f, true);
    assert(near(m->position.pos, 0.5f) && m->position.valid);
    /* A later boot must read the same saved offset from actual storage code. */
    cfg->blocks.device.device_zero = 0.0f;
    g_motor_info_storage.motor_info_loaded = false;
    assert(motor_info_storage_init() == MOTOR_INFO_STORAGE_OK);
    assert(cfg->blocks.device.device_zero == persisted.blocks.device.device_zero);
    motor_loop_position_load(m, cfg);
    motor_position_update(&m->position, 0.0f, phase(raw), 0.0f, true);
    assert(m->position.valid && m->position.saved && near(m->position.pos, 0.0f));
}
static void test_failed_save(int failure, jm_err_e error)
{
    sample(400.0f + (float)failure, 1.0f);
    motor_loop_t before = s_motor_loop;
    motor_info_t before_info = *motor_info_storage_get();
    uint8_t request = 1u, reply[8];
    unsigned old_resyncs = resyncs;
    fail_write = failure == 1; bad_readback = failure == 2; drop_write = failure == 3;
    assert(app_position_config(&request, 1u, reply) == error);
    fail_write = bad_readback = drop_write = 0;
    assert(memcmp(&before, &s_motor_loop, sizeof(before)) == 0);
    assert(memcmp(&before_info, motor_info_storage_get(), sizeof(before_info)) == 0);
    assert(resyncs == old_resyncs && primask == 0u);
}

static void test_phase_boot_and_drift(void)
{
    motor_info_t *cfg = motor_info_storage_get();
    uint8_t request = 1u, reply[8];
    cfg->blocks.device.device_zero_reference = MOTOR_POSITION_REF_SINGLE_TURN;
    cfg->blocks.device.device_zero = 0.0f;
    sample(500.0f * TAU + 0.2f, 10.0f);
    drift_during_write = 0.02f;
    assert(app_position_config(&request, 1u, reply) == JM_ERR_OK);
    drift_during_write = 0.0f;
    assert(near(s_motor_loop.position.pos, 0.002f));
    assert(near(s_motor_loop.sys.motor.fb.pos, s_motor_loop.position.pos));
    assert(near(s_motor_loop.position.zero, phase(500.0f * TAU + 0.2f) / 10.0f));
    for (unsigned i = 0u; i < 2u; i++) {
        motor_position_t p;
        float a = i ? 0.0001f : TAU - 0.0001f;
        motor_position_init(&p, 1.0f, a, true);
        motor_position_update(&p, 0.0f, i ? TAU - 0.0001f : 0.0001f, 0.0f, true);
        assert(near(p.pos, i ? -0.0002f : 0.0002f));
    }
    motor_position_t p;
    motor_position_zero_plan_t plan;
    motor_position_init(&p, 100.0f, 0.0f, false);
    motor_position_update(&p, 100000000.0f, 0.321f, 0.0f, true);
    assert(motor_position_prepare_zero(&p, true, 0.0f, &plan));
    assert(near(plan.zero, 0.00321f)); /* Fresh phase, not fmod of a large float. */
    motor_position_commit_zero(&p, &plan);
    assert(p.pos == 0.0f);
    assert(!motor_position_prepare_zero(&p, false, -FLT_MAX, &plan));
    motor_position_update(&p, 100000008.0f, 2.0f, 0.0f, true);
    assert(near(p.pos, 0.08f)); /* Running position is continuous, never wrapped. */
    puts("PASS boot 0/360 boundary, fresh single phase, large-angle rebase, continuous runtime and storage-IO drift");
}

static void test_absolute_reference(void)
{
    motor_info_t *cfg = motor_info_storage_get();
    motor_loop_t *m = &s_motor_loop;
    uint8_t request = 1u, reply[8];
    cfg->blocks.device.device_zero = 0.1f;
    cfg->blocks.device.device_zero_reference = MOTOR_POSITION_REF_SINGLE_TURN;
    sample(1.25f, 10.0f);
    float absolute = 500.0f * TAU + 1.25f;
    motor_position_set_source(&m->position, MOTOR_POSITION_SOURCE_ABSOLUTE);
    motor_position_update(&m->position, absolute, 1.25f, 0.0f, true);
    assert(m->position.pos > 300.0f); /* Existing phase reference must not wrap absolute feedback. */
    assert(app_position_config(&request, 1u, reply) == JM_ERR_OK);
    assert(cfg->blocks.device.device_zero_reference == MOTOR_POSITION_REF_ABSOLUTE);
    assert(near(cfg->blocks.device.device_zero, absolute / 10.0f) && m->position.pos == 0.0f);
    g_motor_info_storage.motor_info_loaded = false;
    assert(motor_info_storage_init() == MOTOR_INFO_STORAGE_OK);
    motor_loop_position_load(m, cfg);
    motor_position_set_source(&m->position, MOTOR_POSITION_SOURCE_ABSOLUTE);
    motor_position_update(&m->position, absolute + 2.0f * TAU, 1.25f, 0.0f, true);
    assert(m->position.valid && near(m->position.pos, 2.0f * TAU / 10.0f));
    assert(!motor_position_restore(&m->position, 0.0f)); /* Never fabricate an absolute turn. */
    motor_position_set_source(&m->position, MOTOR_POSITION_SOURCE_SINGLE_TURN);
    motor_position_update(&m->position, 0.0f, 1.25f, 0.0f, true);
    assert(!m->position.valid); /* Missing absolute capability cannot silently reinterpret its zero. */
    assert(app_position_config(&request, 1u, reply) == JM_ERR_OK);
    assert(cfg->blocks.device.device_zero_reference == MOTOR_POSITION_REF_SINGLE_TURN);
    assert(m->position.valid && near(m->position.zero, 0.125f) && m->position.pos == 0.0f);
    puts("PASS absolute feedback/zero retain all turns across EEPROM reboot; loss invalidates position; explicit re-zero changes reference");
}

static void test_migration_and_config(void)
{
    motor_info_t *cfg = motor_info_storage_get();
    unsigned old_writes = writes;
    cfg->blocks.device.device_zero = 3142.84f;
    cfg->blocks.device.device_zero_reference = MOTOR_POSITION_REF_SINGLE_TURN;
    cfg->blocks.system.total_runtime_s = 77u;
    usr.motor_param[M1].gearbox_param.gear_ratio = 10.0f;
    motor_loop_position_load(&s_motor_loop, cfg);
    assert(cfg->blocks.device.device_zero >= 0.0f && cfg->blocks.device.device_zero < TAU / 10.0f);
    assert(!s_motor_loop.position.saved && writes == old_writes && cfg->blocks.system.total_runtime_s == 77u);
    cfg->blocks.device.device_zero_reference = 1u; /* Historical reserved valid flag is not an absolute signature. */
    motor_loop_position_load(&s_motor_loop, cfg);
    assert(!s_motor_loop.position.configured);
    motor_position_update(&s_motor_loop.position, 0.0f, 1.25f, 0.0f, true);
    assert(isfinite(s_motor_loop.position.pos) && !s_motor_loop.position.valid);
    uint8_t status = 0u, reply[8];
    assert(app_position_config(&status, 1u, reply) == JM_ERR_OK);
    assert(isfinite(jm_rd_f32(reply + 4)) && reply[1] == MOTOR_POSITION_FLAG_READY);
    motor_position_zero_plan_t repair;
    assert(motor_position_prepare_zero(&s_motor_loop.position, true, 0.0f, &repair));
    cfg->blocks.device.device_zero_reference = MOTOR_POSITION_REF_SINGLE_TURN;
    cfg->blocks.device.device_zero = 0.12f;
    sample(4.5f, 10.0f);
    s_motor_loop.sys.top_state = TOP_FSM_IDLE;
    float ratio = 100.0f;
    assert(app_motor_info_write(28u, (uint8_t *)&ratio, 4u) == JM_ERR_OK);
    assert(near(cfg->blocks.device.device_zero, 0.012f));
    assert(near(s_motor_loop.position.zero * ratio, 1.2f));
    motor_param_t shadow = usr.motor_param[M1];
    shadow.gearbox_param.gear_ratio = 10.0f;
    assert(app_param_commit(&shadow) == JM_ERR_OK);
    assert(near(cfg->blocks.device.device_zero, 0.12f));
    float zero = -40.0f;
    assert(app_motor_info_write(48u, (uint8_t *)&zero, 4u) == JM_ERR_OK);
    assert(near(cfg->blocks.device.device_zero, motor_position_normalize_zero(10.0f, zero, MOTOR_POSITION_REF_SINGLE_TURN)));
    uint8_t values[8]; jm_wr_f32(values, 25.0f);
    uint32_t date = 20261022u; memcpy(values + 4, &date, 4);
    assert(app_motor_info_write_bulk(48u, 2u, values, 8u) == JM_ERR_OK);
    assert(cfg->blocks.device.device_zero < TAU / 10.0f && cfg->blocks.device.device_time == date);
    motor_info_t before = *cfg;
    assert(app_motor_info_write(56u, (uint8_t *)&date, 4u) == JM_ERR_READ_ONLY);
    assert(app_motor_info_reset(56u) == JM_ERR_READ_ONLY);
    uint32_t baud = 115200u; memcpy(values, &baud, 4u);
    assert(app_motor_info_write_bulk(55u, 2u, values, 8u) == JM_ERR_READ_ONLY);
    assert(memcmp(&before, cfg, sizeof(before)) == 0);
    assert(app_motor_info_reset(48u) == JM_ERR_OK && cfg->blocks.device.device_zero == 0.0f);
    assert(writes == old_writes); /* All ordinary configuration changes remain RAM-only. */
    puts("PASS legacy RAM migration without writes; reference signature/RO permissions; single/bulk/reset normalization; ratio changes preserve motor zero");
}

static void test_feedback_provenance(void)
{
    multiturn_t mt;
    multiturn_config_t config = {.mode = MULTITURN_MODE_NONIUS_2GEAR, .settle_ticks = 1u,
        .gear_teeth = {10u, 11u}, .gear_dir = {1, 1}};
    multiturn_init(&mt, &config);
    mt.update_single(&mt, 30.0f);
    assert(!mt.absolute_valid);
    float angles[] = {30.0f, 30.0f};
    mt.update(&mt, angles, 2u);
    assert(mt.absolute_valid);
    float absolute = mt.position;
    mt.reset_position(&mt);
    assert(mt.absolute_valid && mt.position == absolute);
    mt.update_single(&mt, 31.0f);
    assert(!mt.absolute_valid);
    angles[0] = NAN;
    assert(isnan(mt.update(&mt, angles, 2u)) && !mt.absolute_valid);
    config.mode = MULTITURN_MODE_NONIUS_3GEAR;
    config.gear_teeth[2] = 13u; config.gear_dir[2] = 1;
    multiturn_init(&mt, &config);
    float triple[] = {30.0f, 30.0f, 30.0f};
    mt.update(&mt, triple, 2u);
    assert(!mt.absolute_valid); /* Smaller fallback range cannot reconstruct the configured full turn. */
    mt.update(&mt, triple, 3u);
    assert(mt.absolute_valid);
    puts("PASS actual sample provenance: configured NONIUS with one input stays software-only; full sample is absolute; fallback/errors revoke it");
}
int main(void)
{
    setvbuf(stdout, NULL, _IONBF, 0);
    dev_eeprom_t eeprom = {.is_ready = ready, .read = read_eeprom, .write = write_eeprom};
    memset(memory, 0xff, sizeof(memory));
    g_motor_info_storage.eeprom_dev = &eeprom;
    assert(motor_info_storage_init() == MOTOR_INFO_STORAGE_OK);
    assert(sizeof(motor_info_t) == 1024u);
    assert(offsetof(motor_info_t, blocks.device.device_zero) == 0x100u);
    assert(offsetof(motor_info_t, blocks.device.device_zero_reference) == 0x120u);
    assert(offsetof(motor_info_t, blocks.control) == 0x140u);
    test_zero(25.25f, 1.0f);
    test_zero(-25.25f, 1.0f);
    test_zero(1257.25f, 10.0f);
    test_zero(-1257.25f, 10.0f);
    test_zero(0.0f, 1.0f);
    puts("PASS positive/negative multi-turn and default-zero saves; EEPROM reload and immediate coordinates/targets/feedback/limits");
    test_failed_save(1, JM_ERR_EEPROM_WRITE);
    test_failed_save(2, JM_ERR_EEPROM_VERIFY);
    test_failed_save(3, JM_ERR_EEPROM_VERIFY);
    puts("PASS EEPROM write/readback/silent-drop failures retain previous runtime/config/targets and save count");
    uint8_t request[5] = {1u}, reply[8];
    sample(25.0f, 1.0f);
    unsigned old_writes = writes;
    rate_allowed = 0;
    assert(app_position_config(request, 1u, reply) == JM_ERR_RATE_LIMIT);
    rate_allowed = 1;
    s_motor_loop.sys.top_state = TOP_FSM_RUN;
    assert(app_position_config(request, 1u, reply) == JM_ERR_STATE_DENY);
    s_motor_loop.sys.top_state = TOP_FSM_IDLE;
    s_motor_loop.motor.motor_param.slide_rad_s = 0.2f;
    assert(app_position_config(request, 1u, reply) == JM_ERR_STATE_DENY);
    s_motor_loop.motor.motor_param.slide_rad_s = 0.0f;
    s_motor_loop.position.ready = false;
    assert(app_position_config(request, 1u, reply) == JM_ERR_STATE_DENY);
    s_motor_loop.position.ready = true;
    request[0] = 2u; jm_wr_f32(request + 1, NAN);
    assert(app_position_config(request, 5u, reply) == JM_ERR_OUT_OF_RANGE);
    assert(writes == old_writes && !s_motor_loop.position_config_busy);
    jm_wr_f32(request + 1, -40.0f);
    assert(app_position_config(request, 5u, reply) == JM_ERR_OK);
    assert(s_motor_loop.position.zero >= 0.0f && s_motor_loop.position.zero < TAU);
    assert(near(s_motor_loop.position.pos, 65.0f));
    puts("PASS stopped/settled/rate/finite guards; specified-point multi-turn zero applies immediately");
    test_phase_boot_and_drift();
    test_absolute_reference();
    test_migration_and_config();
    test_feedback_provenance();
    return 0;
}
