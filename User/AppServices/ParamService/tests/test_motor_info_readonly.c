#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "motor_info_storage.h"
#include "motor_info_calib.h"
#include "motor_profile.h"
#include "motor_loop.h"
#include "cogging_comp.h"
#include "fault_manager.h"
#include "jm_cmd_def.h"

static unsigned eeprom_writes, invalidations, smooth_applies, smooth_valid;
static int fail_write, corrupt_readback;
static uint8_t memory[1024];
static host_loop_t loop;
static bool ready(dev_eeprom_t *dev) { (void)dev; return true; }
static int read_eeprom(dev_eeprom_t *dev, uint32_t addr, uint8_t *data, uint32_t len)
{
    (void)dev; assert(addr + len <= sizeof(memory));
    memcpy(data, memory + addr, len);
    if (corrupt_readback) data[0] ^= 1;
    return DEV_EOK;
}
static int write_eeprom(dev_eeprom_t *dev, uint32_t addr, const uint8_t *data, uint32_t len)
{
    (void)dev; eeprom_writes++;
    if (fail_write) return DEV_ERROR;
    assert(addr + len <= sizeof(memory)); memcpy(memory + addr, data, len); return DEV_EOK;
}
host_loop_t *motor_loop_get(void) { return &loop; }
void motor_loop_position_invalidate(bool reset) { (void)reset; invalidations++; }
fault_cfg_t *fault_mgr_get_cfg(void) { static fault_cfg_t cfg; return &cfg; }
void fault_mgr_set_enable_mask(const uint64_t mask[3]) { (void)mask; }
void cogging_comp_get_diagnostics(cogging_comp_diag_t *diag, uint8_t enable, float gain)
{ (void)enable; (void)gain; memset(diag, 0, sizeof(*diag)); }
static bool app_position_info_pid(uint16_t pid) { (void)pid; return false; }
static jm_err_e app_position_idle_check(void) { return JM_ERR_OK; }
static bool app_float_is_finite(float value) { return isfinite(value); }
static float jm_rd_f32(const uint8_t *raw) { float f; memcpy(&f, raw, 4); return f; }
static void app_position_sync_info(uint16_t pid) { (void)pid; }
static void app_motor_info_sync_control(void) {}
static void app_motor_info_sync_timing(void) {}
static void transition_mgr_apply_softstart(host_transition_t *mgr, const motor_info_t *cfg)
{ (void)mgr; smooth_valid = cfg->blocks.advanced.softstart_valid; smooth_applies++; }
static void ref_smooth_cfg_init_defaults(host_smooth_t *cfg) { memset(cfg, 0, sizeof(*cfg)); }
static uint32_t g_run_state_trans_count;
static uint32_t __get_PRIMASK(void) { return 0u; }
static void __disable_irq(void) {}
static void __set_PRIMASK(uint32_t mask) { (void)mask; }
#define JM_RATE_CHECK(last, interval) (1)
#include "readonly_protocol_under_test.inc"

int main(void)
{
    dev_eeprom_t eeprom = {.is_ready = ready, .read = read_eeprom, .write = write_eeprom};
    memset(memory, 0xff, sizeof(memory));
    g_motor_info_storage.eeprom_dev = &eeprom;
    assert(motor_info_storage_init() == MOTOR_INFO_STORAGE_OK);
    motor_info_t *cfg = motor_info_storage_get();
    assert(sizeof(*cfg) == 1024u && cfg->blocks.system.save_count == 1u);
    const uint16_t readonly[] = {0u, 4u, 5u, 56u, 127u};
    motor_info_t before = *cfg;
    uint8_t raw[8] = {0}, type, len;
    for (unsigned i = 0; i < sizeof(readonly) / sizeof(readonly[0]); i++) {
        uint16_t pid = readonly[i];
        assert(motor_info_dispatch_read(pid, cfg, raw, &type, &len) == 0);
        assert(motor_info_dispatch_write(pid, cfg, raw, 4) == MOTOR_INFO_DISPATCH_E_RO);
        assert(app_motor_info_write(pid, raw, 4) == JM_ERR_READ_ONLY);
        assert(app_motor_info_reset(pid) == JM_ERR_READ_ONLY);
        assert(memcmp(cfg, &before, sizeof(before)) == 0);
    }
    uint32_t values[] = {1u, 1u, 1u, 9u, 0u};
    assert(app_motor_info_write_bulk(1u, 5u, (uint8_t *)values, sizeof(values)) == JM_ERR_READ_ONLY);
    assert(memcmp(cfg, &before, sizeof(before)) == 0);
    /* ID16 is an explicit host-writable 0/1 flag; it never rewrites calibration data. */
    for (uint32_t calibrated = 0u; calibrated <= 1u; calibrated++) {
        assert(app_motor_info_write(16u, (uint8_t *)&calibrated, 4) == JM_ERR_OK);
        before.blocks.motor_calib.is_calibrated = calibrated;
        assert(memcmp(cfg, &before, sizeof(before)) == 0);
    }
    uint32_t calibrated_bad = 2u;
    assert(app_motor_info_write(16u, (uint8_t *)&calibrated_bad, 4) == JM_ERR_OUT_OF_RANGE);
    assert(memcmp(cfg, &before, sizeof(before)) == 0);
    uint32_t calib_batch[] = {0u, 8u};
    assert(app_motor_info_write_bulk(16u, 2u, (uint8_t *)calib_batch, sizeof(calib_batch)) == JM_ERR_OK);
    assert(cfg->blocks.motor_calib.is_calibrated == 0u && cfg->blocks.motor_calib.pole_pairs == 8u);
    before = *cfg;
    calib_batch[0] = 1u; calib_batch[1] = 0u; /* Valid flag followed by invalid pole pairs. */
    assert(app_motor_info_write_bulk(16u, 2u, (uint8_t *)calib_batch, sizeof(calib_batch)) == JM_ERR_OUT_OF_RANGE);
    assert(memcmp(cfg, &before, sizeof(before)) == 0);
    calib_batch[0] = 2u; calib_batch[1] = 9u;
    assert(app_motor_info_write_bulk(16u, 2u, (uint8_t *)calib_batch, sizeof(calib_batch)) == JM_ERR_OUT_OF_RANGE);
    assert(memcmp(cfg, &before, sizeof(before)) == 0);
    calib_batch[0] = 1u;
    assert(app_motor_info_write_bulk(16u, 2u, (uint8_t *)calib_batch, sizeof(calib_batch)) == JM_ERR_OK);
    assert(cfg->blocks.motor_calib.is_calibrated == 1u && cfg->blocks.motor_calib.pole_pairs == 9u);
    before = *cfg;
    assert(app_motor_info_reset(16u) == JM_ERR_OK);
    before.blocks.motor_calib.is_calibrated = 0u;
    assert(memcmp(cfg, &before, sizeof(before)) == 0);
    puts("PASS is_calibrated single/bulk 0/1 writes, range checks, atomic rejected batches and flag-only reset");
    float gains[] = {1.25f, NAN};
    assert(app_motor_info_write_bulk(64u, 2u, (uint8_t *)gains, sizeof(gains)) == JM_ERR_OUT_OF_RANGE);
    assert(memcmp(cfg, &before, sizeof(before)) == 0);
    gains[1] = 5.0f;
    assert(app_motor_info_write_bulk(64u, 2u, (uint8_t *)gains, sizeof(gains)) == JM_ERR_OK);
    assert(cfg->blocks.control.kp_ld == gains[0]);
    puts("PASS readonly fields including zero reference reject single/bulk writes and single reset; rejected batches change no bytes");

    cfg->blocks.system.total_runtime_s = 77u;
    uint32_t count = cfg->blocks.system.save_count;
    assert(app_motor_info_reset(0xFFFFu) == JM_ERR_OK);
    assert(cfg->blocks.system.save_count == count && cfg->blocks.system.total_runtime_s == 77u);
    assert(cfg->blocks.system.config_version == MOTOR_PROFILE_CONFIG_VERSION);
    assert(motor_info_calib_mark_calibrated() == 0 && cfg->blocks.motor_calib.is_calibrated == 1u);
    assert(motor_info_calib_reset_for_recalibration() == 0 && cfg->blocks.motor_calib.is_calibrated == 0u);
    uint32_t enable = 1u;
    assert(app_motor_info_write(177u, (uint8_t *)&enable, 4) == JM_ERR_OK);
    assert(cfg->blocks.advanced.softstart_valid == 0u && smooth_valid == 0u);
    uint32_t duration = 700u;
    assert(app_smooth_cfg_set(JM_SMOOTH_PID_DURATION, (uint8_t *)&duration) == JM_ERR_OK);
    assert(cfg->blocks.advanced.softstart_valid == 1u && smooth_valid == 1u && smooth_applies == 2u);
    uint32_t valid = 0u;
    assert(app_motor_info_write(176u, (uint8_t *)&valid, 4) == JM_ERR_OK);
    assert(cfg->blocks.advanced.softstart_valid == 0u && smooth_valid == 0u);
    duration = 0u;
    assert(app_smooth_cfg_set(JM_SMOOTH_PID_DURATION, (uint8_t *)&duration) == JM_ERR_OUT_OF_RANGE);
    assert(cfg->blocks.advanced.softstart_valid == 0u && invalidations > 0u);
    puts("PASS full default reset preserves counters/version; internal calibration and valid-flag updates remain functional");

    valid = 1u;
    assert(app_motor_info_write(176u, (uint8_t *)&valid, 4) == JM_ERR_OK);
    assert(cfg->blocks.advanced.softstart_valid == 1u && smooth_valid == 1u);
    valid = 2u;
    before = *cfg;
    unsigned applies = smooth_applies;
    assert(app_motor_info_write(176u, (uint8_t *)&valid, 4) == JM_ERR_OUT_OF_RANGE);
    assert(memcmp(cfg, &before, sizeof(before)) == 0 && smooth_applies == applies);
    uint32_t soft_values[] = {0u, 1u, 1u, 900u, 0u};
    float pos_rate = 1.25f;
    memcpy(&soft_values[4], &pos_rate, 4);
    assert(app_motor_info_write_bulk(176u, 5u, (uint8_t *)soft_values, sizeof(soft_values)) == JM_ERR_OK);
    assert(cfg->blocks.advanced.softstart_valid == 0u && smooth_valid == 0u);
    assert(cfg->blocks.advanced.softstart_pos_rate == pos_rate);
    assert(app_motor_info_write_bulk(177u, 1u, (uint8_t *)&enable, 4) == JM_ERR_OK);
    assert(cfg->blocks.advanced.softstart_valid == 0u && smooth_valid == 0u);
    soft_values[0] = 1u;
    assert(app_motor_info_write_bulk(176u, 5u, (uint8_t *)soft_values, sizeof(soft_values)) == JM_ERR_OK);
    assert(cfg->blocks.advanced.softstart_valid == 1u && smooth_valid == 1u);
    before = *cfg;
    applies = smooth_applies;
    soft_values[0] = 2u;
    assert(app_motor_info_write_bulk(176u, 5u, (uint8_t *)soft_values, sizeof(soft_values)) == JM_ERR_OUT_OF_RANGE);
    assert(memcmp(cfg, &before, sizeof(before)) == 0 && smooth_applies == applies);
    assert(app_motor_info_reset(176u) == JM_ERR_OK);
    assert(cfg->blocks.advanced.softstart_valid == 0u && smooth_valid == 0u);
    puts("PASS softstart_valid accepts 0/1 in single/bulk writes and reset; rejects 2; config writes preserve explicit selection");

    unsigned writes = eeprom_writes;
    cfg->blocks.system.total_runtime_s = 0u;
    motor_info_storage_poll_runtime(0xffffff00u, false);
    motor_info_storage_poll_runtime(0x00000300u, true); /* 1024ms, crosses wrap. */
    assert(cfg->blocks.system.total_runtime_s == 1u);
    motor_info_storage_poll_runtime(5000u, false);
    motor_info_storage_poll_runtime(7000u, true);
    motor_info_storage_poll_runtime(7500u, true);
    motor_info_storage_poll_runtime(9000u, false);
    motor_info_storage_poll_runtime(9500u, true);
    assert(cfg->blocks.system.total_runtime_s == 4u && eeprom_writes == writes);
    cfg->blocks.system.total_runtime_s = UINT32_MAX - 1u;
    motor_info_storage_poll_runtime(12500u, true);
    assert(cfg->blocks.system.total_runtime_s == UINT32_MAX);
    motor_info_t staged = *cfg;
    staged.blocks.system.save_count = 0u;
    staged.blocks.system.total_runtime_s = 0u;
    assert(motor_info_storage_save(&staged, 0u) == MOTOR_INFO_STORAGE_OK);
    assert(cfg->blocks.system.save_count == count + 1u);
    motor_info_t persisted; memcpy(&persisted, memory, sizeof(persisted));
    assert(persisted.blocks.system.save_count == count + 1u && persisted.blocks.system.total_runtime_s == UINT32_MAX);
    count = cfg->blocks.system.save_count;
    fail_write = 1;
    assert(motor_info_storage_save(cfg, 0u) == MOTOR_INFO_STORAGE_ERR_EEPROM_WRITE);
    assert(cfg->blocks.system.save_count == count);
    fail_write = 0; corrupt_readback = 1;
    assert(motor_info_storage_save(cfg, 0u) == MOTOR_INFO_STORAGE_ERR_EEPROM_VERIFY);
    assert(cfg->blocks.system.save_count == count);
    corrupt_readback = 0;
    cfg->blocks.system.save_count = MOTORINFO_SAVE_LIMIT;
    writes = eeprom_writes;
    assert(motor_info_storage_save(&staged, 0u) == MOTOR_INFO_STORAGE_ERR_SAVE_LIMIT);
    assert(eeprom_writes == writes && cfg->blocks.system.save_count == MOTORINFO_SAVE_LIMIT);
    puts("PASS runtime wrap/fractions/saturation without writes, trusted metadata, success-only count and lifetime limit");
    cfg->blocks.system.save_count = count;
    for (valid = 0u; valid <= 1u; valid++) {
        assert(app_motor_info_write(176u, (uint8_t *)&valid, 4) == JM_ERR_OK);
        assert(app_motor_info_write(16u, (uint8_t *)&valid, 4) == JM_ERR_OK);
        assert(motor_info_storage_save(cfg, 0u) == MOTOR_INFO_STORAGE_OK);
        cfg->blocks.advanced.softstart_valid = 1u - valid;
        cfg->blocks.motor_calib.is_calibrated = 1u - valid;
        g_motor_info_storage.motor_info_loaded = false; /* Simulate a new boot. */
        assert(motor_info_storage_init() == MOTOR_INFO_STORAGE_OK);
        assert(cfg->blocks.advanced.softstart_valid == valid);
        assert(cfg->blocks.motor_calib.is_calibrated == valid);
    }
    puts("PASS softstart_valid and is_calibrated 0 and 1 survive successful EEPROM save/reload");
    return 0;
}
