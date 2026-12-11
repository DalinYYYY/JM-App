/* End-to-end host regression for EEPROM/FRAM dual-slot storage, I2C recovery,
 * non-destructive boot fallback, and safe default protection thresholds. */
#include <assert.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "dev_eeprom.h"
#include "motor_info_storage.h"
#include "motor_profile.h"
#include "fault_manager.h"
#include "cogging_comp.h"
#include "utils.h"

/* ---------- Simulated 2KB I2C EEPROM/FRAM (AT24C16 / MB85RC16) ---------- */
#define SIM_EEPROM_SIZE 2048U

static uint8_t s_eeprom_mem[SIM_EEPROM_SIZE];
static unsigned s_i2c_send_calls;
static unsigned s_i2c_recv_calls;
static unsigned s_i2c_ready_calls;
static unsigned s_i2c_recover_calls;
static unsigned s_delay_us_total;
static unsigned s_delay_ms_total;

/* Fault injection knobs */
static bool s_force_not_ready;
static unsigned s_fail_ready_count;
static unsigned s_fail_recv_count;
static unsigned s_corrupt_recv_byte_count;
static unsigned s_slow_twr_nacks; /* NACKs on ready immediately after drv_i2c_send */
static unsigned s_slow_twr_armed;
static bool s_torn_write_active;
static unsigned s_torn_write_allow_pages;
static unsigned s_torn_write_pages_done;

const dev_eeprom_config_t eeprom_list[EEPROM_ID_MAX] = {
	[EEPROM_ID_1] = {
		.name = "SIM_MB85RC16",
		.i2c = {.hi2c = DRV_I2C1, .mem_size = DRV_I2C_MEMSIZE_8BIT, .timeout = 100U},
		.i2c_addr = 0x50U,
		.page_size = 16U,
		.total_size = SIM_EEPROM_SIZE,
		.addr_width = 1U,
	},
};

static uint32_t sim_abs_addr(i2cDrv_t drv)
{
	uint32_t block = ((uint32_t)drv.dev_addr >> 1U) & 0x07U;
	return block * 256U + (uint32_t)drv.mem_addr;
}

void drv_delay_us(uint32_t us) { s_delay_us_total += us; }
void drv_delay_ms(uint32_t ms) { s_delay_ms_total += ms; }

int drv_i2c_recover(i2cNumber_e hi2c_id)
{
	(void)hi2c_id;
	s_i2c_recover_calls++;
	return DRV_EOK;
}

int drv_i2c_ready(i2cDrv_t drv, uint8_t trials)
{
	(void)drv;
	(void)trials;
	s_i2c_ready_calls++;
	if (s_force_not_ready)
		return DRV_ERROR;
	if (s_fail_ready_count > 0U)
	{
		s_fail_ready_count--;
		return DRV_ERROR;
	}
	if (s_slow_twr_armed > 0U)
	{
		s_slow_twr_armed--;
		return DRV_ERROR;
	}
	return DRV_EOK;
}

int drv_i2c_send(i2cDrv_t drv, uint8_t *data, uint16_t len)
{
	uint32_t addr = sim_abs_addr(drv);
	s_i2c_send_calls++;
	assert(addr + len <= SIM_EEPROM_SIZE);
	if (s_force_not_ready)
		return DRV_ERROR;
	if (s_torn_write_active)
	{
		if (s_torn_write_pages_done >= s_torn_write_allow_pages)
			return DRV_ERROR;
		s_torn_write_pages_done++;
	}
	memcpy(s_eeprom_mem + addr, data, len);
	if (s_slow_twr_nacks > 0U)
	{
		s_slow_twr_armed = s_slow_twr_nacks;
		s_slow_twr_nacks = 0U; /* Trigger once on first page write */
	}
	return DRV_EOK;
}

int drv_i2c_recv(i2cDrv_t drv, uint8_t *data, uint16_t len)
{
	uint32_t addr = sim_abs_addr(drv);
	s_i2c_recv_calls++;
	assert(addr + len <= SIM_EEPROM_SIZE);
	if (s_force_not_ready)
		return DRV_ERROR;
	if (s_fail_recv_count > 0U)
	{
		s_fail_recv_count--;
		return DRV_ERROR;
	}
	memcpy(data, s_eeprom_mem + addr, len);
	if (s_corrupt_recv_byte_count > 0U)
	{
		s_corrupt_recv_byte_count--;
		data[0] ^= 0x01U;
	}
	return DRV_EOK;
}

/* Stubs required by motor_profile.c */
fault_cfg_t *fault_mgr_get_cfg(void) { static fault_cfg_t cfg; return &cfg; }
void fault_mgr_set_enable_mask(const uint64_t mask[3]) { (void)mask; }
void cogging_comp_get_diagnostics(cogging_comp_diag_t *diag, uint8_t enable, float gain)
{
	(void)enable;
	(void)gain;
	memset(diag, 0, sizeof(*diag));
}

static void sim_reboot(void)
{
	memset(&g_motor_info_storage, 0, sizeof(g_motor_info_storage));
	dev_eeprom_init(&dev_eeprom, EEPROM_ID_1);
	g_motor_info_storage.eeprom_dev = &dev_eeprom;
	assert(motor_info_storage_init() == MOTOR_INFO_STORAGE_OK);
}

static void assert_safe_defaults(const motor_info_t *cfg)
{
	assert(cfg->blocks.system.config_version == MOTOR_PROFILE_CONFIG_VERSION);
	assert(cfg->blocks.protect_comm.protect_enable == 1U);
	assert(cfg->blocks.protect_comm.over_voltage_V == 58.0f);
	assert(cfg->blocks.protect_comm.under_voltage_V == 15.0f);
	assert(cfg->blocks.protect_comm.over_current_A >= 20.0f);
	assert(cfg->blocks.protect_comm.over_speed_rad_s == 400.0f);
	assert(cfg->blocks.protect_comm.temp_fet_over_d == 85.0f);
	assert(cfg->blocks.protect_comm.temp_motor_over_d == 120.0f);
	assert(cfg->blocks.protect_comm.temp_motor_hot_d == 90.0f);
	assert(cfg->blocks.device.can_id == 1U);
	assert(cfg->blocks.motor_calib.gear_ratio == 1.0f);
}

static void write_raw_record(uint32_t addr, const motor_info_t *src, uint32_t magic, uint32_t seq)
{
	motor_info_t rec;
	memcpy(&rec, src, sizeof(rec));
	rec.blocks.header.reserved[0] = magic;
	rec.blocks.header.reserved[1] = seq;
	rec.blocks.header.crc32 = 0U;
	rec.blocks.header.crc32 = utils_crc32c(rec.raw, PARAM_AREA_SIZE);
	memcpy(s_eeprom_mem + addr, rec.raw, PARAM_AREA_SIZE);
}

static bool buf_all_byte(const uint8_t *buf, uint32_t len, uint8_t val)
{
	for (uint32_t i = 0U; i < len; i++)
	{
		if (buf[i] != val)
			return false;
	}
	return true;
}

int main(void)
{
	/* 1. Blank 0xFF EEPROM: boot recovery + safe defaults + auto-save into Slot A */
	memset(s_eeprom_mem, 0xFF, sizeof(s_eeprom_mem));
	s_i2c_recover_calls = 0U;
	sim_reboot();
	assert(s_i2c_recover_calls >= 1U);
	motor_info_t *cfg = motor_info_storage_get();
	assert_safe_defaults(cfg);
	assert(cfg->blocks.system.save_count == 1U);
	assert(g_motor_info_storage.eeprom_active_slot == 0);
	assert(g_motor_info_storage.eeprom_active_seq == 1U);
	assert(buf_all_byte(s_eeprom_mem + MOTORINFO_EEPROM_SLOT_B_ADDR, PARAM_AREA_SIZE, 0xFFU));
	puts("PASS 1: blank 0xFF EEPROM initializes safe defaults into Slot A");

	/* 2. Blank 0x00 FRAM: also treated as blank and initialized into Slot A */
	memset(s_eeprom_mem, 0x00, sizeof(s_eeprom_mem));
	sim_reboot();
	cfg = motor_info_storage_get();
	assert_safe_defaults(cfg);
	assert(cfg->blocks.system.save_count == 1U);
	assert(g_motor_info_storage.eeprom_active_slot == 0);
	assert(g_motor_info_storage.eeprom_active_seq == 1U);
	puts("PASS 2: blank 0x00 FRAM initializes safe defaults into Slot A");

	/* 3. dev_eeprom_test refuses on 2KB dual-slot chip without touching config */
	uint8_t snap[SIM_EEPROM_SIZE];
	memcpy(snap, s_eeprom_mem, sizeof(snap));
	assert(dev_eeprom_test(&dev_eeprom) == DEV_ERROR);
	assert(memcmp(snap, s_eeprom_mem, sizeof(snap)) == 0);
	puts("PASS 3: dev_eeprom_test refuses 2KB chip and preserves both slots");

	/* 4. Alternating A/B saves + torn-write power-cut recovery */
	cfg->blocks.motor_calib.phase_resistance = 0.123f;
	cfg->blocks.motor_calib.is_calibrated = 1U;
	assert(motor_info_storage_save(cfg, 0U) == MOTOR_INFO_STORAGE_OK);
	assert(g_motor_info_storage.eeprom_active_slot == 1);
	assert(g_motor_info_storage.eeprom_active_seq == 2U);
	assert(cfg->blocks.system.save_count == 2U);

	cfg->blocks.motor_calib.phase_resistance = 0.456f;
	assert(motor_info_storage_save(cfg, 0U) == MOTOR_INFO_STORAGE_OK);
	assert(g_motor_info_storage.eeprom_active_slot == 0);
	assert(g_motor_info_storage.eeprom_active_seq == 3U);
	assert(cfg->blocks.system.save_count == 3U);

	/* Torn write on Save #4 (writes 20 of 64 pages to Slot B then power cuts;
	 * modify both early motor_calib and late advanced block past page 20 so the
	 * truncated write is genuinely torn and fails CRC). */
	uint8_t slot_a_before[PARAM_AREA_SIZE];
	memcpy(slot_a_before, s_eeprom_mem + MOTORINFO_EEPROM_START_ADDR, PARAM_AREA_SIZE);
	cfg->blocks.motor_calib.phase_resistance = 0.999f;
	cfg->blocks.advanced.cogging_comp_gain = 1.25f;
	s_torn_write_active = true;
	s_torn_write_allow_pages = 20U;
	s_torn_write_pages_done = 0U;
	assert(motor_info_storage_save(cfg, 0U) == MOTOR_INFO_STORAGE_ERR_EEPROM_WRITE);
	s_torn_write_active = false;
	/* Active slot A untouched; state unchanged */
	assert(memcmp(slot_a_before, s_eeprom_mem + MOTORINFO_EEPROM_START_ADDR, PARAM_AREA_SIZE) == 0);
	assert(g_motor_info_storage.eeprom_active_slot == 0);
	assert(g_motor_info_storage.eeprom_active_seq == 3U);
	assert(cfg->blocks.system.save_count == 3U);

	/* Reboot after torn write recovers Slot A (0.456f) cleanly */
	sim_reboot();
	cfg = motor_info_storage_get();
	assert(g_motor_info_storage.last_load_status == MOTOR_INFO_STORAGE_OK);
	assert(g_motor_info_storage.eeprom_active_slot == 0);
	assert(g_motor_info_storage.eeprom_active_seq == 3U);
	assert(cfg->blocks.system.save_count == 3U);
	assert(fabsf(cfg->blocks.motor_calib.phase_resistance - 0.456f) < 1e-6f);
	assert(cfg->blocks.motor_calib.is_calibrated == 1U);
	puts("PASS 4: dual-slot A/B alternation and torn-write power-cut recovery");

	/* 5. Transient I2C faults + slow AT24C16 tWR (>50 polls) all recover */
	s_fail_ready_count = 1U;
	s_fail_recv_count = 2U;
	s_corrupt_recv_byte_count = 1U;
	unsigned rec_before = s_i2c_recover_calls;
	sim_reboot();
	cfg = motor_info_storage_get();
	assert(s_i2c_recover_calls > rec_before);
	assert(g_motor_info_storage.last_load_status == MOTOR_INFO_STORAGE_OK);
	assert(fabsf(cfg->blocks.motor_calib.phase_resistance - 0.456f) < 1e-6f);

	s_slow_twr_nacks = 70U; /* Exceeds legacy 50-retry limit */
	s_slow_twr_armed = 0U;
	s_delay_us_total = 0U;
	cfg->blocks.motor_calib.phase_resistance = 0.512f;
	assert(motor_info_storage_save(cfg, 0U) == MOTOR_INFO_STORAGE_OK);
	assert(s_slow_twr_nacks == 0U && s_slow_twr_armed == 0U && s_delay_us_total >= 70U * 200U);
	assert(g_motor_info_storage.eeprom_active_slot == 1);
	assert(g_motor_info_storage.eeprom_active_seq == 4U);
	puts("PASS 5: transient I2C NACK/read/CRC glitches and slow AT24C16 tWR recover");

	/* 6. Persistent I2C failure on boot NEVER overwrites EEPROM */
	memcpy(snap, s_eeprom_mem, sizeof(snap));
	unsigned sends_before = s_i2c_send_calls;
	s_force_not_ready = true;
	sim_reboot();
	s_force_not_ready = false;
	cfg = motor_info_storage_get();
	assert_safe_defaults(cfg);
	assert(g_motor_info_storage.last_load_status == MOTOR_INFO_STORAGE_ERR_EEPROM_READ);
	assert(s_i2c_send_calls == sends_before);
	assert(memcmp(snap, s_eeprom_mem, sizeof(snap)) == 0);
	/* Next healthy reboot recovers original calibrated 0.512f */
	sim_reboot();
	cfg = motor_info_storage_get();
	assert(g_motor_info_storage.last_load_status == MOTOR_INFO_STORAGE_OK);
	assert(fabsf(cfg->blocks.motor_calib.phase_resistance - 0.512f) < 1e-6f);
	assert(cfg->blocks.system.save_count == 4U);
	puts("PASS 6: persistent boot I2C failure uses safe RAM defaults and never overwrites EEPROM");

	/* 7. Persistent CRC corruption on BOTH slots NEVER overwrites EEPROM */
	s_eeprom_mem[MOTORINFO_EEPROM_START_ADDR + 0x90U] ^= 0xFFU;
	s_eeprom_mem[MOTORINFO_EEPROM_SLOT_B_ADDR + 0x90U] ^= 0xFFU;
	memcpy(snap, s_eeprom_mem, sizeof(snap));
	sends_before = s_i2c_send_calls;
	sim_reboot();
	cfg = motor_info_storage_get();
	assert_safe_defaults(cfg);
	assert(g_motor_info_storage.last_load_status == MOTOR_INFO_STORAGE_CRC_FAIL);
	assert(s_i2c_send_calls == sends_before);
	assert(memcmp(snap, s_eeprom_mem, sizeof(snap)) == 0);
	puts("PASS 7: corrupted non-blank EEPROM uses safe RAM defaults and never auto-overwrites");

	/* 8. Cross-version firmware (valid CRC, old config_version=5) NEVER overwrites EEPROM */
	memset(s_eeprom_mem, 0xFF, sizeof(s_eeprom_mem));
	motor_info_t old_v5;
	motor_info_init(&old_v5);
	motor_profile_apply_info_default(&old_v5);
	old_v5.blocks.system.config_version = 5U;
	old_v5.blocks.system.save_count = 9U;
	write_raw_record(MOTORINFO_EEPROM_START_ADDR, &old_v5, MOTORINFO_EEPROM_MAGIC, 0U);
	memcpy(snap, s_eeprom_mem, sizeof(snap));
	sends_before = s_i2c_send_calls;
	sim_reboot();
	cfg = motor_info_storage_get();
	assert_safe_defaults(cfg);
	assert(g_motor_info_storage.last_load_status == MOTOR_INFO_STORAGE_NO_DATA);
	assert(s_i2c_send_calls == sends_before);
	assert(memcmp(snap, s_eeprom_mem, sizeof(snap)) == 0);
	puts("PASS 8: cross-version config uses safe RAM defaults and preserves EEPROM");

	/* 9. Legacy single-slot upgrade + zero-threshold self-healing */
	memset(s_eeprom_mem, 0xAA, sizeof(s_eeprom_mem)); /* Slot B holds non-blank garbage */
	motor_info_t legacy;
	motor_info_init(&legacy);
	motor_profile_apply_info_default(&legacy);
	legacy.blocks.system.save_count = 12U;
	legacy.blocks.motor_calib.phase_resistance = 0.777f;
	/* Simulate old firmware's broken zero protection thresholds */
	legacy.blocks.protect_comm.over_voltage_V = 0.0f;
	legacy.blocks.protect_comm.over_current_A = 0.0f;
	legacy.blocks.protect_comm.over_speed_rad_s = 0.0f;
	legacy.blocks.protect_comm.under_voltage_V = 0.0f; /* Valid explicit 0 */
	write_raw_record(MOTORINFO_EEPROM_START_ADDR, &legacy, MOTORINFO_EEPROM_MAGIC, 0U);
	sim_reboot();
	cfg = motor_info_storage_get();
	assert(g_motor_info_storage.last_load_status == MOTOR_INFO_STORAGE_OK);
	assert(g_motor_info_storage.eeprom_active_slot == 0);
	assert(g_motor_info_storage.eeprom_active_seq == 12U);
	assert(cfg->blocks.system.save_count == 12U);
	assert(fabsf(cfg->blocks.motor_calib.phase_resistance - 0.777f) < 1e-6f);
	/* Broken zero thresholds patched; explicit under_voltage_V=0 preserved */
	assert(cfg->blocks.protect_comm.over_voltage_V == 58.0f);
	assert(cfg->blocks.protect_comm.over_current_A >= 20.0f);
	assert(cfg->blocks.protect_comm.over_speed_rad_s == 400.0f);
	assert(cfg->blocks.protect_comm.under_voltage_V == 0.0f);
	/* First save after upgrade writes Slot B with seq=13, keeping legacy Slot A intact */
	cfg->blocks.motor_calib.phase_resistance = 0.888f;
	assert(motor_info_storage_save(cfg, 0U) == MOTOR_INFO_STORAGE_OK);
	assert(g_motor_info_storage.eeprom_active_slot == 1);
	assert(g_motor_info_storage.eeprom_active_seq == 13U);
	assert(cfg->blocks.system.save_count == 13U);
	/* Next reboot picks Slot B over legacy Slot A */
	sim_reboot();
	cfg = motor_info_storage_get();
	assert(g_motor_info_storage.eeprom_active_slot == 1);
	assert(g_motor_info_storage.eeprom_active_seq == 13U);
	assert(fabsf(cfg->blocks.motor_calib.phase_resistance - 0.888f) < 1e-6f);
	puts("PASS 9: legacy single-slot upgrade and zero-threshold self-healing");

	/* 10. Explicit 0xED erase clears both slots and resets dual-slot state */
	assert(dev_eeprom.erase_all(&dev_eeprom) == DEV_EOK);
	motor_info_storage_on_eeprom_erased();
	assert(g_motor_info_storage.eeprom_active_slot == -1);
	assert(g_motor_info_storage.eeprom_active_seq == 0U);
	assert(buf_all_byte(s_eeprom_mem, SIM_EEPROM_SIZE, 0xFFU));
	sim_reboot();
	cfg = motor_info_storage_get();
	assert_safe_defaults(cfg);
	assert(cfg->blocks.system.save_count == 1U);
	assert(g_motor_info_storage.eeprom_active_slot == 0);
	assert(g_motor_info_storage.eeprom_active_seq == 1U);
	puts("PASS 10: explicit erase_all wipes both slots and clean boot re-initializes Slot A");

	return 0;
}
