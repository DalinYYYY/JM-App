/**
 * @file        motor_info_storage.c
 * @brief       motor_info Flash 持久化设备对象实现
 *
 * @author      Dalin (dalinyy@163.com)
 * @version     3.0
 * @date        2026-07-02
 *
 * @copyright   Copyright (c) 2026 RuidiculousTech.co, Ltd. All rights reserved.
 *
 * @par 修改日志:
 * | 日期       | 版本 | 作者  | 修改内容                                                      |
 * |------------|------|-------|-------------------------------------------------------------|
 * | 2026-07-02 | 1.0  | Dalin | 初始创建                                                      |
 * | 2026-07-02 | 2.0  | Dalin | 按 C-OOP 规范重构:加 status_t 枚举/deinit/契约文档         |
 * | 2026-07-02 | 3.0  | Dalin | 改设备对象模式:ops 方法表+extern 单例+组合 dev_flash 子设备  |
 *
 * @note        本文件遵循《嵌入式C代码规范V1.0》及 C-OOP 设备对象开发规范
 */
#include "motor_info_storage.h"
#if defined(JM_OTA_CE)
#include "jm_ota_app.h"
#endif

#if defined(USE_DEV_FLASH)

#include "utils.h"
#include "motor_profile.h" /* motor_profile_apply_info: 编译期电机电气身份覆盖 */
#include "assert_report.h"
#include <string.h>
#if defined(USE_DEV_EEPROM)
#include "dev_eeprom.h" /* 可选 EEPROM 双备份 */
#endif

/* motor_info_t = 1024B = 128 个 u64 */
#define MOTORINFO_LEN_U64 (PARAM_AREA_SIZE / 8U)

/* ===== 全局单例定义（外部经 extern 引用） ===== */
motor_info_storage_t g_motor_info_storage;

/* ===== 内部 CRC32 工具（私有 static 函数，不通过 ops） ===== */

/* 静态 CRC 计算缓冲: 避免在 motorinfo_ops_save 嵌套调用时栈上分配 1024B
 * 导致主栈(2KB)溢出触发 MemManage_Handler。
 * 单线程使用(初始化阶段 + 命令处理), 无需重入保护。*/
static motor_info_t s_crc_tmp;
static uint32_t s_runtime_last_ms;
static uint16_t s_runtime_fraction_ms;
static bool s_runtime_started;

#if defined(USE_DEV_EEPROM)
/* EEPROM 回读校验独立缓冲: 与 s_crc_tmp(写入源)分离, 使全量比对成为可能——
 * 若复用 s_crc_tmp, 回读会覆盖写入意图, 静默写失败时校验对旧数据自洽通过 */
static motor_info_t s_readback;
#endif

#if defined(USE_DEV_EEPROM) || MOTORINFO_FLASH_BACKUP_ENABLE
/**
 * @brief  计算 motor_info_t 的 CRC32（跳过 header.crc32 字段）
 * @details 拷贝到静态缓冲 → crc32 置零 → 对 1024B 用 utils_crc32c 求值
 * @note   使用静态缓冲替代栈分配, 避免 save 路径 1024B 嵌套栈占用。
 */
static uint32_t motorinfo_crc32_compute(const motor_info_t *cfg)
{
	memcpy(&s_crc_tmp, cfg, PARAM_AREA_SIZE);
	s_crc_tmp.blocks.header.crc32 = 0U;
	return utils_crc32c(s_crc_tmp.raw, PARAM_AREA_SIZE);
}

/**
 * @brief  三重校验：config_version → CRC32 → 字段范围
 * @return MOTOR_INFO_STORAGE_OK / NO_DATA / CRC_FAIL / RANGE_FAIL
 */
static motor_info_storage_status_t motorinfo_verify(const motor_info_t *cfg)
{
	/* config_version 校验：profile 版本不匹配视为无有效数据（触发重新初始化） */
	if (cfg->blocks.system.config_version != MOTOR_PROFILE_CONFIG_VERSION)
		return MOTOR_INFO_STORAGE_NO_DATA;

	/* 先保存存储的 crc32 再计算：motorinfo_crc32_compute 复用 s_crc_tmp 作为工作区，
	 * 当 cfg==&s_crc_tmp（save 回读校验路径）时会先清零 cfg->crc32，
	 * 若直接比较会因左侧被清零而恒失败。 */
	uint32_t stored_crc = cfg->blocks.header.crc32;
	if (stored_crc != motorinfo_crc32_compute(cfg))
		return MOTOR_INFO_STORAGE_CRC_FAIL;

	if (motor_info_validate(cfg) != 0)
		return MOTOR_INFO_STORAGE_RANGE_FAIL;

	return MOTOR_INFO_STORAGE_OK;
}
#endif

#if defined(USE_DEV_EEPROM)
/* 上电加载重试次数(覆盖瞬态 I2C 误码/上电临界就绪) */
#define MOTOR_INFO_LOAD_MAX_RETRY 3U

typedef enum
{
	EEPROM_SLOT_OK = 0,      /* magic + CRC + version + range 全通过 */
	EEPROM_SLOT_BLANK,       /* I2C 读成功且整槽全 0xFF 或全 0x00(全新空片或 0xED 擦除态) */
	EEPROM_SLOT_VERSION_OLD, /* magic + CRC 合法但 config_version 与当前固件不匹配 */
	EEPROM_SLOT_INVALID,     /* 非空但 magic/CRC/范围校验失败 */
	EEPROM_SLOT_IO_ERR,      /* I2C 读失败或设备未就绪 */
} eeprom_slot_state_t;

static bool motorinfo_buf_is_blank(const uint8_t *buf, uint32_t len)
{
	uint8_t first = buf[0];
	if (first != 0xFFU && first != 0x00U)
		return false;
	for (uint32_t i = 1U; i < len; i++)
	{
		if (buf[i] != first)
			return false;
	}
	return true;
}

static bool motorinfo_eeprom_has_dual_slot(const dev_eeprom_t *dev)
{
	return (dev != NULL) && (dev->total_size >= (MOTORINFO_EEPROM_START_ADDR + 2U * PARAM_AREA_SIZE));
}

static uint32_t motorinfo_slot_effective_seq(const motor_info_t *cfg)
{
	uint32_t tag = cfg->blocks.header.reserved[1];
	return (tag != 0U) ? tag : cfg->blocks.system.save_count;
}

static bool motorinfo_slot_b_is_newer(const motor_info_t *slot_a, const motor_info_t *slot_b)
{
	uint32_t tag_a = slot_a->blocks.header.reserved[1];
	uint32_t tag_b = slot_b->blocks.header.reserved[1];
	/* 带双槽序号(tag!=0)的新记录恒新于旧单槽遗留记录(tag==0) */
	if ((tag_a == 0U) != (tag_b == 0U))
		return (tag_b != 0U);
	uint32_t seq_a = motorinfo_slot_effective_seq(slot_a);
	uint32_t seq_b = motorinfo_slot_effective_seq(slot_b);
	if (seq_b != seq_a)
		return ((int32_t)(seq_b - seq_a) > 0);
	return (slot_b->blocks.system.save_count > slot_a->blocks.system.save_count);
}

/**
 * @brief  从指定 EEPROM 槽读取并校验(含重试)，精细区分空片/旧版/损坏/总线错误
 */
static eeprom_slot_state_t motorinfo_eeprom_load_slot(dev_eeprom_t *dev, uint32_t addr, motor_info_t *cfg,
                                                      motor_info_storage_status_t *out_status)
{
	eeprom_slot_state_t state = EEPROM_SLOT_IO_ERR;
	motor_info_storage_status_t st = MOTOR_INFO_STORAGE_NO_DATA;

	for (uint8_t attempt = 0U; attempt < MOTOR_INFO_LOAD_MAX_RETRY; attempt++)
	{
		if (dev->read(dev, addr, (uint8_t *)cfg, PARAM_AREA_SIZE) != DEV_EOK)
		{
			state = EEPROM_SLOT_IO_ERR;
			st = MOTOR_INFO_STORAGE_ERR_EEPROM_READ;
			continue;
		}

		if (motorinfo_buf_is_blank(cfg->raw, PARAM_AREA_SIZE))
		{
			state = EEPROM_SLOT_BLANK;
			st = MOTOR_INFO_STORAGE_NO_DATA;
			break;
		}

		if (cfg->blocks.header.reserved[0] != MOTORINFO_EEPROM_MAGIC)
		{
			state = EEPROM_SLOT_INVALID;
			st = MOTOR_INFO_STORAGE_NO_DATA;
			continue;
		}

		/* 先验 CRC 再验 config_version，防止瞬态位错把版本号打坏而跳过重试 */
		uint32_t stored_crc = cfg->blocks.header.crc32;
		if (stored_crc != motorinfo_crc32_compute(cfg))
		{
			state = EEPROM_SLOT_INVALID;
			st = MOTOR_INFO_STORAGE_CRC_FAIL;
			continue;
		}

		if (cfg->blocks.system.config_version != MOTOR_PROFILE_CONFIG_VERSION)
		{
			state = EEPROM_SLOT_VERSION_OLD;
			st = MOTOR_INFO_STORAGE_NO_DATA;
			break;
		}

		if (motor_info_validate(cfg) != 0)
		{
			state = EEPROM_SLOT_INVALID;
			st = MOTOR_INFO_STORAGE_RANGE_FAIL;
			break;
		}

		state = EEPROM_SLOT_OK;
		st = MOTOR_INFO_STORAGE_OK;
		break;
	}

	if (out_status != NULL)
		*out_status = st;
	return state;
}

/**
 * @brief  从 EEPROM A/B 双槽择优加载最新有效配置；容量 <2KB 时自动退化为单槽
 * @param  out_all_blank  输出：是否确认所有槽均为空片(全 0xFF/全 0x00)
 */
static motor_info_storage_status_t motorinfo_eeprom_load_best(struct motor_info_storage *pobj, motor_info_t *cfg,
                                                              bool *out_all_blank)
{
	if (out_all_blank != NULL)
		*out_all_blank = false;
	if (pobj == NULL || pobj->eeprom_dev == NULL || cfg == NULL)
		return MOTOR_INFO_STORAGE_ERR_ARG;

	dev_eeprom_t *dev = pobj->eeprom_dev;
	bool ready = false;
	for (uint8_t attempt = 0U; attempt < MOTOR_INFO_LOAD_MAX_RETRY; attempt++)
	{
		if (dev->is_ready(dev))
		{
			ready = true;
			break;
		}
	}
	if (!ready)
		return MOTOR_INFO_STORAGE_ERR_EEPROM_READ;

	motor_info_storage_status_t st_a = MOTOR_INFO_STORAGE_NO_DATA;
	eeprom_slot_state_t state_a = motorinfo_eeprom_load_slot(dev, MOTORINFO_EEPROM_START_ADDR, cfg, &st_a);

	if (!motorinfo_eeprom_has_dual_slot(dev))
	{
		if (state_a == EEPROM_SLOT_OK)
		{
			pobj->eeprom_active_slot = 0;
			pobj->eeprom_active_seq = motorinfo_slot_effective_seq(cfg);
			return MOTOR_INFO_STORAGE_OK;
		}
		if (out_all_blank != NULL)
			*out_all_blank = (state_a == EEPROM_SLOT_BLANK);
		return st_a;
	}

	motor_info_storage_status_t st_b = MOTOR_INFO_STORAGE_NO_DATA;
	eeprom_slot_state_t state_b = motorinfo_eeprom_load_slot(dev, MOTORINFO_EEPROM_SLOT_B_ADDR, &s_readback, &st_b);

	if (state_a == EEPROM_SLOT_OK && state_b == EEPROM_SLOT_OK)
	{
		if (motorinfo_slot_b_is_newer(cfg, &s_readback))
		{
			memcpy(cfg, &s_readback, PARAM_AREA_SIZE);
			pobj->eeprom_active_slot = 1;
		}
		else
		{
			pobj->eeprom_active_slot = 0;
		}
		pobj->eeprom_active_seq = motorinfo_slot_effective_seq(cfg);
		return MOTOR_INFO_STORAGE_OK;
	}
	if (state_a == EEPROM_SLOT_OK)
	{
		pobj->eeprom_active_slot = 0;
		pobj->eeprom_active_seq = motorinfo_slot_effective_seq(cfg);
		return MOTOR_INFO_STORAGE_OK;
	}
	if (state_b == EEPROM_SLOT_OK)
	{
		memcpy(cfg, &s_readback, PARAM_AREA_SIZE);
		pobj->eeprom_active_slot = 1;
		pobj->eeprom_active_seq = motorinfo_slot_effective_seq(cfg);
		return MOTOR_INFO_STORAGE_OK;
	}

	/* 两槽均无效：仅当两槽均读出为全空(全 0xFF 或全 0x00)时才允许路径 B 自动回写 */
	if (out_all_blank != NULL)
		*out_all_blank = (state_a == EEPROM_SLOT_BLANK && state_b == EEPROM_SLOT_BLANK);

	if (state_a == EEPROM_SLOT_IO_ERR || state_b == EEPROM_SLOT_IO_ERR)
		return MOTOR_INFO_STORAGE_ERR_EEPROM_READ;
	if (st_a == MOTOR_INFO_STORAGE_CRC_FAIL || st_b == MOTOR_INFO_STORAGE_CRC_FAIL)
		return MOTOR_INFO_STORAGE_CRC_FAIL;
	if (st_a == MOTOR_INFO_STORAGE_RANGE_FAIL || st_b == MOTOR_INFO_STORAGE_RANGE_FAIL)
		return MOTOR_INFO_STORAGE_RANGE_FAIL;
	return MOTOR_INFO_STORAGE_NO_DATA;
}

/**
 * @brief  将 motor_info 配置整块写入指定 EEPROM 槽 + 全量回读比对与校验
 * @details magic 与槽序号已由调用方内嵌于 header.reserved[0..1] 随数据一并落盘。
 * @return OK / ERR_EEPROM_WRITE / ERR_EEPROM_VERIFY
 */
static motor_info_storage_status_t motorinfo_eeprom_save_slot(dev_eeprom_t *dev, uint32_t addr, const motor_info_t *cfg)
{
	if (dev == NULL || cfg == NULL)
		return MOTOR_INFO_STORAGE_ERR_ARG;

	if (dev->write(dev, addr, (const uint8_t *)cfg, PARAM_AREA_SIZE) != DEV_EOK)
		return MOTOR_INFO_STORAGE_ERR_EEPROM_WRITE;

	/* 回读校验: 读进独立缓冲, 与写入源 cfg(s_crc_tmp) 全量比对后再走校验链。
	 * 全量比对可捕获"I2C 层 ACK 但数据未落盘"的静默失败(此时回读得到
	 * 旧记录, 旧 CRC 配旧数据自洽通过, 仅靠 CRC 校验无法发现) */
	if (dev->read(dev, addr, s_readback.raw, PARAM_AREA_SIZE) != DEV_EOK)
		return MOTOR_INFO_STORAGE_ERR_EEPROM_VERIFY;
	if (memcmp(s_readback.raw, cfg->raw, PARAM_AREA_SIZE) != 0)
		return MOTOR_INFO_STORAGE_ERR_EEPROM_VERIFY;
	if (motorinfo_verify(&s_readback) != MOTOR_INFO_STORAGE_OK)
		return MOTOR_INFO_STORAGE_ERR_EEPROM_VERIFY;

	return MOTOR_INFO_STORAGE_OK;
}
#endif /* USE_DEV_EEPROM */

/* ===== ops 方法实现（static，只通过 ops 表对外暴露） ===== */

/**
 * @brief  取全局 motor_info 句柄
 * @note   包装函数已做 pobj/ops 检查，此处直接访问字段
 */
static motor_info_t *motorinfo_ops_get(struct motor_info_storage *pobj)
{
	return &pobj->motor_info;
}

/**
 * @brief  内部加载入口：返回存储状态并输出是否允许路径 B 自动回写默认配置
 */
static motor_info_storage_status_t motorinfo_load_internal(struct motor_info_storage *pobj, motor_info_t *cfg,
                                                           bool *out_allow_default_save)
{
	if (out_allow_default_save != NULL)
		*out_allow_default_save = false;
	if (cfg == NULL)
		return MOTOR_INFO_STORAGE_ERR_ARG;
	if (!pobj->inited)
		return MOTOR_INFO_STORAGE_ERR_INIT;

#if defined(USE_DEV_EEPROM)
	motor_info_storage_status_t er = MOTOR_INFO_STORAGE_ERR_EEPROM_READ;
	bool eeprom_all_blank = false;
	if (pobj->eeprom_dev != NULL)
	{
		er = motorinfo_eeprom_load_best(pobj, cfg, &eeprom_all_blank);
		if (er == MOTOR_INFO_STORAGE_OK)
			return MOTOR_INFO_STORAGE_OK;
	}
#endif

#if MOTORINFO_FLASH_BACKUP_ENABLE
	/* 从 dev_flash 读 1024B = 128 u64，offset=0 */
	int rc = pobj->flash_dev.flash_read(&pobj->flash_dev, 0, (u64 *)cfg, MOTORINFO_LEN_U64);
	if (rc != DEV_EOK)
		return MOTOR_INFO_STORAGE_ERR_FLASH;

	/* 三重校验：config_version → CRC32 → 字段范围 */
	motor_info_storage_status_t fr = motorinfo_verify(cfg);
	if (fr == MOTOR_INFO_STORAGE_OK)
		return MOTOR_INFO_STORAGE_OK;
#if defined(USE_DEV_EEPROM)
	if (out_allow_default_save != NULL)
		*out_allow_default_save = eeprom_all_blank;
#else
	if (out_allow_default_save != NULL)
		*out_allow_default_save = (fr == MOTOR_INFO_STORAGE_NO_DATA);
#endif
	return fr;
#else
	/* Flash 备份屏蔽: 仅 EEPROM 存储，只有确认全空片才允许上电自动回写 */
#if defined(USE_DEV_EEPROM)
	if (out_allow_default_save != NULL)
		*out_allow_default_save = eeprom_all_blank;
	return er;
#else
	return MOTOR_INFO_STORAGE_NO_DATA;
#endif
#endif
}

/**
 * @brief  加载 motor_info 配置(EEPROM A/B 双槽优先, Flash 备份回退由宏门控)
 */
static motor_info_storage_status_t motorinfo_ops_load(struct motor_info_storage *pobj, motor_info_t *cfg)
{
	return motorinfo_load_internal(pobj, cfg, NULL);
}

/**
 * @brief  将 motor_info 配置保存到 EEPROM(默认) + 可选 Flash 备份
 *
 * @param  flags 存储目标标志(MOTORINFO_SAVE_FLAG_* 位或):
 *               0 = 仅写 EEPROM(上电优先加载, 默认);
 *               MOTORINFO_SAVE_FLAG_FLASH = 追加写 Flash 备份
 *               (由 MOTORINFO_FLASH_BACKUP_ENABLE 门控, 屏蔽时该位被忽略仅写 EEPROM)。
 *
 * @details 固化次数 save_count 每次固化(0xEA 保存)都递增, 记录固化总次数;
 *          无论是否写 Flash 备份都计数(默认 EEPROM 保存也算一次固化)。
 *          EEPROM 与 Flash 落盘数据保持一致(共用 s_crc_tmp 构造的递增计数+CRC)。
 *          EEPROM 成功即视为固化成功(Flash 失败不阻断); EEPROM 未启用时回退 Flash 结果。
 *          全程零栈上大块分配(避免 1024B motor_info_t 嵌套栈占用触发 MemManage)。
 *
 * @note   Flash 写入失败重试: 最多 3 次重试, 每次重试前重新计算 CRC32。
 *         重试全部失败后记 ERR_FLASH_WRITE; 回读校验失败记 ERR_FLASH_VERIFY。
 *         EEPROM 写/回读校验失败返回 ERR_EEPROM_WRITE / ERR_EEPROM_VERIFY。
 *         重试间隔约 1ms(给 Flash 控制器恢复时间), 总最坏耗时约 90ms(3*30ms)。
 */

static motor_info_storage_status_t motorinfo_ops_save(struct motor_info_storage *pobj, const motor_info_t *cfg, uint32_t flags)
{
#if defined(JM_OTA_CE)
	if (jm_ota_app_holding())
		return MOTOR_INFO_STORAGE_ERR_INIT;
#endif
/* 最大重试次数 */
#define MOTOR_INFO_SAVE_MAX_RETRY 3u
#if !MOTORINFO_FLASH_BACKUP_ENABLE
	(void)flags;
#endif

	if (cfg == NULL)
		return MOTOR_INFO_STORAGE_ERR_ARG;

	/* 1. 保存前必须通过范围校验。若允许无效数据落盘，本次 save
	 *    虽会成功，但下次上电必然在 motorinfo_verify() 中失败并重走默认路径。 */
	int vrc = motor_info_validate(cfg);
	if (vrc != 0)
		return (motor_info_storage_status_t)vrc;

	/* 1.5 确定 EEPROM 可用性, 并据此决定是否写 Flash:
	 *     - 显式带 FLASH 标志: 写 EEPROM + Flash 备份;
	 *     - EEPROM 设备不可用: 回退写 Flash(保证无 EEPROM 板子数据不丢);
	 *     - 默认(无标志且 EEPROM 可用): 仅写 EEPROM, 不碰 Flash。 */
#if defined(USE_DEV_EEPROM)
	bool eeprom_ready = (pobj->eeprom_dev != NULL) && pobj->eeprom_dev->is_ready(pobj->eeprom_dev);
#else
	bool eeprom_ready = false;
#endif
#if MOTORINFO_FLASH_BACKUP_ENABLE
	/* Flash 与 EEPROM 均不可用才拒绝: EEPROM 主存储不应被 Flash 状态连坐
	 * (dev_flash init 失败时 EEPROM 仍可独立完成固化) */
	if (!pobj->inited && !eeprom_ready)
		return MOTOR_INFO_STORAGE_ERR_INIT;
	bool write_flash = (((flags & MOTORINFO_SAVE_FLAG_FLASH) != 0u) || !eeprom_ready) && pobj->inited;
#else
	/* Flash 备份屏蔽: 仅 EEPROM 存储, EEPROM 不可用直接失败;
	 * flags 的 FLASH 备份位被忽略 */
	if (!eeprom_ready)
		return MOTOR_INFO_STORAGE_ERR_INIT;
#endif

	/* 2. 固化次数自增并超限保护: 每次固化(0xEA 保存)都递增, 记录固化总次数。
	 *    (无论是否写 Flash 备份, 默认 EEPROM 保存也算一次固化) */
	memcpy(&s_crc_tmp, cfg, PARAM_AREA_SIZE);
	/* 计数从存储服务的当前实例取得，外部 staged 配置不能清零或伪造。 */
	uint32_t new_save_count = pobj->motor_info.blocks.system.save_count;
	uint32_t runtime_s = pobj->motor_info.blocks.system.total_runtime_s;
	if (new_save_count >= MOTORINFO_SAVE_LIMIT)
		return MOTOR_INFO_STORAGE_ERR_SAVE_LIMIT;
	new_save_count += 1u;

	/* 2.5 计算 EEPROM 目标槽与递增序号(A/B 交替写入非活动槽，保护当前有效槽不被破坏) */
#if defined(USE_DEV_EEPROM)
	int8_t target_slot = 0;
	uint32_t target_addr = MOTORINFO_EEPROM_START_ADDR;
	uint32_t next_seq = 0U;
	if (eeprom_ready && motorinfo_eeprom_has_dual_slot(pobj->eeprom_dev))
	{
		target_slot = (pobj->eeprom_active_slot == 0) ? 1 : 0;
		target_addr = (target_slot == 0) ? MOTORINFO_EEPROM_START_ADDR : MOTORINFO_EEPROM_SLOT_B_ADDR;
		next_seq = pobj->eeprom_active_seq + 1U;
		if (next_seq == 0U)
			next_seq = 1U; /* 0 预留给旧单槽遗留数据 */
	}
#endif

	/* 3. 构造待落盘数据（单次构造，EEPROM/Flash 共用）：
	 *    固化次数自增 + config_version 由存储层强制当前版本(与 save_count
	 *    同为存储元数据, 不依赖调用方 RAM 状态; 否则恢复默认/写参数路径
	 *    清掉版本号后, 固化数据会在回读校验中版本不符) + magic/槽序号内嵌于
	 *    header.reserved[0..1](入 CRC) + 原地重算 CRC32
	 *    (复用 s_crc_tmp 避免栈上 1024B 分配) */
	memcpy(&s_crc_tmp, cfg, PARAM_AREA_SIZE);
	s_crc_tmp.blocks.system.save_count = new_save_count;
	s_crc_tmp.blocks.system.total_runtime_s = runtime_s;
	s_crc_tmp.blocks.system.config_version = MOTOR_PROFILE_CONFIG_VERSION;
	s_crc_tmp.blocks.header.reserved[0] = MOTORINFO_EEPROM_MAGIC;
#if defined(USE_DEV_EEPROM)
	s_crc_tmp.blocks.header.reserved[1] = next_seq;
#else
	s_crc_tmp.blocks.header.reserved[1] = 0U;
#endif
	s_crc_tmp.blocks.header.crc32 = 0U;
	s_crc_tmp.blocks.header.crc32 = utils_crc32c(s_crc_tmp.raw, PARAM_AREA_SIZE);

	/* 4. 写 EEPROM（主存储，独立于 Flash）：写入非活动槽并全量回读校验。
	 *    写/校验失败时活动槽未被触碰，旧配置仍完整可恢复。 */
	motor_info_storage_status_t eeprom_ret = MOTOR_INFO_STORAGE_OK;
#if defined(USE_DEV_EEPROM)
	if (eeprom_ready)
	{
		eeprom_ret = motorinfo_eeprom_save_slot(pobj->eeprom_dev, target_addr, &s_crc_tmp);
	}
#endif

#if MOTORINFO_FLASH_BACKUP_ENABLE
	/* 5. 写 Flash（备份，3 次重试；结果记录到 flash_ret，不阻断 EEPROM 结果） */
	motor_info_storage_status_t flash_ret = MOTOR_INFO_STORAGE_OK;
	if (write_flash)
	{
		for (uint8_t attempt = 0u; attempt < MOTOR_INFO_SAVE_MAX_RETRY; attempt++)
		{
			/* 重新构造 s_crc_tmp（固化计数 + 版本强制 + 内嵌 magic + 重算 CRC），EEPROM 已完成的写入不受影响 */
			memcpy(&s_crc_tmp, cfg, PARAM_AREA_SIZE);
			s_crc_tmp.blocks.system.save_count = new_save_count;
			s_crc_tmp.blocks.system.total_runtime_s = runtime_s;
			s_crc_tmp.blocks.system.config_version = MOTOR_PROFILE_CONFIG_VERSION;
			s_crc_tmp.blocks.header.reserved[0] = MOTORINFO_EEPROM_MAGIC;
#if defined(USE_DEV_EEPROM)
			s_crc_tmp.blocks.header.reserved[1] = next_seq;
#else
			s_crc_tmp.blocks.header.reserved[1] = 0U;
#endif
			s_crc_tmp.blocks.header.crc32 = 0U;
			s_crc_tmp.blocks.header.crc32 = utils_crc32c(s_crc_tmp.raw, PARAM_AREA_SIZE);

			/* 通过 dev_flash 写入(内部轮转扇区+磨损均衡，关中断约 10-30ms) */
			int rc = pobj->flash_dev.flash_write(&pobj->flash_dev, 0, (u64 *)&s_crc_tmp, MOTORINFO_LEN_U64);
			if (rc != DEV_EOK)
			{
				/* 擦写失败: 重试(最后一次失败则记 ERR_FLASH_WRITE) */
				if (attempt + 1u < MOTOR_INFO_SAVE_MAX_RETRY)
				{
					/* 重试间隔: 给 Flash 控制器恢复时间, 避免连续失败 */
					for (volatile uint32_t d = 0u; d < 1000u * SystemCoreClock / 1000000u; d++)
					{
					}
					continue;
				}
				flash_ret = MOTOR_INFO_STORAGE_ERR_FLASH_WRITE;
				break;
			}

			/* 回读并走与上电相同的校验链（复用 s_crc_tmp, 内部拷贝隔离原始 cfg） */
			rc = pobj->flash_dev.flash_read(&pobj->flash_dev, 0, (u64 *)&s_crc_tmp, MOTORINFO_LEN_U64);
			if (rc != DEV_EOK)
			{
				flash_ret = MOTOR_INFO_STORAGE_ERR_FLASH_VERIFY;
				break;
			}
			flash_ret = (motorinfo_verify(&s_crc_tmp) == MOTOR_INFO_STORAGE_OK) ? MOTOR_INFO_STORAGE_OK : MOTOR_INFO_STORAGE_ERR_FLASH_VERIFY;
			break;
		}
	}
#endif /* MOTORINFO_FLASH_BACKUP_ENABLE */

	/* 6. EEPROM(主)已启用则以 EEPROM 结果为准（成功即固化成功）；
	 *    未启用时回退 Flash 结果。 */
	motor_info_storage_status_t result;
	if (eeprom_ready)
		result = eeprom_ret;
#if MOTORINFO_FLASH_BACKUP_ENABLE
	else result = flash_ret;
#else
	else result = MOTOR_INFO_STORAGE_ERR_INIT; /* 不可达: eeprom_ready=false 已提前拦截 */
#endif
	/* 只在写入并回读校验成功后提交固化计数与活动槽位，失败保留原状态。 */
	if (result == MOTOR_INFO_STORAGE_OK)
	{
		pobj->motor_info.blocks.system.save_count = new_save_count;
#if defined(USE_DEV_EEPROM)
		if (eeprom_ready)
		{
			pobj->eeprom_active_slot = target_slot;
			pobj->eeprom_active_seq = next_seq;
		}
#endif
	}
	return result;
}

/* ===== 共享 static const ops 方法表（进 Flash 只读，所有实例共享） ===== */
static const motor_info_storage_ops_t s_motorinfo_ops = {
	.get = motorinfo_ops_get,
	.load = motorinfo_ops_load,
	.save = motorinfo_ops_save,
};

/* ===== 构造函数 + 生命周期 ===== */

/** @brief 构造 motor_info 存储设备对象并上电自动加载默认配置 */
motor_info_storage_status_t motor_info_storage_init(void)
{
	struct motor_info_storage *pobj = &g_motor_info_storage;

	/* 1. 装配 ops 方法表指针（一行装配所有方法） */
	pobj->ops = &s_motorinfo_ops;

	/* 2. 初始化 dev_flash 子设备(Flash 备份存储, 由 MOTORINFO_FLASH_BACKUP_ENABLE 门控) */
#if MOTORINFO_FLASH_BACKUP_ENABLE
	dev_flash_init(&pobj->flash_dev, MOTORINFO_FLASH_START_ADDR, MOTORINFO_FLASH_TOTAL_SIZE, MOTORINFO_FLASH_PAGE_SIZE);
	pobj->inited = pobj->flash_dev.inited ? true : false;
#else
	/* Flash 备份屏蔽: dev_flash 子设备不初始化, 存储仅走 EEPROM。
	 * inited 仅代表存储服务已装配, EEPROM 实际可用性由 save/load 运行期判定 */
	pobj->inited = true;
#endif

	/* 3. 加载全局 motor_info（上电自动加载，仅一次） */
	if (!pobj->motor_info_loaded)
	{
		bool need_init_default = true; /* 是否走默认初始化路径 */
		bool allow_default_save = false;
		motor_info_storage_status_t lr = MOTOR_INFO_STORAGE_NO_DATA;

#if defined(USE_DEV_EEPROM)
		pobj->eeprom_active_slot = -1;
		pobj->eeprom_active_seq = 0U;
#endif

		/* 路径A：从持久化介质加载（EEPROM A/B 双槽优先，其次可选 Flash）。 */
		if (pobj->inited)
		{
			lr = motorinfo_load_internal(pobj, &pobj->motor_info, &allow_default_save);
			if (lr == MOTOR_INFO_STORAGE_OK)
			{
				/* 存储数据有效（config_version + CRC + range 全通过）
				 * 直接用存储数据，不调用 motor_info_init
				 * apply_info(零值fallback)：未标定字段（零值）用 profile 补缺，
				 * 已标定字段（非零）保留存储中的标定值 */
				motor_profile_apply_info(&pobj->motor_info);
				need_init_default = false;
			}
		}
		pobj->last_load_status = lr;

		/* 路径B：介质无有效配置——RAM 填安全默认值；
		 * 仅当确认介质为全空片(全 0xFF/全 0x00)时才自动回写默认配置，
		 * 严禁在 I2C 通信异常 / CRC 损坏 / 版本不符时自动覆写原有 EEPROM 数据。 */
		if (need_init_default)
		{
			/* B1. 填默认值（header 元数据） */
			(void)motor_info_init(&pobj->motor_info);

			/* B2. profile 无条件覆盖（含安全保护阈值 + config_version） */
			motor_profile_apply_info_default(&pobj->motor_info);

			/* B3. 仅确认空片时回写存储；否则只保留 RAM 安全默认，不破坏 EEPROM */
			if (pobj->inited && allow_default_save)
			{
				(void)motorinfo_ops_save(pobj, &pobj->motor_info, 0u);
			}
		}

		pobj->motor_info_loaded = true;
	}

	return pobj->inited ? MOTOR_INFO_STORAGE_OK : MOTOR_INFO_STORAGE_ERR_FLASH;
}

/* ===== 对外包装函数（包装 ops 方法，集中处理 pobj/ops 检查） ===== */

/** @brief 获取全局 motor_info 实例句柄（包装 ops->get） */
motor_info_t *motor_info_storage_get(void)
{
	struct motor_info_storage *pobj = &g_motor_info_storage;
	if (pobj == NULL || pobj->ops == NULL || pobj->ops->get == NULL)
		return NULL;
	return pobj->ops->get(pobj);
}

/** @brief 累计 RUN/CALIB 工作秒数，仅更新 RAM，由正常固化请求持久化。 */
void motor_info_storage_poll_runtime(uint32_t now_ms, bool running)
{
	motor_info_t *cfg = motor_info_storage_get();
	if (cfg == NULL) return;
	if (!s_runtime_started)
	{
		s_runtime_last_ms = now_ms;
		s_runtime_started = true;
		return;
	}
	uint32_t elapsed_ms = now_ms - s_runtime_last_ms; /* 支持 tick 32位回绕。 */
	s_runtime_last_ms = now_ms;
	if (!running) return;
	uint32_t seconds = elapsed_ms / 1000u;
	uint32_t fraction = elapsed_ms % 1000u + s_runtime_fraction_ms;
	if (fraction >= 1000u) { seconds++; fraction -= 1000u; }
	s_runtime_fraction_ms = (uint16_t)fraction;
	uint32_t value = cfg->blocks.system.total_runtime_s;
	cfg->blocks.system.total_runtime_s = seconds > UINT32_MAX - value ? UINT32_MAX : value + seconds;
}

/** @brief 将 motor_info 配置保存到 EEPROM/Flash（包装 ops->save） */
motor_info_storage_status_t motor_info_storage_save(const motor_info_t *cfg, uint32_t flags)
{
	struct motor_info_storage *pobj = &g_motor_info_storage;
	if (pobj == NULL || pobj->ops == NULL || pobj->ops->save == NULL)
		return MOTOR_INFO_STORAGE_ERR_INIT;
	return pobj->ops->save(pobj, cfg, flags);
}

#if defined(USE_DEV_EEPROM)
/** @brief 显式全片擦除(0xED)后重置 A/B 双槽活动状态。 */
void motor_info_storage_on_eeprom_erased(void)
{
	g_motor_info_storage.eeprom_active_slot = -1;
	g_motor_info_storage.eeprom_active_seq = 0U;
}
#endif

/* ===== 强符号覆盖: jm_app_motor_info_storage_save =====
 * 覆盖 jm_proto_ops.c 中的 __weak jm_app_motor_info_storage_save()。
 * 协议层收到 0xEA 时调用本强符号，接收到 flags 后向下传递。
 * 返回值约定（与弱符号一致）：0=成功, >0=越界 param_id, <0=系统错误。*/
/** @brief 将协议固化请求转交存储后端，覆盖只做校验的默认弱实现。 */
motor_info_storage_status_t jm_app_motor_info_storage_save(const motor_info_t *cfg, uint32_t flags)
{
	return motor_info_storage_save(cfg, flags);
}

#endif /* USE_DEV_FLASH */
