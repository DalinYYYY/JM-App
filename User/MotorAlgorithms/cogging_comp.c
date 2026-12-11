/**
 * @file    cogging_comp.c
 * @brief   齿槽转矩补偿实现：查表插值 + dev_flash 表存储
 * @note    表 RAM 副本 2016B 静态分配；存储复用通用 dev_flash 设备
 *          （页擦写+扇区轮转磨损均衡），页参数来自板级宏（见 cogging_comp.h）。
 *          本模块不依赖 motor_param/DataHub，使能位与增益由调用方（级联控制层）
 *          每拍直传，运行期参数热更新即时生效。
 */

#include "cogging_comp.h"

#if defined(USE_DEV_FLASH) && COGGING_COMP_EN

#include "dev_flash.h"
#include "utils.h" /* utils_crc32c */
#include <stddef.h>
#include <math.h>

/* ===== RAM 表副本与有效标志（ZI 静态分配 ~2KB）===== */
static int16_t s_table[COGGING_TABLE_N];
static uint8_t s_valid;
static cogging_comp_diag_t s_diag;
static uint32_t s_issues;

/* ===== 待写表（ISR 登记 → 线程落盘）===== */
static int16_t s_pending[COGGING_TABLE_N];
static volatile uint8_t s_write_state; /* 0=idle 1=pending 2=写成功 3=写失败 */
static uint8_t s_pending_method;
static uint16_t s_pending_asym;
static uint8_t s_review_method, s_review_candidate, s_candidate_write_failed;
static uint32_t s_generation, s_active_token, s_pending_token;
static uint32_t s_active_data_crc, s_pending_data_crc, s_pending_rms;

static uint32_t next_token(void)
{
	if (++s_generation == 0u) ++s_generation;
	return s_generation;
}

/* ===== 独立 dev_flash 实例（页参数板级宏注入）===== */
static dev_flash_t s_flash;

/* 存储记录布局（254 u64 = 2032B，页数据区上限 2040B 内）*/
#define COGGING_REC_U64 254u
#define COGGING_HDR_U64 2u /* [0]=magic/n/ver  [1]=crc32 */

/* 拼装 u64 头: 低32=magic, [47:32]=table_n(16bit), [63:48]=ver(16bit) */
#define COGGING_HDR_U64_VAL \
	((uint64_t)COGGING_MAGIC | ((uint64_t)COGGING_TABLE_N << 32) | ((uint64_t)COGGING_VER << 48))

static u64 s_rec[COGGING_REC_U64]; /* 擦写静态缓冲(2KB): 避免栈上大块分配 */

/** @brief 表有效标志（RAM 表已通过校验加载） */
uint8_t cogging_comp_is_valid(void)
{
	return s_valid;
}

/** @brief 从 Flash 加载齿槽表并校验（magic/点数/CRC），更新 RAM 表与有效标志 */
static uint8_t load_record(uint8_t preserve)
{
	dev_flash_init(&s_flash, COGGING_FLASH_START_ADDR, COGGING_FLASH_TOTAL_SIZE,
				   COGGING_FLASH_PAGE_SIZE);

	if (!preserve)
	{
		s_valid = 0u;
		s_diag = (cogging_comp_diag_t){0};
		s_issues = 0u;
	}

	/* 读当前轮转扇区记录（空片/未写过时 magic 不符, init 定位失败读回全 FF）*/
	if (s_flash.flash_read(&s_flash, 0, s_rec, COGGING_REC_U64) != DEV_EOK)
		return 0u;

	/* 头校验: magic + 点数 + 版本（同时排除擦除态全 FF）
	 * 点数取 [47:32] 并掩掉高 16 位版本号: 不掩时会得到 (ver<<16)|n,
	 * 恒 != COGGING_TABLE_N, 所有有效表都会被拒绝 */
	if ((uint32_t)s_rec[0] != COGGING_MAGIC ||
		(uint32_t)((s_rec[0] >> 32) & 0xFFFFu) != COGGING_TABLE_N ||
		(uint32_t)((s_rec[0] >> 48) & 0xFFFFu) != COGGING_VER)
	{
		if ((uint32_t)s_rec[0] == COGGING_MAGIC) s_issues |= 1u << 3;
		return 0u;
	}

	/* CRC 校验: crc 字段置零后对全记录求值 */
	{
		uint64_t hdr_crc = s_rec[1];
		uint32_t crc;
		s_rec[1] &= 0xFFFFFFFF00000000ULL;
		crc = utils_crc32c((uint8_t *)s_rec, COGGING_REC_U64 * 8u);
		s_rec[1] = hdr_crc;
		if (crc != (uint32_t)hdr_crc)
		{
			s_issues |= 1u << 4;
			return 0u;
		}
	}

	/* 拷贝表数据（记录 u64 区起第 16B）
	 * 关中断原子换表: flush 落盘后 drv_flash_write 已重新开中断, reload 期间
	 * 电机可能重新使能, 防止控制 ISR 在拷贝中途读到半新半旧的表
	 * (s_valid 与表内容同临界区更新, ISR 要么全旧、要么全新) */
	{
		const uint8_t *src = (const uint8_t *)&s_rec[COGGING_HDR_U64];
		float sum = 0.0f;
		for (uint16_t i = 0u; i < COGGING_TABLE_N; i++)
		{
			float v = (float)(int16_t)(src[2u * i] | ((uint16_t)src[2u * i + 1u] << 8));
			sum += v * v;
		}
		uint32_t rms = (uint32_t)(sqrtf(sum / (float)COGGING_TABLE_N) + 0.5f);
		uint32_t data_crc = utils_crc32c((uint8_t *)src, COGGING_TABLE_BYTES);
		uint32_t primask = __get_PRIMASK();
		__disable_irq();
		for (uint16_t i = 0u; i < COGGING_TABLE_N; i++)
		{
			s_table[i] = (int16_t)(src[2u * i] | ((uint16_t)src[2u * i + 1u] << 8));
		}
		s_diag.method = (uint32_t)((s_rec[1] >> 32) & 0xFFu);
		s_diag.asym_ma = (uint32_t)((s_rec[1] >> 40) & 0xFFFFu);
		s_diag.crc32 = (uint32_t)s_rec[1];
		s_diag.rms_ma = rms;
		s_issues = 0u;
		s_valid = 1u;
		s_active_data_crc = data_crc;
		s_active_token = next_token();
		__set_PRIMASK(primask);
	}
	return 1u;
}

uint8_t cogging_comp_reload(void) { return load_record(0u); }

/** @brief 标定表落盘：整块擦写 Flash + 回读 CRC 校验 + 自动 reload */
static uint8_t write_record(const int16_t *table_ma, uint8_t method, uint16_t asym_ma)
{
	if (table_ma == NULL)
		return 0u;

	/* 确保 dev_flash 已初始化（幂等, 扫描定位轮转扇区）*/
	dev_flash_init(&s_flash, COGGING_FLASH_START_ADDR, COGGING_FLASH_TOTAL_SIZE,
				   COGGING_FLASH_PAGE_SIZE);

	/* 构造记录: 头 + crc 置零 + 表数据（int16 小端逐字节）*/
	s_rec[0] = COGGING_HDR_U64_VAL;
	s_rec[1] = ((uint64_t)method << 32) | ((uint64_t)asym_ma << 40);
	{
		uint8_t *dst = (uint8_t *)&s_rec[COGGING_HDR_U64];
		for (uint16_t i = 0u; i < COGGING_TABLE_N; i++)
		{
			uint16_t v = (uint16_t)table_ma[i];
			dst[2u * i] = (uint8_t)(v & 0xFFu);
			dst[2u * i + 1u] = (uint8_t)(v >> 8);
		}
	}
	s_rec[1] |= (uint64_t)utils_crc32c((uint8_t *)s_rec, COGGING_REC_U64 * 8u);

	/* dev_flash 写入: 自动轮转扇区+先擦后写(内部关中断约 10~40ms) */
	if (s_flash.flash_write(&s_flash, 0, s_rec, COGGING_REC_U64) != DEV_EOK)
		return 0u;

	/* 回读走加载校验链, 失败保持 RAM 旧状态 */
	return load_record(1u);
}

uint8_t cogging_comp_flash_write(const int16_t *table_ma)
{ return write_record(table_ma, 0u, 0u); }

/** @brief ISR 安全的待写表登记：拷贝表到静态缓冲并置待写标志（不碰 Flash） */
void cogging_comp_request_write(const int16_t *table_ma)
{ cogging_comp_request_write_ex(table_ma, 0u, 0u); }

void cogging_comp_request_write_ex(const int16_t *table_ma, uint8_t method, uint16_t asym_ma)
{
	if (table_ma == NULL || s_review_candidate || s_write_state == 1u)
		return;
	/* 拷贝完成后置标志(volatile): 线程读到 pending 时缓冲必然完整 */
	for (uint16_t i = 0u; i < COGGING_TABLE_N; i++)
		s_pending[i] = table_ma[i];
	s_pending_method = method;
	s_pending_asym = asym_ma;
	/* An armed session always enters review; never fall back to automatic saving. */
	uint8_t review = s_review_method != 0u;
	if (review)
	{
		float sum = 0.0f;
		for (uint16_t i = 0u; i < COGGING_TABLE_N; ++i)
			sum += (float)s_pending[i] * (float)s_pending[i];
		s_pending_rms = (uint32_t)(sqrtf(sum / COGGING_TABLE_N) + 0.5f);
		s_pending_data_crc = utils_crc32c((uint8_t *)s_pending, COGGING_TABLE_BYTES);
	}
	/* Publish a complete snapshot only after its samples and CRC are ready. */
	uint32_t primask = __get_PRIMASK();
	__disable_irq();
	s_pending_token = next_token();
	s_review_candidate = review;
	s_review_method = 0u;
	s_candidate_write_failed = 0u;
	s_write_state = review ? 4u : 1u;
	__set_PRIMASK(primask);
}

uint8_t cogging_comp_review_prepare(uint8_t method)
{
	if (method > 3u || s_review_candidate || s_write_state == 1u) return 0u;
	s_review_method = method;
	return 1u;
}

uint8_t cogging_comp_review_pending(void) { return s_review_candidate; }
uint8_t cogging_comp_review_write(void) { return s_review_candidate && s_write_state != 4u; }

uint8_t cogging_comp_review_commit(uint32_t token)
{
	if (!s_review_candidate || token == 0u || token != s_pending_token || s_write_state != 4u)
		return 0u;
	s_issues &= ~(1u << 2);
	s_candidate_write_failed = 0u;
	s_write_state = 1u;
	return 1u;
}

uint8_t cogging_comp_review_discard(uint32_t token)
{
	if (!s_review_candidate || token == 0u || token != s_pending_token || s_write_state != 4u)
		return 0u;
	/* After a failed erase/write the old persistent page may be damaged. Keep the
	 * candidate available for a successful retry instead of claiming Flash is unchanged. */
	if (s_candidate_write_failed) return 0u;
	s_review_candidate = 0u;
	s_write_state = 0u;
	s_review_method = 0u;
	return 1u;
}

void cogging_comp_result_info(uint8_t source, cogging_result_info_t *out)
{
	if (out == NULL) return;
	uint32_t primask = __get_PRIMASK();
	__disable_irq();
	*out = (cogging_result_info_t){0};
	out->state = s_write_state;
	out->flags = s_issues | (s_write_state == 1u ? 1u << 5 : 0u);
	if (source == 1u) {
		out->flags &= ~(1u << 2);
		if (s_candidate_write_failed) out->flags |= 1u << 2;
	}
	if (s_review_candidate) out->flags |= 1u << 6;
	if ((source == 0u && s_valid) || (source == 1u && s_review_candidate))
	{
		out->token = source == 0u ? s_active_token : s_pending_token;
		out->count = COGGING_TABLE_N;
		out->method = source == 0u ? (uint8_t)s_diag.method : s_pending_method;
		out->data_crc32 = source == 0u ? s_active_data_crc : s_pending_data_crc;
		out->record_crc32 = source == 0u ? s_diag.crc32 : 0u;
		out->rms_ma = source == 0u ? s_diag.rms_ma : s_pending_rms;
		out->asym_ma = source == 0u ? s_diag.asym_ma : s_pending_asym;
		out->flags |= 1u | ((uint32_t)out->method << 8);
	}
	__set_PRIMASK(primask);
}

uint8_t cogging_comp_result_read(uint8_t source, uint32_t token, uint16_t offset,
	uint8_t count, int16_t *out)
{
	uint8_t ok = 0u;
	if (out == NULL || count == 0u || count > 100u || offset >= COGGING_TABLE_N ||
		(uint32_t)offset + count > COGGING_TABLE_N) return 0u;
	uint32_t primask = __get_PRIMASK();
	__disable_irq();
	if (token != 0u && ((source == 0u && s_valid && token == s_active_token) ||
		(source == 1u && s_review_candidate && token == s_pending_token)))
	{
		const int16_t *table = source == 0u ? s_table : s_pending;
		for (uint8_t i = 0u; i < count; ++i) out[i] = table[offset + i];
		ok = 1u;
	}
	__set_PRIMASK(primask);
	return ok;
}

/** @brief 待写表落盘（若有登记）：擦写 Flash + 校验 + reload */
uint8_t cogging_comp_flush(void)
{
	uint8_t ok;
	if (s_write_state != 1u)
		return 0u;
	ok = write_record(s_pending, s_pending_method, s_pending_asym);
	if (!ok) {
		s_issues |= 1u << 2;
		if (s_review_candidate) s_candidate_write_failed = 1u;
	}
	s_write_state = ok ? 2u : 3u; /* 诊断状态: 线程读后回写使能参数 */
	return ok;
}

/** @brief 查询表落盘状态（诊断用） */
uint8_t cogging_comp_get_write_state(void)
{
	return s_write_state;
}

/** @brief 清除落盘状态（回到空闲） */
void cogging_comp_clear_write_state(void)
{
	/* A failed reviewed write remains available for retry/discard. */
	if (s_review_candidate && s_write_state == 3u) s_write_state = 4u;
	else if (s_write_state == 2u || s_write_state == 3u) {
		s_review_candidate = 0u;
		s_write_state = 0u;
	}
}

void cogging_comp_get_diagnostics(cogging_comp_diag_t *out, uint8_t enable, float gain)
{
	if (out == NULL) return;
	uint32_t primask = __get_PRIMASK();
	__disable_irq();
	*out = s_diag;
	out->status = s_issues | (s_valid ? 1u : 0u);
	if (s_valid && enable && isfinite(gain) && gain != 0.0f) out->status |= 1u << 1;
	if (s_write_state == 1u) out->status |= 1u << 5;
	if (s_review_candidate) out->status |= 1u << 6;
	__set_PRIMASK(primask);
	out->status |= out->method << 8;
}

/** @brief 查表前馈电流：线性插值 + 增益，theta 环绕 mod 2π */
float cogging_comp_current(float theta_mech, uint8_t enable, float gain)
{
	float u;
	float frac;
	int i;
	int i2;

	/* 快速路径: 单一可预测分支(表无效/未使能/零增益已在参数热应用时收敛至此) */
	if (s_valid == 0u || enable == 0u || gain == 0.0f || !isfinite(theta_mech) || !isfinite(gain))
		return 0.0f;

	/* 机械角 → 表索引(浮点), floor 分解出 [0,1) 插值系数(负角修正保证环形插值正确) */
	/* 动态扫描存区间均值，静态采样瞄准同一 bin 中心；减半格统一相位。 */
	if (theta_mech > 6.28318530718f || theta_mech < -6.28318530718f)
		theta_mech = fmodf(theta_mech, 6.28318530718f);
	u = theta_mech * ((float)COGGING_TABLE_N * 0.15915494309189535f) - 0.5f;
	i = (int)u;
	if (u < (float)i)
		i -= 1; /* floor: 负角向 -∞ 取整 */
	frac = u - (float)i;

	i %= (int)COGGING_TABLE_N;
	if (i < 0)
		i += (int)COGGING_TABLE_N;
	i2 = i + 1;
	if (i2 >= (int)COGGING_TABLE_N)
		i2 = 0;

	return (s_table[i] + (s_table[i2] - s_table[i]) * frac) * (gain * 0.001f);
}

#endif /* USE_DEV_FLASH && COGGING_COMP_EN */
