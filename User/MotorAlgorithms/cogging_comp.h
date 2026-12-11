/**
 * @file    cogging_comp.h
 * @brief   齿槽转矩补偿（查表前馈 + Flash 表存储，纯查表热路径 ISR 安全）
 * @note    齿槽转矩 T_cog(θm) 为机械角度周期函数，标定表存"补偿电流(mA，
 *          按标定时 Kt)"，运行时按机械角线性插值前馈。表由 L5.1 标定生成
 *          （位置爬行/静态逐点/速度闭环，正反平均减小摩擦偏差），存独立 Flash 区
 *          （COGGING_FLASH_* 板级宏，默认 motor_info 扇区紧邻下方）。
 *
 *          模块裁剪：COGGING_COMP_EN=0 时函数替换为恒 0 static inline，
 *          调用方无需条件编译，常量折叠后零 ROM/RAM/时间开销。
 *          实时性：current() 纯算术无阻塞，可在 ISR/控制环
 *          调用；reload()/flash_write() 含 Flash 擦写阻塞，严禁在控制环调用。
 *          通用性：全角度均匀索引，不假设极槽配合（1024 点级分辨率对
 *          LCM≤252 的常见极槽配合全谐波覆盖，见方案文档覆盖矩阵）。
 */

#ifndef __COGGING_COMP_H__
#define __COGGING_COMP_H__

#include <stdint.h>
#include "dev_config.h" /* USE_DEV_FLASH 门控 + 板级 COGGING_FLASH_* 覆盖 */

/* 0x99 readback snapshots. Samples are int16 mA at (i+0.5)*360/N degrees. */
typedef struct {
	uint32_t token, data_crc32, record_crc32, rms_ma, asym_ma, flags;
	uint16_t count;
	uint8_t method, state;
} cogging_result_info_t;

#if defined(USE_DEV_FLASH)

/* ===== 模块裁剪开关：1=启用 0=裁剪（输出恒 0）===== */
#ifndef COGGING_COMP_EN
#define COGGING_COMP_EN 1
#endif

/* ===== 表参数（存储布局与查表环绕强耦合，勿随意改动）===== */
#define COGGING_TABLE_N     1008u                          /* 点数（非 2 幂，环绕用条件修正）*/
#define COGGING_TABLE_BYTES (COGGING_TABLE_N * 2u)         /* int16 表字节数 2016B */
#define COGGING_MAGIC       0x31474743u                    /* "CGG1" 小端 */
/* v2: 表电流按真实转子角采样；拒绝旧强制坐标表，需重新标定。 */
#define COGGING_VER         2u

/* ===== 存储区板级配置（dev_config_board.h 可按板覆盖）=====
 * 默认 G474 双 Bank: 0x0804E000 单页 2KB 直写（无磨损均衡, 标定写入频率
 * 极低无需轮转; 页内擦写寿命 1 万次远超标定次数）。该页占用 Bank2 末 8KB
 * 的首 2KB, 其余 6KB 由链接脚本(.sct)声明为执行域还给代码区。
 * Keil ER_IROM2 须避开本页（见各板 .sct）。
 * ODrive(F405) 覆盖为独立大扇区（如 Sector10 0x080C0000/128KB 单扇区）。*/
#ifndef COGGING_FLASH_START_ADDR
#define COGGING_FLASH_START_ADDR 0x0804E000U
#endif
#ifndef COGGING_FLASH_TOTAL_SIZE
#define COGGING_FLASH_TOTAL_SIZE 0x00000800U /* 2KB 单页直写 */
#endif
#ifndef COGGING_FLASH_PAGE_SIZE
#define COGGING_FLASH_PAGE_SIZE 2048U
#endif

/* ===== 存储记录布局（2040B 页数据区上限内，共 2032B）=====
 *   u64 [0]: 头部 magic32("CGG1") | table_n<<32 | ver<<48
 *   u64 [1]: crc32(低32, 计算时仅低32置零) | method:u8 | asym_ma:u16 | reserved:u8
 *   252 u64: 1008 × int16 补偿电流(mA, 按标定时 Kt)                     */

#if COGGING_COMP_EN

typedef struct
{
	uint32_t method;   /* 0=旧扫描表/未知, 1=位置爬行, 2=静态逐点, 3=速度闭环 */
	uint32_t crc32;    /* 记录 CRC32C, 含表和方法元数据 */
	uint32_t rms_ma;
	uint32_t asym_ma;  /* 正反均值差的一半, mA */
	uint32_t status;   /* bit0有效 1输出条件 2落盘失败 3旧格式 4CRC损坏 5待写 6待确认 */
} cogging_comp_diag_t;

/**
 * @brief  从 Flash 加载齿槽表并校验（magic/点数/CRC），更新 RAM 表与有效标志
 * @return 1=表有效已加载, 0=无有效表（RAM 表清零, current 恒返回 0）
 * @note   阻塞（Flash 读 ~µs 级，无擦写）。初始化/标定写表后调用。
 */
uint8_t cogging_comp_reload(void);

/**
 * @brief  标定表落盘：整块擦写 Flash + 回读 CRC 校验 + 自动 reload
 * @param  table_ma 1008 点补偿电流(mA)
 * @return 1=成功, 0=写入/校验失败（RAM 表保持旧状态）
 * @note   **阻塞**：内部关中断擦写约 10~40ms，仅可在标定流程（非控制环）调用。
 */
uint8_t cogging_comp_flash_write(const int16_t *table_ma);

/**
 * @brief  ISR 安全的待写表登记：拷贝表到静态缓冲并置待写标志（不碰 Flash）
 * @param  table_ma 1008 点补偿电流(mA)
 * @note   可在标定 ISR 调用；实际擦写由 cogging_comp_flush() 在线程上下文完成。
 */
void cogging_comp_request_write(const int16_t *table_ma);

/** @brief 登记表及标定来源；沿用 v2 页布局，元数据也受 CRC32C 保护。 */
void cogging_comp_request_write_ex(const int16_t *table_ma, uint8_t method, uint16_t asym_ma);

/** @brief 查询已加载表的诊断；待写新表不会覆盖旧表的来源与 RMS。 */
void cogging_comp_get_diagnostics(cogging_comp_diag_t *out, uint8_t enable, float gain);

/* Opt-in review: a staged result never replaces the active table until committed.
 * State 4 means awaiting review. Caller must enforce IDLE before commit. */
uint8_t cogging_comp_review_prepare(uint8_t method);
uint8_t cogging_comp_review_pending(void);
uint8_t cogging_comp_review_write(void);
uint8_t cogging_comp_review_commit(uint32_t token);
uint8_t cogging_comp_review_discard(uint32_t token);
void cogging_comp_result_info(uint8_t source, cogging_result_info_t *out);
uint8_t cogging_comp_result_read(uint8_t source, uint32_t token, uint16_t offset,
	uint8_t count, int16_t *out);

/**
 * @brief  待写表落盘（若有登记）：擦写 Flash + 校验 + reload
 * @return 1=本次完成落盘且校验通过, 0=无待写或写失败
 * @note   **阻塞**（Flash 擦写 10~40ms）：仅限线程上下文（如 idle 线程）周期调用，
 *         严禁在 ISR/控制环调用。Flash 擦写期间该 Bank 不能取指，ISR 上下文
 *         调用会与 Bank2 上的代码执行冲突（RM0440 禁止）。
 *         结果可经 cogging_comp_get_write_state() 查询（诊断落盘链路）。
 */
uint8_t cogging_comp_flush(void);

/**
 * @brief  查询表落盘状态（诊断用）
 * @return 0=空闲无操作, 1=待写, 2=上次落盘成功, 3=上次落盘失败, 4=等待用户确认
 * @note   读后不清除，需显式 cogging_comp_clear_write_state() 复位。
 *         线程上下文在落盘完成后将状态回写到使能参数（失败自动关补偿）。
 */
uint8_t cogging_comp_get_write_state(void);

/**
 * @brief  清除落盘状态（回到空闲）
 */
void cogging_comp_clear_write_state(void);

/**
 * @brief  表有效标志（RAM 表已通过校验加载）
 * @return : 1=RAM 齿槽表已通过校验，0=无有效表。
 */
uint8_t cogging_comp_is_valid(void);

/**
 * @brief  在 bin 中心线性插值前馈电流，theta 环绕 mod 2π
 * @param  theta_mech 编码器机械单圈角(rad, 与 L5.1 标定分桶同源:
 *                    encoder.mechanical_angle×π/180)。勿传多圈累计位置——
 *                    其零点为上电位姿且可被 reset_position 清零, 会整体错相
 * @param  enable     运行期使能（PID184, 0=恒返回 0）
 * @param  gain       补偿增益（PID185, -1.5~1.5; 负值反相，0=恒返回 0）
 * @return 前馈电流(A)；表无效/未使能/gain=0 时恒 0
 * @note   纯算术无阻塞，可在 ISR/控制环调用。
 */
float cogging_comp_current(float theta_mech, uint8_t enable, float gain);

#else /* 裁剪：恒 0 内联，零开销 */

typedef struct { uint32_t method, crc32, rms_ma, asym_ma, status; } cogging_comp_diag_t;
static inline uint8_t cogging_comp_review_prepare(uint8_t m) { (void)m; return 0u; }
static inline uint8_t cogging_comp_review_pending(void) { return 0u; }
static inline uint8_t cogging_comp_review_write(void) { return 0u; }
static inline uint8_t cogging_comp_review_commit(uint32_t t) { (void)t; return 0u; }
static inline uint8_t cogging_comp_review_discard(uint32_t t) { (void)t; return 0u; }
static inline void cogging_comp_result_info(uint8_t s, cogging_result_info_t *out)
{ cogging_result_info_t empty = {0}; (void)s; if (out) *out = empty; }
static inline uint8_t cogging_comp_result_read(uint8_t s, uint32_t t, uint16_t o, uint8_t n, int16_t *v)
{ (void)s; (void)t; (void)o; (void)n; (void)v; return 0u; }
static inline void cogging_comp_request_write_ex(const int16_t *t, uint8_t m, uint16_t a)
{ (void)t; (void)m; (void)a; }
static inline void cogging_comp_get_diagnostics(cogging_comp_diag_t *out, uint8_t en, float gain)
{ cogging_comp_diag_t empty = {0}; (void)en; (void)gain; if (out) *out = empty; }

/** @brief 功能裁剪入口；恒返回 0。 */
static inline uint8_t cogging_comp_reload(void) { return 0u; }
/** @brief 功能裁剪入口；恒返回 0。 */
static inline uint8_t cogging_comp_flash_write(const int16_t *table_ma)
{
	(void)table_ma;
	return 0u;
}
/** @brief 功能裁剪入口；不执行操作。 */
static inline void cogging_comp_request_write(const int16_t *table_ma)
{
	(void)table_ma;
}
/** @brief 功能裁剪入口；恒返回 0。 */
static inline uint8_t cogging_comp_flush(void) { return 0u; }
/** @brief 功能裁剪入口；恒返回 0。 */
static inline uint8_t cogging_comp_get_write_state(void) { return 0u; }
/** @brief 功能裁剪入口；不执行操作。 */
static inline void cogging_comp_clear_write_state(void) {}
/** @brief 功能裁剪入口；恒返回 0。 */
static inline uint8_t cogging_comp_is_valid(void) { return 0u; }
/** @brief 功能裁剪入口；恒返回 0。 */
static inline float cogging_comp_current(float theta_mech, uint8_t enable, float gain)
{
	(void)theta_mech;
	(void)enable;
	(void)gain;
	return 0.0f;
}

#endif /* COGGING_COMP_EN */

#endif /* USE_DEV_FLASH */

#endif /* __COGGING_COMP_H__ */
