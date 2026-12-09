/**
 * @file        dev_eeprom.c
 * @brief 		读写片外 EEPROM 存储设备 (兼容 AT24C16 / MB85RC16)
 *
 * @author      --
 * @version     1.0
 * @date        2026-06-26
 *
 * @copyright   Copyright (c) 2026 RuidiculousTech.co, Ltd. All rights reserved.
 *
 *
 * @par 修改日志:
 * | 日期       | 版本 | 作者   | 修改内容   |
 * |------------|------|--------|------------|
 * | 2026-06-26    | 1.0  | -- | 初始创建   |
 *
 * @note        本文件遵循《嵌入式C代码规范V1.0》开发
 * @note        由 MB85RC16(FRAM) 适配 AT24C16(EEPROM):
 *              - AT24C16 需按 16B 页分页写 + ACK polling 等待写周期 tWR;
 *              - 块选择位(A2A1A0)在器件地址中, 按 256B 块切分自动切换器件地址;
 *              - FRAM 无页限制/写周期, 复用同一驱动(等待立即返回)。
 */

#include "dev_eeprom.h"

#if defined(USE_DEV_EEPROM)
#include "assert_report.h"
#include "drv_delay.h"
#include <string.h>

/* 默认设备实例 */
dev_eeprom_t dev_eeprom;

/* 块大小: 8bit 内部地址 = 256B/块, 16bit = 65536B/块(单块) */
#define DEV_EEPROM_BLOCK_8BIT       (0x0100U)
#define DEV_EEPROM_BLOCK_16BIT      (0x10000U)
/* ACK polling 参数: 首次立即检测(FRAM 无写周期零延时返回);
 * 失败后间隔 200us 再轮询，100 次约 20~30ms，充分覆盖 AT24C16 5~10ms 写周期 tWR */
#define DEV_EEPROM_WRITE_RETRY_MAX  (100U)
#define DEV_EEPROM_WRITE_POLL_US    (200U)
/* 块读/页写遇瞬态 I2C 异常时的总线恢复重试次数 */
#define DEV_EEPROM_IO_RETRY_MAX     (3U)
/* is_ready 单轮 ACK 探测次数 */
#define DEV_EEPROM_READY_TRIALS     (3U)

/*
 * @brief  构造 I2C 传输描述: 按绝对地址计算块号并合成 8bit 器件地址
 * @param  pobj : eeprom设备句柄
 * @param  addr : 绝对地址
 * @param  word : 输出块内字地址
 * @retval 设备地址已设置的 i2cDrv_t
 */
static i2cDrv_t dev_eeprom_build_drv(const struct dev_eeprom *pobj, uint32_t addr, uint16_t *word)
{
	i2cDrv_t drv = eeprom_list[pobj->id].i2c;
	uint32_t block_size = (eeprom_list[pobj->id].addr_width == 2) ? DEV_EEPROM_BLOCK_16BIT : DEV_EEPROM_BLOCK_8BIT;
	uint32_t block = (block_size == DEV_EEPROM_BLOCK_16BIT) ? 0U : (addr / block_size);
	*word = (uint16_t)(addr % block_size);
	/* 8bit 器件地址 = 7bit基础地址<<1 | 块选择位(A2A1A0) */
	drv.dev_addr = (uint8_t)((eeprom_list[pobj->id].i2c_addr << 1) | (uint8_t)(block << 1));
	drv.mem_addr = *word;
	return drv;
}

/*
 * @brief  eeprom设备读取内存数据(跨块自动切分)
 * @param  *pobj : eeprom设备句柄
 * @param  addr : 绝对地址
 * @param  data : 读取数据的buff
 * @param  len : 读取数据的长度
 * @retval 读取结果 ：DEV_EOK正常，其他则错误
 */
int dev_eeprom_read(struct dev_eeprom *pobj, uint32_t addr, uint8_t *data, uint16_t len)
{
	if ((addr + len) > pobj->total_size) return DEV_ERROR;

	while (len > 0)
	{
		uint16_t word = 0;
		i2cDrv_t drv = dev_eeprom_build_drv(pobj, addr, &word);
		uint32_t block_size = (eeprom_list[pobj->id].addr_width == 2) ? DEV_EEPROM_BLOCK_16BIT : DEV_EEPROM_BLOCK_8BIT;
		uint16_t chunk = (uint16_t)(block_size - (addr % block_size));
		if (chunk > len) chunk = len;

		bool chunk_ok = false;
		for (uint8_t attempt = 0U; attempt < DEV_EEPROM_IO_RETRY_MAX; attempt++)
		{
			if (drv_i2c_recv(drv, data, chunk) == DRV_EOK)
			{
				chunk_ok = true;
				break;
			}
			if ((attempt + 1U) < DEV_EEPROM_IO_RETRY_MAX)
			{
				(void)drv_i2c_recover(drv.hi2c);
				drv_delay_ms(1U);
			}
		}
		if (!chunk_ok) return DEV_ERROR;

		addr += chunk;
		data += chunk;
		len -= chunk;
	}

	return DEV_EOK;
}

/*
 * @brief  eeprom设备读取内存一字节的数据
 * @param  *pobj : eeprom设备句柄
 * @param  addr : 绝对地址
 * @param  data : 读取数据的buff
 * @retval 读取结果 ：DEV_EOK正常，其他则错误
 */
int dev_eeprom_read_byte(struct dev_eeprom *pobj, uint32_t addr, uint8_t *data)
{
	return dev_eeprom_read(pobj, addr, data, 1);
}

/*
 * @brief  等待上次写周期完成(ACK polling)
 * @param  drv : 已设置器件地址的 I2C 传输描述
 * @retval true完成/就绪, false超时
 */
static bool dev_eeprom_wait_write(i2cDrv_t drv)
{
	for (uint8_t retry = 0U; retry < DEV_EEPROM_WRITE_RETRY_MAX; retry++)
	{
		if (drv_i2c_ready(drv, 1U) == DRV_EOK) return true;
		drv_delay_us(DEV_EEPROM_WRITE_POLL_US);
	}
	return false;
}

/*
 * @brief  eeprom设备写入内存数据(跨页自动分页 + 写周期等待)
 * @param  *pobj : eeprom设备句柄
 * @param  addr : 绝对地址
 * @param  data : 写入数据的data区
 * @param  len : 写入数据的长度
 * @retval 写入结果 ：DEV_EOK正常，其他则错误
 */
int dev_eeprom_write(struct dev_eeprom *pobj, uint32_t addr, const uint8_t *data, uint16_t len)
{
	if ((addr + len) > pobj->total_size) return DEV_ERROR;

	while (len > 0)
	{
		uint16_t word = 0;
		i2cDrv_t drv = dev_eeprom_build_drv(pobj, addr, &word);
		/* 计算块大小：与读取函数保持一致 */
		uint32_t block_size = (eeprom_list[pobj->id].addr_width == 2) ? DEV_EEPROM_BLOCK_16BIT : DEV_EEPROM_BLOCK_8BIT;
		/* 一次写不超过一页, 且不跨页(EEPROM 页内地址自动回绕, 必须页对齐切分)
		 * 同时不跨块边界(AT24C16 块切换需要重新计算器件地址) */
		uint16_t chunk = pobj->page_size - (word % pobj->page_size);
		uint16_t block_remain = (uint16_t)(block_size - (addr % block_size));
		if (chunk > block_remain) 
			chunk = block_remain;  /* 限制在块边界内 */
		if (chunk > len) 
			chunk = len;

		bool page_ok = false;
		for (uint8_t attempt = 0U; attempt < DEV_EEPROM_IO_RETRY_MAX; attempt++)
		{
			if (drv_i2c_send(drv, (uint8_t *)data, chunk) == DRV_EOK && dev_eeprom_wait_write(drv))
			{
				page_ok = true;
				break;
			}
			if ((attempt + 1U) < DEV_EEPROM_IO_RETRY_MAX)
			{
				(void)drv_i2c_recover(drv.hi2c);
				drv_delay_ms(1U);
			}
		}
		if (!page_ok)
			return DEV_ERROR;

		addr += chunk;
		data += chunk;
		len -= chunk;
	}

	return DEV_EOK;
}

/*
 * @brief  eeprom设备写入内存一字节数据
 * @param  *pobj : eeprom设备句柄
 * @param  addr : 绝对地址
 * @param  data : 写入的数据
 * @retval 写入结果 ：DEV_EOK正常，其他则错误
 */
int dev_eeprom_write_byte(struct dev_eeprom *pobj, uint32_t addr, uint8_t data)
{
	return dev_eeprom_write(pobj, addr, &data, 1);
}

/*
 * @brief  获取eeprom设备状态，判断是否准备完成
 * @param  *pobj : eeprom设备句柄
 * @retval true正常，false错误
 */
bool dev_eeprom_is_ready(struct dev_eeprom *pobj)
{
	uint16_t word = 0;
	i2cDrv_t drv = dev_eeprom_build_drv(pobj, 0, &word);
	if (drv_i2c_ready(drv, DEV_EEPROM_READY_TRIALS) == DRV_EOK)
		return true;
	/* 首次失败尝试总线恢复后复测一次(处理热复位遗留 BUSY/SDA 锁低) */
	(void)drv_i2c_recover(drv.hi2c);
	drv_delay_ms(1U);
	return (drv_i2c_ready(drv, DEV_EEPROM_READY_TRIALS) == DRV_EOK);
}

/*
 * @brief  擦除设备所有内存区
 * @param  *pobj : eeprom设备句柄
 * @retval 写入结果 ：DEV_EOK正常，其他则错误
 */
int dev_eeprom_erase_all(struct dev_eeprom *pobj)
{
	uint8_t buf[16];
	uint32_t addr = 0;

	memset(buf, 0xFF, sizeof(buf));
	while (addr < pobj->total_size)
	{
		uint16_t chunk = pobj->page_size;
		if (chunk > (pobj->total_size - addr)) chunk = (uint16_t)(pobj->total_size - addr);
		if (dev_eeprom_write(pobj, addr, buf, chunk) != DEV_EOK) return DEV_ERROR;
		addr += chunk;
	}

	return DEV_EOK;
}

/* 自检可写区起始地址: 必须避开 motor_info A/B 双槽参数区 [0, 2048)
 * (槽A=[0,1024), 槽B=[1024,2048); 2KB 芯片无空闲自检区, 调用自检将拒绝)。 */
#define DEV_EEPROM_TEST_BASE_ADDR   (2048U)

/*
 * @brief  芯片自检: 多块写入回读校验(跨页边界/跨块边界/末尾块)
 * @param  *pobj : eeprom设备句柄
 * @retval 校验结果 ：DEV_EOK通过，其他则错误
 * @note   仅在 [DEV_EEPROM_TEST_BASE_ADDR, total_size) 内读写,
 *         不触碰 [0, 1024) 的 motor_info 参数区。
 *         容量不足以腾出自检区时返回 DEV_ERROR 而不是踩参数区。
 */
int dev_eeprom_test(struct dev_eeprom *pobj)
{
	const uint16_t N = 32;
	uint8_t wbuf[32];
	uint8_t rbuf[32];
	uint32_t i, addr;

	/* 容量校验: 自检区至少要容纳三段测试, 否则拒绝自检(不退回参数区) */
	if (pobj == NULL || pobj->total_size < (DEV_EEPROM_TEST_BASE_ADDR + 3U * N))
		return DEV_ERROR;

	/* 1) 跨页写入 (base+8 起 32B, 跨 16B 页边界, 验证分页写) */
	addr = DEV_EEPROM_TEST_BASE_ADDR + 8U;
	for (i = 0; i < N; i++) wbuf[i] = (uint8_t)(0x10 + i);
	if (dev_eeprom_write(pobj, addr, wbuf, N) != DEV_EOK) return DEV_ERROR;
	if (dev_eeprom_read(pobj, addr, rbuf, N) != DEV_EOK) return DEV_ERROR;
	if (memcmp(wbuf, rbuf, N) != 0) return DEV_ERROR;

	/* 2) 下一块起始 (base+256, 验证器件地址块选择位切换) */
	addr = DEV_EEPROM_TEST_BASE_ADDR + 256U;
	if ((addr + N) <= pobj->total_size)
	{
		for (i = 0; i < N; i++) wbuf[i] = (uint8_t)(0x40 + i);
		if (dev_eeprom_write(pobj, addr, wbuf, N) != DEV_EOK) return DEV_ERROR;
		if (dev_eeprom_read(pobj, addr, rbuf, N) != DEV_EOK) return DEV_ERROR;
		if (memcmp(wbuf, rbuf, N) != 0) return DEV_ERROR;
	}

	/* 3) 末尾块末尾 (addr=total_size-N, 验证最后一块) */
	addr = pobj->total_size - N;
	for (i = 0; i < N; i++) wbuf[i] = (uint8_t)(0x80 + i);
	if (dev_eeprom_write(pobj, addr, wbuf, N) != DEV_EOK) return DEV_ERROR;
	if (dev_eeprom_read(pobj, addr, rbuf, N) != DEV_EOK) return DEV_ERROR;
	if (memcmp(wbuf, rbuf, N) != 0) return DEV_ERROR;

	return DEV_EOK;
}

void dev_eeprom_init(struct dev_eeprom *pobj, eeprom_id_e dev_id)
{
	assert_report(pobj != NULL);
	pobj->id = dev_id;
	pobj->page_size = eeprom_list[pobj->id].page_size;
	pobj->total_size = eeprom_list[pobj->id].total_size;

	pobj->read = dev_eeprom_read;
	pobj->read_byte = dev_eeprom_read_byte;
	pobj->write = dev_eeprom_write;
	pobj->write_byte = dev_eeprom_write_byte;
	pobj->is_ready = dev_eeprom_is_ready;
	pobj->erase_all = dev_eeprom_erase_all;

	/* 上电先做一次 I2C 总线解锁，清理热复位/调试器复位可能遗留的 SDA 锁低 */
	(void)drv_i2c_recover(eeprom_list[pobj->id].i2c.hi2c);
}
#endif /* USE_DEV_EEPROM */
