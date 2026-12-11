/**
 * @file        utils.c
 * @brief       通用 CRC32C 校验
 *
 * @author      Dalin (dalinyy@163.com)
 * @version     1.0
 * @date        2026-06-17
 *
 * @copyright   Copyright (c) 2026 RuidiculousTech.co, Ltd. All rights reserved.
 *
 * @note        本文件遵循《嵌入式C代码规范V1.0》开发
 */

#include "utils.h"

/**
 * @brief   计算 CRC32C（Castagnoli 多项式 0x82F63B78）校验值
 * @param   data    数据缓冲区
 * @param   len     数据长度（字节）
 * @return  CRC32C 校验值
 */
uint32_t utils_crc32c(uint8_t *data, uint32_t len)
{
	uint32_t crc = 0xFFFFFFFF;

	for (uint32_t i = 0; i < len; i++)
	{
		uint32_t byte = data[i];
		crc = crc ^ byte;

		for (int j = 7; j >= 0; j--)
		{
			uint32_t mask = -(crc & 1);
			crc = (crc >> 1) ^ (0x82F63B78 & mask);
		}
	}

	return ~crc;
}
