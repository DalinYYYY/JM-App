/**
 * @file crc16.c
 * @brief CRC16（CCITT）查表法实现与累加校验和
 * @author Dalin
 * @version 1.00
 * @date 2024-11-13
 * 
 * @copyright Copyright (c) 2024  RobotDance Technology Co., Ltd.
 */

#include "crc16.h"

/* 两次半字节查表处理一个字节，保持 CCITT/XMODEM 的初值与多项式。 */
static const uint16_t crc16tab[16] = {
    0x0000, 0x1021, 0x2042, 0x3063, 0x4084, 0x50a5, 0x60c6, 0x70e7,
    0x8108, 0x9129, 0xa14a, 0xb16b, 0xc18c, 0xd1ad, 0xe1ce, 0xf1ef};

/**
 * @brief   计算 CRC16（CCITT，多项式 0x1021）查表校验值
 * @param   buf  数据缓冲区
 * @param   len  数据长度（字节）
 * @return  CRC16 校验值
 */
uint16_t crc16_calc(uint8_t *buf, int len)
{
	int counter;
	uint16_t crc = 0;
	for (counter = 0; counter < len; counter++)
	{
		uint8_t byte = *buf++;
		crc = (uint16_t)((crc << 4) ^ crc16tab[((crc >> 12) ^ (byte >> 4)) & 0x0Fu]);
		crc = (uint16_t)((crc << 4) ^ crc16tab[((crc >> 12) ^ byte) & 0x0Fu]);
	}

	return crc;
}
