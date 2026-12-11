/**
 * @file        drv_i2c.c
 * @brief       I2C驱动实现，封装HAL的I2C内存读写/设备就绪检测
 *
 * @author      Dalin (dalinyy@163.com)
 * @version     1.0
 * @date        2026-06-16
 *
 * @copyright   Copyright (c) 2026 RuidiculousTech.co, Ltd. All rights reserved.
 *
 * @par 修改日志:
 * | 日期       | 版本 | 作者   | 修改内容   |
 * |------------|------|--------|------------|
 * | 2026-06-16 | 1.0  | Dalin  | 初始创建   |
 *
 * @note        本文件遵循《嵌入式C代码规范V1.0》开发
 */
#include "drv_i2c.h"

#ifdef USE_I2C_DRIVER
#include "i2c.h"

__weak I2C_HandleTypeDef hi2c1;
__weak I2C_HandleTypeDef hi2c2;
__weak I2C_HandleTypeDef hi2c3;

/* I2C句柄查找表：以i2cNumber_e为索引，O(1)定位HAL句柄 */
static I2C_HandleTypeDef *const s_i2c_map[DRV_I2C_NUMBER_MAX] = {
	[DRV_I2C1] = &hi2c1,
	[DRV_I2C2] = &hi2c2,
	[DRV_I2C3] = &hi2c3,
};

static inline I2C_HandleTypeDef *get_i2c_handle(i2cDrv_t drv)
{
	if (drv.hi2c >= DRV_I2C_NUMBER_MAX)
		return NULL;

	return s_i2c_map[drv.hi2c];
}

/* 内存地址宽度转HAL宏，非法时返回8bit */
static inline uint16_t get_i2c_memsize(i2cDrv_t drv)
{
	return (drv.mem_size == DRV_I2C_MEMSIZE_16BIT) ? I2C_MEMADD_SIZE_16BIT : I2C_MEMADD_SIZE_8BIT;
}

/**
 * @brief       向I2C从机内存地址写数据(阻塞)
 */
int drv_i2c_send(i2cDrv_t drv, uint8_t *data, uint16_t len)
{
	I2C_HandleTypeDef *hi2c = get_i2c_handle(drv);
	if (hi2c == NULL)
	{
		return DRV_ERROR;
	}

	if (HAL_I2C_Mem_Write(hi2c, drv.dev_addr, drv.mem_addr, get_i2c_memsize(drv), data, len, drv.timeout) != HAL_OK)
		return DRV_ERROR;

	return DRV_EOK;
}

/**
 * @brief       从I2C从机内存地址读数据(阻塞)
 */
int drv_i2c_recv(i2cDrv_t drv, uint8_t *data, uint16_t len)
{
	I2C_HandleTypeDef *hi2c = get_i2c_handle(drv);
	if (hi2c == NULL)
	{
		return DRV_ERROR;
	}

	if (HAL_I2C_Mem_Read(hi2c, drv.dev_addr, drv.mem_addr, get_i2c_memsize(drv), data, len, drv.timeout) != HAL_OK)
		return DRV_ERROR;

	return DRV_EOK;
}

/**
 * @brief       向I2C从机直接写数据(主机发送)
 */
int drv_i2c_master_send(i2cDrv_t drv, uint8_t *data, uint16_t len)
{
	I2C_HandleTypeDef *hi2c = get_i2c_handle(drv);
	if (hi2c == NULL)
	{
		return DRV_ERROR;
	}

	if (HAL_I2C_Master_Transmit(hi2c, drv.dev_addr, data, len, drv.timeout) != HAL_OK)
		return DRV_ERROR;

	return DRV_EOK;
}

/**
 * @brief       从I2C从机直接读数据(主机接收)
 */
int drv_i2c_master_recv(i2cDrv_t drv, uint8_t *data, uint16_t len)
{
	I2C_HandleTypeDef *hi2c = get_i2c_handle(drv);
	if (hi2c == NULL)
	{
		return DRV_ERROR;
	}

	if (HAL_I2C_Master_Receive(hi2c, drv.dev_addr, data, len, drv.timeout) != HAL_OK)
		return DRV_ERROR;

	return DRV_EOK;
}

/**
 * @brief       检测I2C从机是否就绪(ACK应答)
 */
int drv_i2c_ready(i2cDrv_t drv, uint8_t trials)
{
	I2C_HandleTypeDef *hi2c = get_i2c_handle(drv);
	if (hi2c == NULL)
	{
		return DRV_ERROR;
	}

	return (HAL_I2C_IsDeviceReady(hi2c, drv.dev_addr, trials, drv.timeout) == HAL_OK) ? DRV_EOK : DRV_ERROR;
}

/* 总线恢复用微秒级粗延时(不依赖 DWT/SysTick，避免初始化早期或中断受限时卡死) */
static void drv_i2c_recover_delay(void)
{
	uint32_t loops = SystemCoreClock / 200000U; /* ~15-30us @170MHz (<50kHz SCL) */
	if (loops < 32U)
		loops = 32U;
	for (volatile uint32_t i = 0U; i < loops; i++)
	{
		__NOP();
	}
}

/**
 * @brief       恢复I2C总线(9脉冲SCL释放被从机拉低的SDA + STOP + 复位重载外设)
 */
int drv_i2c_recover(i2cNumber_e hi2c_id)
{
	if (hi2c_id >= DRV_I2C_NUMBER_MAX)
	{
		return DRV_ERROR;
	}
	I2C_HandleTypeDef *hi2c = s_i2c_map[hi2c_id];
	if (hi2c == NULL || hi2c->Instance == NULL)
	{
		return DRV_ERROR;
	}

#if defined(I2C1)
	if (hi2c_id == DRV_I2C1 && hi2c->Instance == I2C1)
	{
		(void)HAL_I2C_DeInit(hi2c);

#if defined(JM_BOARD_V1) || defined(JM_BOARD_V2)
		/* V1/V2/V2_GCC: I2C1 固定在 PA15(SCL) / PB9(SDA) */
		GPIO_InitTypeDef gpio = {0};
		__HAL_RCC_GPIOA_CLK_ENABLE();
		__HAL_RCC_GPIOB_CLK_ENABLE();

		/* 先置高再切开漏输出，避免切换瞬间产生毛刺或误发 START */
		HAL_GPIO_WritePin(GPIOA, GPIO_PIN_15, GPIO_PIN_SET);
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_SET);

		gpio.Mode = GPIO_MODE_OUTPUT_OD;
		gpio.Pull = GPIO_NOPULL;
		gpio.Speed = GPIO_SPEED_FREQ_LOW;
		gpio.Pin = GPIO_PIN_15;
		HAL_GPIO_Init(GPIOA, &gpio);
		gpio.Pin = GPIO_PIN_9;
		HAL_GPIO_Init(GPIOB, &gpio);

		drv_i2c_recover_delay();

		/* 发满 9 个 SCL 时钟(SDA 保持释放高电平=NACK)，释放任何中断在读周期的从机 */
		for (uint8_t clk = 0U; clk < 9U; clk++)
		{
			HAL_GPIO_WritePin(GPIOA, GPIO_PIN_15, GPIO_PIN_RESET);
			drv_i2c_recover_delay();
			HAL_GPIO_WritePin(GPIOA, GPIO_PIN_15, GPIO_PIN_SET);
			drv_i2c_recover_delay();
		}

		/* 在 SCL 低电平时拉低 SDA，再拉高 SCL 后释放 SDA，生成标准 STOP 条件 */
		HAL_GPIO_WritePin(GPIOA, GPIO_PIN_15, GPIO_PIN_RESET);
		drv_i2c_recover_delay();
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_RESET);
		drv_i2c_recover_delay();
		HAL_GPIO_WritePin(GPIOA, GPIO_PIN_15, GPIO_PIN_SET);
		drv_i2c_recover_delay();
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_SET);
		drv_i2c_recover_delay();
#endif

		/* 硬复位 I2C1 外设逻辑清除残留 BUSY 状态，再重新走板级初始化 */
		__HAL_RCC_I2C1_FORCE_RESET();
		drv_i2c_recover_delay();
		__HAL_RCC_I2C1_RELEASE_RESET();
		MX_I2C1_Init();
		return DRV_EOK;
	}
#endif

	return DRV_ERROR;
}

#endif /* USE_I2C_DRIVER */
