/* Host-only peripheral declarations. Production encoder headers and source
 * files remain in the build; only board configuration, SPI and GPIO are mocked. */
#ifndef MT6835_HOST_STUBS_H
#define MT6835_HOST_STUBS_H

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#define __DEV_CONFIG_H__
#define _DRV_SPI_H_
#define _DRV_GPIO_H_
#define USE_DEV_MT6835
#define DRV_EOK 0
#define DRV_ERROR 1

typedef struct { int hspi; } spiDrv_t;
typedef struct { int gpiox; int pin; } gpioDrv_t;
typedef enum { DRV_PIN_LOW = 0, DRV_PIN_HIGH = 1 } drvPinState_e;

void drv_gpio_write(gpioDrv_t gpio, drvPinState_e state);
int drv_spi_transfer(spiDrv_t spi, uint8_t *tx, uint8_t *rx,
                     uint16_t length, uint32_t timeout);
int drv_spi_transfer_fast(spiDrv_t spi, const uint8_t *tx, uint8_t *rx,
                          uint16_t length);

#endif
