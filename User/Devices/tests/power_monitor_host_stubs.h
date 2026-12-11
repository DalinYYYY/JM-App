/* Keep production device/config/ADC headers; mock only the board and ADC IO. */
#ifndef POWER_MONITOR_HOST_STUBS_H
#define POWER_MONITOR_HOST_STUBS_H
#define __BOARD_SELECT_H__
#define _DRV_CONFIG_H_
#define USE_DEV_POWER_MONITOR
#define USE_ADC_DRIVER
#define PM_CH_MAX 2
#define PM_VBUS_RATIO 10.0f
#define DRV_EOK 0
#define DRV_ERROR 1
#endif
