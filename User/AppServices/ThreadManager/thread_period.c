/**
 * @file thread_period.c
 * @brief 周期线程实现（电源/温度监控刷新） 
 * 
 * @author dalin (dalinyy@163.com)
 * @version 1.0
 * @date 2026-06-10
 * 
 * @copyright Copyright (c) 2026 Robot Tech.co, Ltd. All rights reserved.
 * 
 * @par 修改日志:
 * <table>
 * <tr><th>日期</th><th>版本</th><th>作者</th><th>修改内容</th></tr>
 * <tr><td>2026-06-10</td><td>1.0</td><td>yangsl</td><td>初始创建</td></tr>
 * </table>
 * 
 * @note 本文件遵循《嵌入式C代码规范V1.0》开发
 */

#include "drv_rtos.h"

#include "runtime_param.h"
#include "thread_period.h"
#include "thread_config.h"
#include "dev_power_monitor.h"
#include "fault_manager.h"
#if defined(USE_DEV_FLASH)
#include "motor_info_storage.h"
#endif

/** @brief 按分频更新电源监控和遥测缓存，每次调用执行慢速故障检测。 */
void power_monitor_update(void)
{
	static uint8_t pmon_div = 0u;

	/* 电源监控刷新(5ms 基础拍 4 分频 = 20ms 周期, 与 ADC 驱动时序假设一致) */
	if (++pmon_div >= PERIOD_PMON_DIV)
	{
		pmon_div = 0u;

		dev_power_monitor.update(&dev_power_monitor);
		dev_power_monitor.restart(&dev_power_monitor);
		(void)dev_power_monitor.get_vbus(&dev_power_monitor);
		/* 母线电流读取: 驱动层按配置表 type 路由
		 * - IBUS_HW: 现场采样解算; IBUS_SYNTH: 仅返回 motor_loop_isr 写入的缓存值 */
		(void)dev_power_monitor.get_ibus(&dev_power_monitor);

		/* 同步电源监控到电机实时参数(usr.motor_state.power)
		 * 任务层直接写 usr, 与中断 publish_power_thermal 解耦, 100ms 足够遥测 */
		{
			motor_power_t *p = &usr.motor_state[M1].power;
			p->v_bus = dev_power_monitor.vbus;
			p->i_bus = dev_power_monitor.ibus;
			p->power_elec_w = dev_power_monitor.vbus * dev_power_monitor.ibus;
		}
		usr.motor_state[M1].thermal.temp_fet = dev_power_monitor.temp_driver;
		usr.motor_state[M1].thermal.temp_motor = dev_power_monitor.temp_motor;
	}

	/* 慢速故障检测(5ms 节拍: 温度分级/NTC有效性/持续过流/堵转) */
	fault_mgr_poll_slow();
}

/** @brief 周期刷新电源、温度和慢速故障检测。 */
void period_thread(void const *argument)
{

	drv_rtos_delay_ms(INTO_THREAD_DELAY / 5);

	for (;;)
	{
		drv_rtos_delay_ms(THREAD_DELAY_PERIOD);

		/* 电源监控刷新 */
		power_monitor_update();
#if defined(USE_DEV_FLASH)
		/* 工作时间在5ms线程采样，仅更新RAM，不增加EEPROM/Flash擦写。 */
		motor_info_storage_poll_runtime(drv_rtos_get_tick_ms(),
			usr.motor_state[M1].top_state == TOP_FSM_RUN || usr.motor_state[M1].top_state == TOP_FSM_CALIB);
#endif

		usr.sys.task_cnt.period_cnt++;
	}
}
