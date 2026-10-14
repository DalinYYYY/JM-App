/**
 * @file thread_display.c
 * @brief 显示/LED 线程实现（周期驱动 LED 状态指示） 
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
#include "thread_display.h"
#include "thread_config.h"
#include "user_interface.h"
#include "dev_config.h"
#if defined(USE_DEV_LED) || defined(USE_DEV_RGB_LED)
#include "led_manager.h"
#endif

/** @brief 在线程周期刷新 LED 状态指示并累计任务运行次数。 */
void display_thread(void const *argument)
{
	drv_rtos_delay_ms(INTO_THREAD_DELAY / 2);

	for (;;)
	{

		drv_rtos_delay_ms(THREAD_DELAY_DISPLAY);

#if defined(USE_DEV_LED) || defined(USE_DEV_RGB_LED)
		/* LED 状态指示周期更新（10ms 周期, 由状态机驱动灯效） */
		led_manager_update();
#endif

		usr.sys.task_cnt.display_cnt++;
	}
}
