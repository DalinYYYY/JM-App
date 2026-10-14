/**
 * @file thread_display.h
 * @brief 状态指示线程入口和 LED 周期更新。
 */

#ifndef _THREAD_DISPLAY_H_
#define _THREAD_DISPLAY_H_
/**
 * @brief 在线程周期刷新 LED 状态指示并累计任务运行次数。
 * @param argument : RTOS 线程入口参数；当前实现未使用。
 * @note 常驻线程入口，不返回；周期和优先级由 thread_config.h 配置。
 */
void display_thread(void const *argument);

#endif /* _THREAD_DISPLAY_H_ */
