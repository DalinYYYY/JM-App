/**
 * @file thread_period.h
 * @brief 周期线程声明 
 * @author Dalin
 * @version 1.00
 * @date 2025-02-11
 * 
 * @copyright Copyright (c) 2025  RobotDance Technology Co., Ltd.
 * 
 * @par 修改日志:
 * <table>
 * <tr><th>Date           <th>Version     <th>Author      <th>Description
 * <tr><td>2025-02-11     <td>1.00        <td>Mr.Lin      <td>Init
 * </table>
 */
#ifndef _THREAD_PERIOD_H_
#define _THREAD_PERIOD_H_
/**
 * @brief 周期刷新电源、温度和慢速故障检测。
 * @param argument : RTOS 线程入口参数；当前实现未使用。
 * @note 常驻线程入口，不返回；周期和优先级由 thread_config.h 配置。
 */
void period_thread(void const * argument);


#endif /* _THREAD_PERIOD_H_ */


