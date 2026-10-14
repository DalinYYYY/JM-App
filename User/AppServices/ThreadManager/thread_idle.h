/**
 * @file thread_idle.h
 * @brief 空闲线程声明 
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

#ifndef _THREAD_IDLE_H_
#define _THREAD_IDLE_H_
/**
 * @brief 在空闲服务线程处理延后写入等后台工作并累计运行次数。
 * @param argument : RTOS 线程入口参数；当前实现未使用。
 * @note 常驻线程入口，不返回；周期和优先级由 thread_config.h 配置。
 */
void idle_thread(void const * argument);
#endif /* _THREAD_IDLE_H_ */

