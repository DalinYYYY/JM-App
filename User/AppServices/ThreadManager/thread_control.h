/**
 * @file thread_control.h
 * @brief 控制线程声明 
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

#ifndef _THREAD_CONTROLLER_H_
#define _THREAD_CONTROLLER_H_
/**
 * @brief 执行控制任务的线程调度和运行计数；三环计算由控制中断驱动。
 * @param argument : RTOS 线程入口参数；当前实现未使用。
 * @note 常驻线程入口，不返回；周期和优先级由 thread_config.h 配置。
 */
void control_thread(void const * argument);


#endif  /* _THREAD_CONTROLLER_H_ */
