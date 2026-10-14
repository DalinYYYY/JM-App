/**
 * @file user_interface.h
 * @brief 应用初始化和真实/虚拟电机周期入口。
 */

#ifndef __USER_INTERFACE_H__
#define __USER_INTERFACE_H__

/** @brief 初始化运行数据和硬件，创建线程；虚拟电机模式下启动定时中断。 */
void user_init(void);
/** @brief 保留定时回调接口；当前实现不执行控制动作。 */
void user_control(void);

/** @brief 在虚拟电机定时中断中执行控制与观测，并记录中断耗时。 */
void motor_virtual_loop(void);

#endif /*__USER_INTERFACE_H__ */
