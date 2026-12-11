/**
 * @file thread_commun.h
 * @brief 通信线程入口与 UART/CAN 服务调度。
 */

#ifndef _THREAD_COMMUNICATION_H_
#define _THREAD_COMMUNICATION_H_

/**
 * @brief 初始化通信接入层，循环处理接收事件、协议应答和主动上报。
 * @param argument : RTOS 线程入口参数；当前实现未使用。
 * @note 常驻线程入口，不返回；周期和优先级由 thread_config.h 配置。
 */
void commun_thread(void const *argument);

#endif /* _THREAD_COMMUNICATION_H_ */
