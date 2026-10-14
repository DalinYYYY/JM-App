/**
 * @file thread_management.h
 * @brief RTOS 线程创建和配置入口。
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

#ifndef __THREAD_MANAGEMENT_H__
#define __THREAD_MANAGEMENT_H__

/** @brief 创建配置使能的 RTOS 线程，建立应用服务的调度入口。 */
void thread_init(void);

#endif /* __THREAD_MANAGEMENT_H__ */
