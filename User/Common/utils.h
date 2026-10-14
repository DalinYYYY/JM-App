/**
 * @file        utils.h
 * @brief       通用 CRC32C 校验与控制算法常量
 *
 * @author      Dalin (dalinyy@163.com)
 * @version     1.0
 * @date        2026-06-17
 *
 * @copyright   Copyright (c) 2026 RuidiculousTech.co, Ltd. All rights reserved.
 *
 * @note        本文件遵循《嵌入式C代码规范V1.0》开发
 */

#ifndef UTILS_MATH_H_
#define UTILS_MATH_H_

#include <stdbool.h>
#include <stdint.h>
#include <math.h>

uint32_t utils_crc32c(uint8_t *data, uint32_t len);                                                            // CRC32C 校验

/* 控制算法使用的数学常量。 */
#define M_PI       3.14159265358979323846  // 圆周率 pi
#define ONE_BY_SQRT3     (0.57735026919f)
#define SQRT3_BY_2       (0.86602540378f)

#endif /* UTILS_MATH_H_ */
