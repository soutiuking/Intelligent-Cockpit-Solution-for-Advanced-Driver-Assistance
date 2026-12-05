/**
 * @file    app_common.h
 * @brief   跨运行模式共用的角度、时间与映射接口。
 */

#ifndef __APP_COMMON_H
#define __APP_COMMON_H

#include <stdint.h>
#include <stdbool.h>

#include "Config/system_config.h"

/* ======================== 线程安全角度快照 ======================== */

void AngleState_Set(float angle);
float AngleState_Get(void);

/* ======================== FreeRTOS 时间工具 ======================== */

uint32_t GetTickMs(void);
void     DelayMs(uint32_t ms);

/* ======================== 电机角度读取 ======================== */

bool Serial_ReadAngle(float *angle);
bool Serial_ReadAngleTimeout(float *angle, uint32_t timeout_ms);

/* ======================== 机械角到阿克曼角映射 ======================== */

#define STEERING_RANGE_NORMAL_DEG 1440U
#define STEERING_RANGE_DEMO_DEG    720U

bool SteeringRange_SetTotalDegrees(uint16_t total_degrees);
uint16_t SteeringRange_GetTotalDegrees(void);
float SteeringRange_GetHalfDegrees(void);
float MapAngleToServo(float raw_angle);

#endif /* __APP_COMMON_H */
