/**
 * @file    drive_data.h
 * @brief   控制任务到显示/ESP-NOW 任务的驾驶数据接口。
 *
 * 数组槽位是跨模块契约的一部分：调用方应使用 DRIVE_DATA_SPEED 和
 * DRIVE_DATA_ACKERMANN 访问，禁止依赖裸下标，以免后续扩展字段时发生错位。
 */

#ifndef DRIVE_DATA_H
#define DRIVE_DATA_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum {
    DRIVE_DATA_SPEED = 0,      /**< km/h：D 挡为正、R 挡为负、N 挡为零。 */
    DRIVE_DATA_ACKERMANN = 1,  /**< 前轮阿克曼角，单位 degree，范围 -40～+40。 */
    DRIVE_DATA_COUNT = 2,
};

bool DriveData_Init(void);
void DriveData_Update(float signed_speed_kmh, float ackermann_deg);
void DriveData_Get(float out_data[DRIVE_DATA_COUNT]);
bool DriveData_GetFresh(float out_data[DRIVE_DATA_COUNT], uint32_t max_age_ms);

#ifdef __cplusplus
}
#endif

#endif /* DRIVE_DATA_H */
