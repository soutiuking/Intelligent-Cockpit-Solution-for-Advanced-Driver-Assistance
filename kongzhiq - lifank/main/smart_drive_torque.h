/**
 * @file    smart_drive_torque.h
 * @brief   与通信协议解耦的辅助转向执行器接口。
 *
 * 所有角度输入单位为 degree，max_ackermann_speed_x100 单位为 0.01 degree/s；
 * 本层负责几何逆映射和电流/速度限制，调用方负责控制权与命令新鲜度判断。
 */

#ifndef SMART_DRIVE_TORQUE_H
#define SMART_DRIVE_TORQUE_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** 按 V1 固定 50% 电流上限跟踪目标阿克曼角。 */
void SmartDriveTorque_Apply50(float current_motor_angle_deg,
                              float target_ackermann_deg,
                              uint16_t max_ackermann_speed_x100);

/** 按指定百分比限流，仅用于驾驶员接管后的平滑卸载曲线。 */
void SmartDriveTorque_ApplyPercent(float current_motor_angle_deg,
                                   float target_ackermann_deg,
                                   uint16_t max_ackermann_speed_x100,
                                   uint8_t torque_percent);

/** 将目标阿克曼角逆映射为已标定的多圈电机机械角。 */
float SmartDriveTorque_TargetMotorAngle(float target_ackermann_deg);

void SmartDriveTorque_Stop(void);

#ifdef __cplusplus
}
#endif

#endif /* SMART_DRIVE_TORQUE_H */
