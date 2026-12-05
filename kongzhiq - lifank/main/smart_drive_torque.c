/**
 * @file    smart_drive_torque.c
 * @brief   辅助驾驶使用的限流闭环转向输出。
 *
 * 输入来源：smart_drive 状态机给出的目标阿克曼角、最大角速度和力矩百分比，以及
 * 电机编码器实际机械角。目标角先逆映射到机械角，再按误差生成方向、速度和电流，
 * 最终通过 X_V2 厂家协议下发；误差进入死区或任一限值为零时主动停止力矩输出。
 */

#include "smart_drive_torque.h"

#include <math.h>

#include "Config/system_config.h"
#include "X_V2.h"
#include "app_common.h"

#define SMART_TORQUE_FIXED_PERCENT       50U
#define SMART_ACKERMANN_LIMIT_DEG        45.0f
#define SMART_TARGET_DEADBAND_DEG         1.0f
#define SMART_MOTOR_RPM_TO_DEG_PER_SEC    6.0f

static float clamp_float(float value, float minimum, float maximum)
{
    if (value < minimum) return minimum;
    if (value > maximum) return maximum;
    return value;
}

/* MapAngleToServo() 单调但含三次项，使用固定 20 次二分求逆。这样正反映射共用同一
   组标定参数，避免维护第二张近似表后产生目标角不一致；固定迭代数也保证执行时间。 */
float SmartDriveTorque_TargetMotorAngle(float ackermann_deg)
{
    float sign = (ackermann_deg < 0.0f) ? -1.0f : 1.0f;
    float target = fabsf(clamp_float(ackermann_deg,
                                    -SMART_ACKERMANN_LIMIT_DEG,
                                    SMART_ACKERMANN_LIMIT_DEG));
    if (target <= 0.0f) {
        return 0.0f;
    }

    float raw_angle_max = SteeringRange_GetHalfDegrees();
    float low = ACKERMANN_ZERO_ZONE;
    float high = raw_angle_max;
    for (uint8_t i = 0U; i < 20U; ++i) {
        float raw = (low + high) * 0.5f;
        float normalized = (raw - ACKERMANN_ZERO_ZONE) /
                           (raw_angle_max - ACKERMANN_ZERO_ZONE);
        float mapped = SERVO_ANGLE_MAX *
                       ((ACKERMANN_CENTER_GAIN * normalized) +
                        (ACKERMANN_EDGE_GAIN * normalized * normalized * normalized));
        if (mapped < target) {
            low = raw;
        } else {
            high = raw;
        }
    }
    return sign * ((low + high) * 0.5f);
}

static float max_motor_rpm(uint16_t max_ackermann_speed_x100)
{
    float ackermann_deg_per_sec = (float)max_ackermann_speed_x100 / 100.0f;
    float raw_to_servo_ratio = SERVO_ANGLE_MAX / SteeringRange_GetHalfDegrees();
    float rpm = ackermann_deg_per_sec /
                (SMART_MOTOR_RPM_TO_DEG_PER_SEC * raw_to_servo_ratio);
    return clamp_float(rpm, TC_SOFT_MIN_SPEED, TC_MAX_SPEED);
}

/* 复用已验证的回正误差-电流曲线，使人驾回正和辅助转向具有一致的机械限流特性。 */
static uint16_t current_for_motor_error(float abs_motor_error, uint8_t percent)
{
    float base_current;
    if (abs_motor_error <= TC_STOP_THRESHOLD) {
        return 0U;
    }
    if (abs_motor_error < TC_SOFT_ZONE) {
        float ratio = (abs_motor_error - TC_STOP_THRESHOLD) /
                      (TC_SOFT_ZONE - TC_STOP_THRESHOLD);
        ratio = clamp_float(ratio, 0.0f, 1.0f);
        base_current = (float)TC_SOFT_MIN_CURRENT +
                       ratio * ratio * (float)(TC_MIN_CURRENT - TC_SOFT_MIN_CURRENT);
    } else {
        float ratio = (abs_motor_error - TC_SOFT_ZONE) /
                      (SteeringRange_GetHalfDegrees() - TC_SOFT_ZONE);
        ratio = clamp_float(ratio, 0.0f, 1.0f);
        base_current = (float)TC_MIN_CURRENT +
                       ratio * ratio * (float)(TC_MAX_CURRENT - TC_MIN_CURRENT);
    }
    return (uint16_t)((base_current * (float)percent) / 100.0f);
}

void SmartDriveTorque_ApplyPercent(float current_motor_angle_deg,
                                   float target_ackermann_deg,
                                   uint16_t max_ackermann_speed_x100,
                                   uint8_t torque_percent)
{
    torque_percent = (torque_percent > 100U) ? 100U : torque_percent;
    /* 实际机械角来自编码器，映射到与远端目标相同的阿克曼坐标后才能正确求误差。 */
    float current_ackermann = MapAngleToServo(current_motor_angle_deg);
    float ackermann_error = target_ackermann_deg - current_ackermann;

    if (fabsf(ackermann_error) <= SMART_TARGET_DEADBAND_DEG ||
        torque_percent == 0U || max_ackermann_speed_x100 == 0U) {
        SmartDriveTorque_Stop();
        return;
    }

    float target_motor_angle = SmartDriveTorque_TargetMotorAngle(target_ackermann_deg);
    float motor_error = target_motor_angle - current_motor_angle_deg;
    uint8_t direction = (motor_error < 0.0f) ? 1U : 0U;

    float error_ratio = fabsf(ackermann_error) / SMART_ACKERMANN_LIMIT_DEG;
    float velocity = TC_SOFT_MIN_SPEED +
                     sqrtf(clamp_float(error_ratio, 0.0f, 1.0f)) *
                     (max_motor_rpm(max_ackermann_speed_x100) - TC_SOFT_MIN_SPEED);
    uint16_t current_limit = current_for_motor_error(fabsf(motor_error), torque_percent);
    if (current_limit == 0U) {
        SmartDriveTorque_Stop();
        return;
    }

    X_V2_Vel_LC_Control(1, direction, TC_ACCEL, velocity, false, current_limit);
}

void SmartDriveTorque_Apply50(float current_motor_angle_deg,
                              float target_ackermann_deg,
                              uint16_t max_ackermann_speed_x100)
{
    SmartDriveTorque_ApplyPercent(current_motor_angle_deg,
                                  target_ackermann_deg,
                                  max_ackermann_speed_x100,
                                  SMART_TORQUE_FIXED_PERCENT);
}

void SmartDriveTorque_Stop(void)
{
    /* 本驱动器中速度限流命令的 maxCur=0 可能表示“不限流”，不能用它表达停止；
       改发已验证的零力矩命令，确保任何调用路径都不会意外输出最大电流。 */
    X_V2_Torque_Control(1, 0, TC_ACCEL, 0U, false);
}
