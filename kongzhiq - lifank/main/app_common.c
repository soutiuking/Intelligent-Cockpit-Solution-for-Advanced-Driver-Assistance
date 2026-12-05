/**
 * @file    app_common.c
 * @brief   跨模式共享的角度状态、时间工具和转向几何映射。
 *
 * 编码器机械角由各控制模式写入 AngleState_Set()，其他任务通过快照读取；
 * MapAngleToServo() 把方向盘/电机角转换为前轮阿克曼角，供显示、无线和辅助驾驶
 * 使用。时间接口统一处理 FreeRTOS tick，避免各模块重复出现亚 tick 延时错误。
 */

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "app_common.h"
#include "motor_service.h"

/** 保护跨任务共享的单个 float，防止读取到写入过程中的不一致位模式。 */
static portMUX_TYPE s_angle_lock = portMUX_INITIALIZER_UNLOCKED;
/** 最新电机机械角：来源为电机反馈，去向为接管检测及状态显示。 */
static float s_current_angle = 0.0f;
/** 上位器选择的总转向行程；上电默认保持正常配置 1440°。 */
static uint16_t s_steering_range_degrees = STEERING_RANGE_NORMAL_DEG;

void AngleState_Set(float angle)
{
    portENTER_CRITICAL(&s_angle_lock);
    s_current_angle = angle;
    portEXIT_CRITICAL(&s_angle_lock);
}

float AngleState_Get(void)
{
    float angle;
    portENTER_CRITICAL(&s_angle_lock);
    angle = s_current_angle;
    portEXIT_CRITICAL(&s_angle_lock);
    return angle;
}

uint32_t GetTickMs(void)
{
    return xTaskGetTickCount() * portTICK_PERIOD_MS;
}

void DelayMs(uint32_t ms)
{
    TickType_t ticks = pdMS_TO_TICKS(ms);

    /* 当前 FreeRTOS 为 100 Hz，1～9 ms 会换算成 0 tick。vTaskDelay(0) 只让出一次
       CPU，可能使高优先级循环持续抢占电机接收和显示任务；所以非零延时至少阻塞
       一个调度 tick，调用者得到的是“至少等待”语义。 */
    if (ms > 0U && ticks == 0U) {
        ticks = 1U;
    }
    vTaskDelay(ticks);
}

bool Serial_ReadAngle(float *angle)
{
    return Serial_ReadAngleTimeout(angle, RESP_TIMEOUT_DEFAULT);
}

bool Serial_ReadAngleTimeout(float *angle, uint32_t timeout_ms)
{
    return MotorService_ReadAngle(angle, timeout_ms);
}

bool SteeringRange_SetTotalDegrees(uint16_t total_degrees)
{
    if (total_degrees != STEERING_RANGE_NORMAL_DEG &&
        total_degrees != STEERING_RANGE_DEMO_DEG) {
        return false;
    }

    portENTER_CRITICAL(&s_angle_lock);
    s_steering_range_degrees = total_degrees;
    portEXIT_CRITICAL(&s_angle_lock);
    return true;
}

uint16_t SteeringRange_GetTotalDegrees(void)
{
    uint16_t total_degrees;
    portENTER_CRITICAL(&s_angle_lock);
    total_degrees = s_steering_range_degrees;
    portEXIT_CRITICAL(&s_angle_lock);
    return total_degrees;
}

float SteeringRange_GetHalfDegrees(void)
{
    return (float)SteeringRange_GetTotalDegrees() * 0.5f;
}

float MapAngleToServo(float raw_angle)
{
    /* 正常模式使用 ±720°，演示模式使用 ±360°；安全机械边界仍由 app_modes
       独立保持在 ±720°。映射在所选控制范围末端饱和到 ±40°。 */
    float sign = (raw_angle < 0.0f) ? -1.0f : 1.0f;
    float abs_angle = fabsf(raw_angle);
    float raw_angle_max = SteeringRange_GetHalfDegrees();

    if (abs_angle <= ACKERMANN_ZERO_ZONE) {
        return 0.0f;
    }

    float usable_range = raw_angle_max - ACKERMANN_ZERO_ZONE;
    float normalized = (abs_angle - ACKERMANN_ZERO_ZONE) / usable_range;

    if (normalized > 1.0f) normalized = 1.0f;

    float cubic = normalized * normalized * normalized;
    float variable_ratio = (ACKERMANN_CENTER_GAIN * normalized) +
                           (ACKERMANN_EDGE_GAIN * cubic);
    float mapped = sign * SERVO_ANGLE_MAX * variable_ratio;

    if (mapped > SERVO_ANGLE_MAX) mapped = SERVO_ANGLE_MAX;
    if (mapped < -SERVO_ANGLE_MAX) mapped = -SERVO_ANGLE_MAX;

    return mapped;
}
