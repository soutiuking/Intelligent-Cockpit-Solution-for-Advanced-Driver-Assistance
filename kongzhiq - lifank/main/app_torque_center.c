/**
 * @file    app_torque_center.c
 * @brief   类 EPS 的方向盘自动回正控制器。
 *
 * 输入来源：电机编码器角度和 pedal 模块生成的当前车速；输出去向：角度误差经分段
 * 曲线转换为电机速度/电流命令，同时把实际角、阿克曼角和车速送往显示及 ESP-NOW。
 * 低速使用较轻回正力、高速提高路感，并在零点附近设置软区/保持时间，避免机械抖动。
 */

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#include "app_torque_center.h"
#include "app_common.h"
#include "Config/system_config.h"
#include "display_mgr.h"
#include "pedal.h"
#include "X_V2.h"
#include "drive_data.h"
#include "smart_drive.h"
#include "motor_service.h"

typedef enum {
    CENTER_STATE_IDLE = 0,
    CENTER_STATE_ACTIVE,
    CENTER_STATE_DEAD_ZONE,
    CENTER_STATE_DONE,
    CENTER_STATE_TIMEOUT,
} center_state_t;

typedef struct {
    center_state_t state;    /**< 回正阶段，控制超时/完成后不再继续下发运动命令。 */
    bool running;            /**< 对外运行标志，由 Start 置位、Stop/故障清零。 */
    float prev_angle;        /**< 上周期编码器角，用于估算角速度而非位置控制。 */
    float torque_scale;      /**< 车速映射后的力矩倍率，经低通后送入 CalcTorque。 */
    uint32_t start_ms;       /**< 本次回正起点，用于总超时保护。 */
    uint32_t hold_start_ms;  /**< 首次进入零点软区时间，用于确认稳定而非瞬时穿越。 */
} center_context_t;

static center_context_t s_center = {
    .state = CENTER_STATE_IDLE,
};

static float CalcSpeedTorqueScale(float vehicle_speed)
{
    float speed = fabsf(vehicle_speed);
    float ratio = (speed - TC_FEEL_SPEED_LOW) /
                  (TC_FEEL_SPEED_HIGH - TC_FEEL_SPEED_LOW);
    if (ratio < 0.0f) ratio = 0.0f;
    if (ratio > 1.0f) ratio = 1.0f;

    /* Smoothstep prevents a noticeable torque step at either endpoint. */
    float smooth = ratio * ratio * (3.0f - (2.0f * ratio));
    return TC_TORQUE_SCALE_LOW +
           smooth * (TC_TORQUE_SCALE_HIGH - TC_TORQUE_SCALE_LOW);
}

static void UpdateSpeedTorqueScale(void)
{
    PedalState_t pedal = Pedal_GetSnapshot();
    /* current_speed 来自踏板车速模型；先映射目标倍率，再低通写入控制上下文，防止
       车速显示/挡位变化导致电机电流在相邻控制周期突变。 */
    float target = CalcSpeedTorqueScale(pedal.current_speed);
    s_center.torque_scale +=
        TC_TORQUE_SCALE_ALPHA * (target - s_center.torque_scale);
}

static uint16_t CalcTorque(float abs_angle, float speed_scale)
{
    float base_current;

    if (abs_angle <= TC_STOP_THRESHOLD) {
        return 0U;
    }

    if (abs_angle < TC_SOFT_ZONE) {
        float soft_ratio = (abs_angle - TC_STOP_THRESHOLD) / (TC_SOFT_ZONE - TC_STOP_THRESHOLD);
        if (soft_ratio < 0.0f) soft_ratio = 0.0f;
        if (soft_ratio > 1.0f) soft_ratio = 1.0f;

        float curve = soft_ratio * soft_ratio;
        base_current = (float)TC_SOFT_MIN_CURRENT +
                       curve * (float)(TC_MIN_CURRENT - TC_SOFT_MIN_CURRENT);
    } else {
        float effective_angle = abs_angle - TC_SOFT_ZONE;
        float effective_range = SteeringRange_GetHalfDegrees() - TC_SOFT_ZONE;
        float ratio = effective_angle / effective_range;
        if (ratio > 1.0f) ratio = 1.0f;

        float curve = powf(ratio, 2.0f);
        base_current = (float)TC_MIN_CURRENT +
                       curve * (float)(TC_MAX_CURRENT - TC_MIN_CURRENT);
    }

    float current = base_current * speed_scale;
    if (current < (float)TC_SOFT_MIN_CURRENT) {
        current = (float)TC_SOFT_MIN_CURRENT;
    }
    if (current > (float)TC_MAX_CURRENT) current = (float)TC_MAX_CURRENT;
    return (uint16_t)(current + 0.5f);
}

static float CalcVelocity(float abs_angle)
{
    if (abs_angle <= TC_STOP_THRESHOLD) {
        return 0.0f;
    }

    if (abs_angle < TC_SOFT_ZONE) {
        float soft_ratio = (abs_angle - TC_STOP_THRESHOLD) / (TC_SOFT_ZONE - TC_STOP_THRESHOLD);
        if (soft_ratio < 0.0f) soft_ratio = 0.0f;
        if (soft_ratio > 1.0f) soft_ratio = 1.0f;

        return TC_SOFT_MIN_SPEED + soft_ratio * (TC_MIN_SPEED - TC_SOFT_MIN_SPEED);
    }

    float effective_angle = abs_angle - TC_SOFT_ZONE;
    float effective_range = SteeringRange_GetHalfDegrees() - TC_SOFT_ZONE;
    float ratio = effective_angle / effective_range;
    if (ratio > 1.0f) ratio = 1.0f;

    float curve = sqrtf(ratio);
    float velocity = TC_MIN_SPEED + curve * (TC_MAX_SPEED - TC_MIN_SPEED);

    if (velocity < TC_MIN_SPEED) velocity = TC_MIN_SPEED;
    if (velocity > TC_MAX_SPEED) velocity = TC_MAX_SPEED;

    return velocity;
}

static void Center_ResetContext(float initial_angle)
{
    PedalState_t pedal = Pedal_GetSnapshot();
    s_center.state = CENTER_STATE_ACTIVE;
    s_center.running = true;
    s_center.prev_angle = initial_angle;
    s_center.torque_scale = CalcSpeedTorqueScale(pedal.current_speed);
    s_center.start_ms = GetTickMs();
    s_center.hold_start_ms = 0;
}

static bool Center_CommandVelocity(float angle, float velocity, uint16_t current)
{
    /* angle 来自编码器车辆坐标：正角应向负方向回正，厂家 dir=1/0 的对应关系在此
       集中处理；velocity/current 已由限幅曲线生成，最终送往电机串口协议层。 */
    uint8_t dir = (angle > 0.0f) ? 1U : 0U;
    return X_V2_Vel_LC_Control(1, dir, TC_ACCEL, velocity, false, current);
}

static void Center_StopOutput(void)
{
    X_V2_Vel_LC_Control(1, 0, TC_ACCEL, 0, false, 0);
}

static void Center_UpdateDisplay(float angle)
{
    PedalState_t pedal = Pedal_GetSnapshot();
    float ackermann_angle = MapAngleToServo(angle);
    AngleState_Set(angle);
    DriveData_Update(pedal.current_speed, ackermann_angle);
    DispMgr_DriveMode(angle, ackermann_angle, pedal.current_speed, Pedal_GetGearText());
}

static bool Center_StepDeadZone(float angle, float abs_angle, float ang_vel)
{
    if (s_center.state != CENTER_STATE_DEAD_ZONE) {
        s_center.state = CENTER_STATE_DEAD_ZONE;
        s_center.hold_start_ms = GetTickMs();
    }

    uint32_t hold_elapsed = GetTickMs() - s_center.hold_start_ms;
    if (hold_elapsed >= TC_HOLD_TIME_MS && ang_vel < TC_ANG_VEL_THRESH) {
        Center_StopOutput();
        s_center.state = CENTER_STATE_DONE;
        return false;
    }

    return Center_CommandVelocity(angle,
                                  CalcVelocity(abs_angle),
                                  CalcTorque(abs_angle, s_center.torque_scale));
}

static bool TorqueCenter_Step(void)
{
    if (!s_center.running) {
        return false;
    }

    switch (s_center.state) {
    case CENTER_STATE_ACTIVE:
    case CENTER_STATE_DEAD_ZONE:
        break;

    case CENTER_STATE_TIMEOUT:
    case CENTER_STATE_DONE:
    case CENTER_STATE_IDLE:
    default:
        return false;
    }

    if (GetTickMs() - s_center.start_ms >= TC_TIMEOUT) {
        s_center.state = CENTER_STATE_TIMEOUT;
        return false;
    }

    float angle = 0.0f;
    if (!Serial_ReadAngle(&angle)) {
        Center_StopOutput();
        s_center.state = CENTER_STATE_TIMEOUT;
        DispMgr_SmartMessage("ANGLE RX LOST");
        return false;
    }

    Center_UpdateDisplay(angle);
    UpdateSpeedTorqueScale();

    float abs_angle = fabsf(angle);
    if (abs_angle <= TC_STOP_THRESHOLD) {
        Center_StopOutput();
        s_center.state = CENTER_STATE_DONE;
        return false;
    }

    /* 循环由固定 TC_LOOP_MS 调度，使用设计周期估算角速度可避免系统 tick 微小抖动
       放大到差分项；该角速度只用于“已稳定”判定，不参与高带宽闭环。 */
    float dt = (float)TC_LOOP_MS / 1000.0f;
    float ang_vel = fabsf(angle - s_center.prev_angle) / dt;
    s_center.prev_angle = angle;

    if (abs_angle < TC_DEAD_ZONE) {
        return Center_StepDeadZone(angle, abs_angle, ang_vel);
    }

    s_center.state = CENTER_STATE_ACTIVE;

    float velocity = CalcVelocity(abs_angle);
    uint16_t current = CalcTorque(abs_angle, s_center.torque_scale);

    if (velocity > 0.0f && velocity < TC_SOFT_MIN_SPEED) {
        velocity = TC_SOFT_MIN_SPEED;
    }

    if (!Center_CommandVelocity(angle, velocity, current)) {
        s_center.state = CENTER_STATE_TIMEOUT;
        DispMgr_SmartMessage("MOTOR UART TX");
        return false;
    }
    return true;
}

void TorqueCenter_Start(void)
{
    if (s_center.running || SmartDrive_IsActive() || SmartDrive_OriginSetPending()) {
        return;
    }

    float angle = 0.0f;
    if (!Serial_ReadAngle(&angle)) {
        /* Never enable or command the motor without fresh position feedback. */
        DispMgr_SmartMessage("ANGLE RX LOST");
        return;
    }

    Center_UpdateDisplay(angle);
    if (fabsf(angle) <= TC_STOP_THRESHOLD) {
        return;
    }

    if (!MotorService_Enable(true, RESP_TIMEOUT_DEFAULT)) {
        DispMgr_SmartMessage("MOTOR EN FAIL");
        return;
    }
    DelayMs(100);

    Center_ResetContext(angle);

    while (s_center.running) {
        if (SmartDrive_IsActive() || SmartDrive_OriginSetPending()) {
            break;
        }
        Pedal_Update();
        if (!TorqueCenter_Step()) {
            break;
        }
        DelayMs(TC_LOOP_MS);
    }

    TorqueCenter_Stop();
}

void TorqueCenter_Stop(void)
{
    if (!s_center.running) return;

    s_center.running = false;
    s_center.state = CENTER_STATE_IDLE;

    Center_StopOutput();
    MotorService_SafeRelease();
}
