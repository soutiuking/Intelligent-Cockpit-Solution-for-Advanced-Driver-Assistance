/**
 * @file    system_config.h
 * @brief   系统时序、安全限值、角度映射、踏板与回正参数的唯一配置源。
 *
 * 参数从这里进入各控制模块，最终影响电机命令、车速模型和显示周期。集中定义是为了
 * 让标定值可审查、可追溯，禁止在业务代码中散落同含义“魔法数字”；本文件只存放
 * 编译期配置，不包含运行时状态或硬件操作。
 */

#ifndef SYSTEM_CONFIG_H
#define SYSTEM_CONFIG_H

#include <stdint.h>

/* ======================== Protocol and buffers ======================== */

#define CMD_LEN  64

/* ======================== 电机与机械角安全限值（单位：degree） ======================== */

#define ANGLE_OVER_THRESHOLD     720.0f
#define ANGLE_SAFE_POS           650.0f
#define ANGLE_POLL_THRESHOLD       5.0f
#define ANGLE_RELEASE_THRESHOLD   30.0f

/* ======================== 电机方向适配（同型号新电机） ======================== */

/* 更换同型号电机后，实测 0x36 返回的角度与旧电机互为相反数，但电机转动方向不变。
 * 置 1 时只在读取边界把角度取反，位置/速度命令方向保持原样；换回旧电机后改回 0。 */
#define MOTOR_ANGLE_SIGN_INVERT     1

#define CHECK_SPEED               20.0f
#define CHECK_TORQUE_MA          2000U
#define CHECK_POS_LEFT           720.0f
#define CHECK_POS_RIGHT          720.0f

#define OVER_SPEED_TO_ZERO         1.0f
#define OVER_SPEED_TO_SAFE        10.0f
#define OVER_WAIT_MS             2000U
#define OVER_RECOVER_TIMEOUT    60000U

/* ======================== 通信超时（单位：ms） ======================== */

#define RESP_TIMEOUT_DEFAULT      500U
#define TIMEOUT_5S              5000U

/* ======================== 任务/控制周期（单位：ms） ======================== */

#define SPEED_CTRL_PERIOD_MS       20U
#define DISPLAY_TASK_PERIOD_MS     50U

/* ======================== 机械角 -> 前轮阿克曼角映射 ======================== */

#define RAW_ANGLE_MAX           720.0f
#define SERVO_ANGLE_MAX          40.0f
#define RAW_TO_SERVO_RATIO      (SERVO_ANGLE_MAX / RAW_ANGLE_MAX)
#define ACKERMANN_ZERO_ZONE      10.0f
#define ACKERMANN_CENTER_GAIN     0.65f
#define ACKERMANN_EDGE_GAIN       0.35f

/* ======================== 踏板与虚拟车速模型 ======================== */

#define PEDAL_THROTTLE_PIN         5
#define PEDAL_BRAKE_PIN            6
#define PEDAL_GEAR_BUTTON_GPIO    38

/* ======================== 本地面板 GPIO ======================== */

#define PANEL_ESTOP_BUTTON_GPIO   39
#define PANEL_LED_SYSTEM_GPIO     16
#define PANEL_LED_8266_GPIO       17
#define PANEL_LED_ASSIST_GPIO     18
#define PANEL_LED_FAULT_GPIO       8

#define PEDAL_ALPHA                0.25f
#define PEDAL_DEADZONE             0.05f
#define PEDAL_SHIFT_DEBOUNCE_MS   40U
#define PEDAL_SHIFT_MIN_BRAKE      0.20f
#define PEDAL_SHIFT_MAX_SPEED      1.0f

#define SPEED_MAX                150.0f
#define SPEED_REVERSE_MAX         50.0f
#define SPEED_MIN                  0.0f
#define SPEED_ACCEL_RATE          45.0f
#define SPEED_DECEL_RATE         100.0f
#define SPEED_CREEP_TARGET         0.0f
#define SPEED_CREEP_ACCEL          0.0f
#define SPEED_COAST_DECEL         10.0f
#define SPEED_DRAG_FACTOR          0.10f
#define SPEED_THROTTLE_LINEAR      0.20f
#define SPEED_THROTTLE_CURVE       0.80f
#define SPEED_ACCEL_MIN_RATIO      0.30f
#define SPEED_BRAKE_MIN_RATIO      0.25f
#define SPEED_BRAKE_HOLD_THRESHOLD 0.02f

typedef struct {
    float alpha;
    float deadzone;
    float speed_min;
    float speed_max;
    float accel_rate;
    float decel_rate;
    float creep_target;
    float creep_accel;
    float coast_decel;
    float drag_factor;
} pedal_config_t;

/* ======================== 自动回正速度/电流标定 ======================== */

/* 力反馈电流范围：换大方向盘后设定为最低 1000 mA、最高 4000 mA（软区仍从
   TC_SOFT_MIN_CURRENT 平滑上升，保持过零手感连续）。 */
#define TC_MIN_CURRENT          1000U
#define TC_MAX_CURRENT          4000U
#define TC_SOFT_MIN_CURRENT       20U

#define TC_SOFT_MIN_SPEED          1.0f
#define TC_MIN_SPEED              5.0f
#define TC_MAX_SPEED             78.0f

#define TC_ACCEL                100U
#define TC_DEAD_ZONE              2.0f
#define TC_STOP_THRESHOLD         0.5f
#define TC_SOFT_ZONE             10.0f

#define TC_ANGLE_REF            720.0f

#define TC_LOOP_MS               20U
#define TC_TIMEOUT            30000U

#define TC_HOLD_TIME_MS         100U
#define TC_ANG_VEL_THRESH         2.0f

/* 随车速变化的方向盘路感；车速单位与仪表一致，均为 km/h。 */
#define TC_FEEL_SPEED_LOW          0.0f
#define TC_FEEL_SPEED_HIGH       100.0f
#define TC_TORQUE_SCALE_LOW        0.40f
#define TC_TORQUE_SCALE_HIGH       1.00f
#define TC_TORQUE_SCALE_ALPHA      0.08f

typedef struct {
    uint16_t min_current;
    uint16_t max_current;
    uint16_t soft_min_current;
    float soft_min_speed;
    float min_speed;
    float max_speed;
    uint16_t accel;
    float dead_zone;
    float stop_threshold;
    float soft_zone;
    float angle_ref;
    uint32_t loop_ms;
    uint32_t timeout_ms;
    uint32_t hold_time_ms;
    float ang_vel_threshold;
} torque_center_config_t;

typedef struct {
    float center_torque;
    float center_velocity;
    float damping;
    float friction;
    float inertia;
    float dead_zone;
    float max_angle;
    float max_current;
    float max_velocity;
} force_feedback_config_t;

#endif /* SYSTEM_CONFIG_H */
