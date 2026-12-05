/**
 * @file    app_modes.c
 * @brief   自检、超程恢复和人工驾驶三类应用模式。
 *
 * 数据从电机角度与踏板快照进入，在人工驾驶周期内映射为阿克曼角、共享驾驶数据和
 * OLED 状态；越界时切断正常路径并调用电机服务回到安全角。所有显示均经 display_mgr
 * 异步提交，本模块不直接刷 OLED，避免显示 IO 干扰运动控制时序。
 */

#include <math.h>

#include "app_modes.h"
#include "app_common.h"
#include "X_V2.h"
#include "pedal.h"
#include "display_mgr.h"
#include "app_torque_center.h"
#include "drive_data.h"
#include "motor_service.h"
#include "smart_drive.h"

#define SELF_CHECK_LEFT_TIMEOUT_MS   10000U
#define SELF_CHECK_RIGHT_TIMEOUT_MS  12000U
#define SELF_CHECK_HOME_TIMEOUT_MS   10000U
#define SELF_CHECK_DONE_WAIT_MS   2000U

#define OVER_VEL_ACCEL            100U
#define OVER_DISPLAY_PERIOD_MS    200U
#define OVER_POLL_DELAY_MS          1U
#define OVER_DONE_WAIT_MS        1000U
#define HUMAN_ANGLE_FAILURE_LIMIT    3U

typedef struct {
    const char *text;     /**< 自检步骤固定文本，提交到 OLED。 */
    float speed;          /**< 该步骤电机速度，送入 MotorService_MoveAbsolute。 */
    float target;         /**< 目标机械角，左负右正，单位 degree。 */
    uint32_t timeout_ms;  /**< 单步最大允许时间，防止堵转时永久等待。 */
} self_check_step_t;

static bool s_over_positive = true;

static bool self_check_run_position_step(const self_check_step_t *step)
{
    DispMgr_SelfCheck(step->text);
    return MotorService_MoveAbsolute(step->target,
                                     step->speed,
                                     ANGLE_POLL_THRESHOLD,
                                     step->timeout_ms,
                                     CHECK_TORQUE_MA);
}

bool SelfCheck_Execute(void)
{
    static const self_check_step_t steps[] = {
        { "CHECK: LEFT",  CHECK_SPEED, -CHECK_POS_LEFT,  SELF_CHECK_LEFT_TIMEOUT_MS  },
        { "CHECK:RIGHT",  CHECK_SPEED,  CHECK_POS_RIGHT, SELF_CHECK_RIGHT_TIMEOUT_MS },
        { "CHECK: HOME",  CHECK_SPEED,  0.0f,            SELF_CHECK_HOME_TIMEOUT_MS  },
    };

    if (!MotorService_Enable(true, RESP_TIMEOUT_DEFAULT)) {
        DispMgr_SelfCheck("CHECK ENABLE ERR");
        MotorService_SafeRelease();
        return false;
    }

    for (uint32_t i = 0; i < (sizeof(steps) / sizeof(steps[0])); i++) {
        if (!self_check_run_position_step(&steps[i])) {
            DispMgr_SelfCheck("CHECK MOTION ERR");
            MotorService_SafeRelease();
            return false;
        }
    }

    float final_angle = 0.0f;
    if (!Serial_ReadAngle(&final_angle) ||
        fabsf(final_angle) > ANGLE_POLL_THRESHOLD) {
        DispMgr_SelfCheck("CHECK ZERO ERR");
        MotorService_SafeRelease();
        return false;
    }

    MotorService_SafeRelease();
    DispMgr_SelfCheck("CHECK: DONE");
    DelayMs(SELF_CHECK_DONE_WAIT_MS);
    return true;
}

static uint8_t over_dir_to_zero(void)
{
    return s_over_positive ? 1U : 0U;
}

static float over_safe_target(void)
{
    return s_over_positive ? ANGLE_SAFE_POS : -ANGLE_SAFE_POS;
}

static void over_stop_velocity(uint8_t dir)
{
    X_V2_Vel_Control(1, dir, OVER_VEL_ACCEL, 0, 0);
}

static void over_refresh_display(uint32_t *last_disp_ms)
{
    uint32_t now = GetTickMs();
    if (now - *last_disp_ms >= OVER_DISPLAY_PERIOD_MS) {
        *last_disp_ms = now;
        DispMgr_OverRange();
    }
}

static bool over_angle_released(float angle)
{
    return fabsf(angle) <= ANGLE_RELEASE_THRESHOLD;
}

static bool over_stage_move_to_release(void)
{
    uint8_t dir = over_dir_to_zero();
    if (!X_V2_Vel_Control(1, dir, OVER_VEL_ACCEL, OVER_SPEED_TO_ZERO, false)) {
        return false;
    }

    uint32_t start = GetTickMs();
    uint32_t last_disp = 0;

    while (GetTickMs() - start < OVER_WAIT_MS) {
        over_refresh_display(&last_disp);

        float angle = 0.0f;
        if (Serial_ReadAngle(&angle) && over_angle_released(angle)) {
            over_stop_velocity(dir);
            s_over_positive = (angle >= 0.0f);
            return true;
        }

        DelayMs(OVER_POLL_DELAY_MS);
    }

    over_stop_velocity(dir);

    float angle = 0.0f;
    if (Serial_ReadAngle(&angle)) {
        s_over_positive = (angle >= 0.0f);
    }
    return true;
}

static bool over_stage_recover_safe_position(void)
{
    return MotorService_MoveAbsolute(over_safe_target(),
                                     OVER_SPEED_TO_SAFE,
                                     ANGLE_POLL_THRESHOLD,
                                     OVER_RECOVER_TIMEOUT,
                                     0U);
}

static void over_stage_release_torque(void)
{
    MotorService_SafeRelease();
    DispMgr_Done();
    DelayMs(OVER_DONE_WAIT_MS);
}

bool OverRange_Recovery(void)
{
    if (!MotorService_Enable(true, RESP_TIMEOUT_DEFAULT) ||
        !over_stage_move_to_release() ||
        !over_stage_recover_safe_position()) {
        MotorService_SafeRelease();
        DispMgr_SmartMessage("RECOVERY FAIL");
        return false;
    }
    over_stage_release_torque();
    return true;
}

static void human_drive_update_display(float angle)
{
    /* angle 来自电机编码器；MapAngleToServo() 转为车辆前轮角。pedal 快照提供同周期
       车速/挡位，分别发布给无线任务和显示任务，形成“传感器 -> 状态 -> 两个消费者”。 */
    float ackermann_angle = MapAngleToServo(angle);
    PedalState_t pedal = Pedal_GetSnapshot();

    DriveData_Update(pedal.current_speed, ackermann_angle);
    DispMgr_DriveMode(angle, ackermann_angle, pedal.current_speed, Pedal_GetGearText());
}

static void human_drive_check_overrange(float angle)
{
    if (fabsf(angle) <= ANGLE_OVER_THRESHOLD) {
        return;
    }

    /* 先记住越界侧，恢复函数据此选择指向零点的运动方向；同时清零车速并禁止远端
       设置原点，防止保护动作进行中出现互相冲突的控制源。 */
    s_over_positive = (angle > 0.0f);
    Pedal_ResetSpeed();
    SmartDrive_SetOriginSetInhibited(true);
    (void)OverRange_Recovery();
    SmartDrive_SetOriginSetInhibited(false);
}

/*
 * One manual-drive cycle:
 *   1. Update pedal sampling and speed integration.
 *   2. Read motor angle.
 *   3. Submit display state.
 *   4. Check over-range protection.
 *
 * main.c calls HumanDrive_Run() once; this module owns the drive loop.
 */
static void human_drive_cycle(void)
{
    static uint8_t angle_read_failures = 0U;

    Pedal_Update();

    float angle = 0.0f;
    if (Serial_ReadAngle(&angle)) {
        angle_read_failures = 0U;
        AngleState_Set(angle);
        human_drive_update_display(angle);
        human_drive_check_overrange(angle);
    } else {
        if (angle_read_failures < UINT8_MAX) {
            angle_read_failures++;
        }
        if (angle_read_failures >= HUMAN_ANGLE_FAILURE_LIMIT) {
            Pedal_ResetSpeed();
            DispMgr_SmartMessage("ANGLE RX LOST");
        }

        DelayMs(SPEED_CTRL_PERIOD_MS);
        return;
    }

    DelayMs(SPEED_CTRL_PERIOD_MS);
    if (!SmartDrive_IsActive()) {
        TorqueCenter_Start();
    }
}

void HumanDrive_Run(void)
{
    AngleState_Set(0.0f);
    (void)SmartDrive_Init();

    while (1) {
        if (SmartDrive_ServiceOriginSet()) {
            DelayMs(10U);
        } else if (SmartDrive_IsActive()) {
            SmartDrive_Run();
        } else {
            human_drive_cycle();
        }
    }
}
