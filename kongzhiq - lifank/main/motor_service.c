/**
 * @file    motor_service.c
 * @brief   转向电机协议之上的同步、安全业务服务。
 *
 * 命令来源：启动回零、自检、人工回正和智能驾驶模块。
 * 应答来源：usart.c 收到的电机原始帧；本层校验地址、命令码、长度和帧尾，并转换为
 * 角度/状态/结果枚举后返回上层。所有运动入口在失败时保留可判定返回值，调用方可
 * 统一执行 MotorService_SafeRelease()，避免业务模块重复解释厂家协议字节。
 */

#include "motor_service.h"

#include <math.h>
#include <string.h>

#include "X_V2.h"
#include "app_common.h"
#include "usart.h"

#define MOTOR_ADDR                    1U
#define MOTOR_FRAME_END             0x6BU
#define MOTOR_REPLY_OK              0x02U
#define MOTOR_REPLY_ALREADY_ZERO    0x12U
#define MOTOR_REPLY_COMPLETE        0x9FU
#define MOTOR_REPLY_PARAM_ERROR     0xE2U
#define MOTOR_REPLY_FORMAT_ERROR    0xEEU
#define MOTOR_HOME_POLL_MS           100U
#define MOTOR_HOME_STATUS_GRACE_MS   300U
#define MOTOR_HOME_MODE_STORED_NEAREST 0U
#define MOTOR_ZERO_SYNC_TIMEOUT_MS    700U
#define MOTOR_ZERO_TOLERANCE_DEG       3.0f
#define MOTOR_DIRECTION_CW              0U
#define MOTOR_DIRECTION_CCW             1U

static bool valid_frame(const uint8_t *frame,
                        uint16_t len,
                        uint8_t expected_code,
                        uint16_t expected_len)
{
    return frame != NULL &&
           len == expected_len &&
           frame[0] == MOTOR_ADDR &&
           frame[1] == expected_code &&
           frame[len - 1U] == MOTOR_FRAME_END;
}

static void discard_queued_frames(void)
{
    /* 清除上一条命令迟到的应答，防止它被下一次同步等待误认为当前命令的响应。 */
    uint16_t len = 0U;
    while (uart_poll_response(&len) != NULL) {
    }
}

static bool command_explicitly_rejected(uint8_t code, uint32_t wait_ms);

static bool wait_for_frame(uint8_t code,
                           uint16_t expected_len,
                           uint8_t *out,
                           uint32_t timeout_ms)
{
    /* uart_poll_response() 返回的缓冲区由串口模块拥有且可能被后续接收覆盖，因此
       匹配成功后立即复制到调用方 out；未匹配帧直接丢弃，直至超时。 */
    uint32_t started = GetTickMs();
    while ((GetTickMs() - started) < timeout_ms) {
        uint16_t len = 0U;
        const uint8_t *frame = uart_poll_response(&len);
        if (valid_frame(frame, len, code, expected_len)) {
            if (out != NULL) {
                memcpy(out, frame, len);
            }
            return true;
        }
        DelayMs(1U);
    }
    return false;
}

static void decode_homing_status(uint8_t raw, motor_homing_status_t *status)
{
    /* raw 来自电机 S_OFLAG 应答的状态字节，拆位后的结构交给启动安全门判断。 */
    status->raw = raw;
    status->encoder_ready = (raw & 0x01U) != 0U;
    status->calibration_ready = (raw & 0x02U) != 0U;
    status->homing = (raw & 0x04U) != 0U;
    status->homing_failed = (raw & 0x08U) != 0U;
    status->over_temperature = (raw & 0x10U) != 0U;
    status->over_current = (raw & 0x20U) != 0U;
}

bool MotorService_ReadAngle(float *angle, uint32_t timeout_ms)
{
    if (angle == NULL) {
        return false;
    }

    discard_queued_frames();
    if (!X_V2_Read_Sys_Params(MOTOR_ADDR, S_CPOS)) {
        return false;
    }

    uint8_t frame[8];
    if (!wait_for_frame(0x36U, sizeof(frame), frame, timeout_ms)) {
        return false;
    }

    if (frame[2] > 1U) {
        return false;
    }

    /* 线缆字段为大端 32 位 0.1° 绝对值；先提升到 uint32_t 再移位，避免 8 位类型
       提升/符号扩展造成高位错误。符号位独立放在 frame[2]。 */
    uint32_t raw = ((uint32_t)frame[3] << 24) |
                   ((uint32_t)frame[4] << 16) |
                   ((uint32_t)frame[5] << 8) |
                   (uint32_t)frame[6];
    /* 厂家协议规定 0/1 表示协议正/负方向；本车机械安装约定逆时针/左转为应用负值，
       因而在硬件边界统一翻转坐标。上层只使用车辆坐标，不能再次解释厂家方向位。 */
    float decoded_angle = (frame[2] == 1U) ? -(float)raw / 10.0f
                                           : (float)raw / 10.0f;
#if MOTOR_ANGLE_SIGN_INVERT
    /* 新电机 0x36 角度符号与旧电机互为相反数，在硬件边界统一取反，上层只使用
       车辆坐标（左负右正），不再感知厂家方向位。 */
    decoded_angle = -decoded_angle;
#endif
    *angle = decoded_angle;
    return true;
}

bool MotorService_ReadHomingStatus(motor_homing_status_t *status,
                                   uint32_t timeout_ms)
{
    if (status == NULL) {
        return false;
    }

    discard_queued_frames();
    if (!X_V2_Read_Sys_Params(MOTOR_ADDR, S_OFLAG)) {
        return false;
    }

    uint8_t frame[4];
    if (!wait_for_frame(0x3BU, sizeof(frame), frame, timeout_ms)) {
        return false;
    }

    decode_homing_status(frame[2], status);
    return true;
}

static bool home_preflight(motor_homing_status_t *status)
{
    bool link_seen = false;
    uint32_t started = GetTickMs();
    while ((GetTickMs() - started) < 2000U) {
        if (MotorService_ReadHomingStatus(status, 300U)) {
            link_seen = true;
            if (status->over_current || status->over_temperature ||
                (status->encoder_ready && status->calibration_ready)) {
                return true;
            }
        }
        DelayMs(50U);
    }
    return link_seen;
}

motor_home_result_t MotorService_HomeStoredOrigin(uint32_t timeout_ms,
                                                  motor_homing_status_t *final_status,
                                                  float *final_angle)
{
    motor_homing_status_t status = {0};
    if (!home_preflight(&status)) {
        return MOTOR_HOME_NO_LINK;
    }
    if (status.over_current || status.over_temperature) {
        return MOTOR_HOME_PROTECTED;
    }
    if (!status.encoder_ready || !status.calibration_ready) {
        return MOTOR_HOME_NOT_READY;
    }

    discard_queued_frames();
    /* 模式 00 回到此前用 01 93 88 01 6B 保存的单圈机械原点。启动时绝不能再次下发
       0x93，否则会把“当前上电位置”覆盖成新原点，后续角度坐标将失去机械基准。 */
    if (!X_V2_Origin_Trigger_Return(MOTOR_ADDR,
                                    MOTOR_HOME_MODE_STORED_NEAREST,
                                    false)) {
        return MOTOR_HOME_TX_FAILED;
    }

    bool observed_homing = false;
    bool status_seen = false;
    bool explicit_completion = false;
    bool completion_candidate = false;
    uint32_t started = GetTickMs();
    uint32_t last_poll = started - MOTOR_HOME_POLL_MS;

    while ((GetTickMs() - started) < timeout_ms) {
        uint32_t now = GetTickMs();
        if ((now - last_poll) >= MOTOR_HOME_POLL_MS) {
            last_poll = now;
            if (!X_V2_Read_Sys_Params(MOTOR_ADDR, S_OFLAG)) {
                return MOTOR_HOME_TX_FAILED;
            }
        }

        uint16_t len = 0U;
        const uint8_t *frame = uart_poll_response(&len);
        if (frame == NULL) {
            DelayMs(5U);
            continue;
        }
        if (len < 4U || frame[0] != MOTOR_ADDR ||
            frame[len - 1U] != MOTOR_FRAME_END) {
            continue;
        }

        if (frame[1] == 0x9AU && len == 4U) {
            switch (frame[2]) {
            case MOTOR_REPLY_OK:
                break;
            case MOTOR_REPLY_ALREADY_ZERO:
            case MOTOR_REPLY_COMPLETE:
                explicit_completion = true;
                break;
            case MOTOR_REPLY_PARAM_ERROR:
            case MOTOR_REPLY_FORMAT_ERROR:
                return MOTOR_HOME_COMMAND_REJECTED;
            default:
                break;
            }
            continue;
        }

        if (frame[1] != 0x3BU || len != 4U) {
            continue;
        }

        decode_homing_status(frame[2], &status);
        status_seen = true;
        if (status.over_current || status.over_temperature) {
            return MOTOR_HOME_PROTECTED;
        }
        if (!status.encoder_ready || !status.calibration_ready) {
            return MOTOR_HOME_NOT_READY;
        }
        if (status.homing_failed) {
            return MOTOR_HOME_FAILED;
        }
        if (status.homing) {
            observed_homing = true;
            completion_candidate = false;
            continue;
        }

        if (explicit_completion || observed_homing ||
            (GetTickMs() - started) >= MOTOR_HOME_STATUS_GRACE_MS) {
            completion_candidate = true;
            break;
        }
    }

    if (!status_seen || !completion_candidate) {
        return MOTOR_HOME_TIMEOUT;
    }

    /* Single-turn homing reaches the stored mechanical point, but that point
       is not necessarily the multi-turn coordinate zero used by absolute
       position commands.  Rebase the volatile coordinate only after homing;
       this keeps the stored origin intact and gives self-check a 0-degree
       reference for -720 -> +720 -> 0. */
    discard_queued_frames();
    if (!X_V2_Zero_Current_Position(MOTOR_ADDR)) {
        return MOTOR_HOME_TX_FAILED;
    }
    if (command_explicitly_rejected(0x0AU, 100U)) {
        return MOTOR_HOME_COMMAND_REJECTED;
    }

    float angle = 0.0f;
    bool angle_seen = false;
    bool coordinate_zeroed = false;
    uint32_t zero_started = GetTickMs();
    while ((GetTickMs() - zero_started) < MOTOR_ZERO_SYNC_TIMEOUT_MS) {
        if (MotorService_ReadAngle(&angle, 250U)) {
            angle_seen = true;
            if (fabsf(angle) <= MOTOR_ZERO_TOLERANCE_DEG) {
                coordinate_zeroed = true;
                break;
            }
        }
        DelayMs(20U);
    }
    if (!angle_seen) {
        return MOTOR_HOME_NO_LINK;
    }
    if (!coordinate_zeroed) {
        return MOTOR_HOME_POSITION_INVALID;
    }

    if (final_status != NULL) {
        *final_status = status;
    }
    if (final_angle != NULL) {
        *final_angle = angle;
    }
    return MOTOR_HOME_OK;
}

static bool command_explicitly_rejected(uint8_t code, uint32_t wait_ms)
{
    uint8_t frame[4];
    if (!wait_for_frame(code, sizeof(frame), frame, wait_ms)) {
        return false;
    }
    return frame[2] == MOTOR_REPLY_PARAM_ERROR ||
           frame[2] == MOTOR_REPLY_FORMAT_ERROR;
}

bool MotorService_MoveAbsolute(float target_angle,
                               float speed_rpm,
                               float tolerance_deg,
                               uint32_t timeout_ms,
                               uint16_t max_current_ma)
{
    if (!isfinite(target_angle) || !isfinite(speed_rpm) ||
        !isfinite(tolerance_deg) || speed_rpm <= 0.0f || tolerance_deg < 0.0f) {
        return false;
    }

    uint8_t direction = (target_angle < 0.0f)
                            ? MOTOR_DIRECTION_CCW
                            : MOTOR_DIRECTION_CW;
    discard_queued_frames();

    /* max_current_ma > 0 时走 0xCB 限电流位置模式（自检力矩上限）；为 0 时保持
       原 0xFB 直通限速位置模式（不限流），用于超范围安全恢复路径。 */
    uint8_t command_code;
    if (max_current_ma > 0U) {
        if (!X_V2_Bypass_Pos_LV_LC_Control(MOTOR_ADDR,
                                           direction,
                                           speed_rpm,
                                           fabsf(target_angle),
                                           1U,
                                           false,
                                           max_current_ma)) {
            return false;
        }
        command_code = 0xCBU;
    } else {
        if (!X_V2_Bypass_Pos_LV_Control(MOTOR_ADDR,
                                        direction,
                                        speed_rpm,
                                        fabsf(target_angle),
                                        1U,
                                        false)) {
            return false;
        }
        command_code = 0xFBU;
    }
    if (command_explicitly_rejected(command_code, 100U)) {
        return false;
    }

    uint32_t started = GetTickMs();
    while ((GetTickMs() - started) < timeout_ms) {
        float angle = 0.0f;
        if (MotorService_ReadAngle(&angle, 300U) &&
            fabsf(angle - target_angle) <= tolerance_deg) {
            return true;
        }
        DelayMs(50U);
    }
    return false;
}

bool MotorService_Enable(bool enabled, uint32_t timeout_ms)
{
    discard_queued_frames();
    if (!X_V2_En_Control(MOTOR_ADDR, enabled, false)) {
        return false;
    }

    uint8_t frame[4];
    if (!wait_for_frame(0xF3U, sizeof(frame), frame, timeout_ms)) {
        /* Response=None/Reached is a valid motor configuration. */
        return true;
    }
    return frame[2] == MOTOR_REPLY_OK || frame[2] == MOTOR_REPLY_COMPLETE;
}

void MotorService_SafeRelease(void)
{
    discard_queued_frames();
    (void)X_V2_Origin_Interrupt(MOTOR_ADDR);
    (void)command_explicitly_rejected(0x9CU, 50U);
    (void)X_V2_Torque_Control(MOTOR_ADDR, 0U, 1000U, 0U, false);
    (void)command_explicitly_rejected(0xF5U, 50U);
    (void)X_V2_En_Control(MOTOR_ADDR, false, false);
    (void)command_explicitly_rejected(0xF3U, 50U);
}

motor_origin_set_result_t MotorService_StoreCurrentAsOrigin(void)
{
    /* Local safety policy: release torque and disable the motor before
       persisting the operator-selected mechanical point. */
    MotorService_SafeRelease();
    discard_queued_frames();

    if (!X_V2_Store_SingleTurn_Origin(MOTOR_ADDR)) {
        return MOTOR_ORIGIN_SET_TX_FAILED;
    }

    uint8_t store_reply[4];
    if (!wait_for_frame(0x93U,
                        sizeof(store_reply),
                        store_reply,
                        500U)) {
        return MOTOR_ORIGIN_SET_NO_REPLY;
    }
    if (store_reply[2] != MOTOR_REPLY_OK) {
        return MOTOR_ORIGIN_SET_REJECTED;
    }

    /* Keep the newly stored mechanical origin and the current runtime
       absolute coordinate aligned, so manual mode can continue immediately. */
    discard_queued_frames();
    if (!X_V2_Zero_Current_Position(MOTOR_ADDR)) {
        return MOTOR_ORIGIN_SET_TX_FAILED;
    }
    if (command_explicitly_rejected(0x0AU, 100U)) {
        return MOTOR_ORIGIN_SET_REJECTED;
    }

    uint32_t started = GetTickMs();
    while ((GetTickMs() - started) < MOTOR_ZERO_SYNC_TIMEOUT_MS) {
        float angle = 0.0f;
        if (MotorService_ReadAngle(&angle, 250U) &&
            fabsf(angle) <= MOTOR_ZERO_TOLERANCE_DEG) {
            return MOTOR_ORIGIN_SET_OK;
        }
        DelayMs(20U);
    }
    return MOTOR_ORIGIN_SET_ZERO_SYNC_FAILED;
}

const char *MotorService_HomeResultText(motor_home_result_t result)
{
    switch (result) {
    case MOTOR_HOME_OK: return "HOME OK";
    case MOTOR_HOME_NO_LINK: return "HOME: NO MOTOR";
    case MOTOR_HOME_TX_FAILED: return "HOME: UART TX";
    case MOTOR_HOME_NOT_READY: return "HOME: MOTOR NRDY";
    case MOTOR_HOME_PROTECTED: return "HOME: PROTECTED";
    case MOTOR_HOME_COMMAND_REJECTED: return "HOME: CMD ERROR";
    case MOTOR_HOME_FAILED: return "HOME: FAILED";
    case MOTOR_HOME_TIMEOUT: return "HOME: TIMEOUT";
    case MOTOR_HOME_POSITION_INVALID: return "HOME: ZERO SYNC";
    default: return "HOME: UNKNOWN";
    }
}
