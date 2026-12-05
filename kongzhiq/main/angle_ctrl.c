/*
 * 外部力反馈方向盘电机控制。
 * 电机事务、回零、自检和回中曲线与主控制器当前已验证实现保持一致。
 */
#include "angle_ctrl.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "driver/uart.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define MOTOR_ADDR                       1U
#define MOTOR_FRAME_END                0x6BU
#define MOTOR_REPLY_OK                 0x02U
#define MOTOR_REPLY_ALREADY_ZERO       0x12U
#define MOTOR_REPLY_COMPLETE           0x9FU
#define MOTOR_REPLY_PARAM_ERROR        0xE2U
#define MOTOR_REPLY_FORMAT_ERROR       0xEEU

#define MOTOR_POWER_ON_DELAY_MS         500U
#define MOTOR_INIT_READ_TIMEOUT_MS      300U
#define MOTOR_RUNTIME_READ_TIMEOUT_MS    80U
#define MOTOR_RUNTIME_FAILURE_LIMIT       3U
#define MOTOR_HOME_TIMEOUT_MS         15000U
#define MOTOR_HOME_POLL_MS              100U
#define MOTOR_HOME_STATUS_GRACE_MS      300U
#define MOTOR_ZERO_SYNC_TIMEOUT_MS      700U
#define MOTOR_ZERO_TOLERANCE_DEG          3.0f

#define SELF_CHECK_SPEED_RPM             20.0f
#define SELF_CHECK_CURRENT_MA          2000U
#define SELF_CHECK_LEFT_TIMEOUT_MS    10000U
#define SELF_CHECK_RIGHT_TIMEOUT_MS   12000U
#define SELF_CHECK_HOME_TIMEOUT_MS    10000U
#define SELF_CHECK_TOLERANCE_DEG          5.0f

#define TC_MIN_CURRENT                 1000U
#define TC_MAX_CURRENT                 4000U
#define TC_SOFT_MIN_CURRENT              20U
#define TC_SOFT_MIN_SPEED                 1.0f
#define TC_MIN_SPEED                      5.0f
#define TC_MAX_SPEED                     78.0f
#define TC_ACCEL                        100U
#define TC_STOP_THRESHOLD                 0.5f
#define TC_DEAD_ZONE                      2.0f
#define TC_SOFT_ZONE                     10.0f
#define TC_HOLD_TIME_MS                  100U
#define TC_ANG_VEL_THRESH                  2.0f
#define TC_FEEL_SPEED_LOW                  0.0f
#define TC_FEEL_SPEED_HIGH               100.0f
#define TC_TORQUE_SCALE_LOW                0.40f
#define TC_TORQUE_SCALE_HIGH               1.00f
#define TC_TORQUE_SCALE_ALPHA              0.08f
#define MOTOR_RX_FRAME_MAX                 20U
#define MOTOR_ALT_UART_TX_GPIO             10
#define MOTOR_ALT_UART_RX_GPIO             11

typedef struct {
    uint8_t raw;
    bool encoder_ready;
    bool calibration_ready;
    bool homing;
    bool homing_failed;
    bool over_temperature;
    bool over_current;
} motor_status_t;

static const char *TAG = "angle_ctrl";
static bool s_ready;
static bool s_output_active;
static uint8_t s_runtime_read_failures;
static float s_angle;
static float s_previous_angle;
static float s_torque_scale = TC_TORQUE_SCALE_LOW;
static int64_t s_dead_zone_since;
static angle_ctrl_error_t s_error = ANGLE_CTRL_ERROR_NONE;
static int s_uart_tx_gpio = MOTOR_UART_TX_GPIO;
static int s_uart_rx_gpio = MOTOR_UART_RX_GPIO;

static uint16_t scale_abs_10_u16(float value)
{
    float scaled = fabsf(value) * 10.0f;
    if (scaled > 65535.0f) scaled = 65535.0f;
    return (uint16_t)scaled;
}

static uint32_t scale_abs_10_u32(float value)
{
    double scaled = fabs((double)value) * 10.0;
    if (scaled > 4294967295.0) scaled = 4294967295.0;
    return (uint32_t)scaled;
}

static uint8_t command_direction_for_signed_motion(float signed_motion)
{
    uint8_t direction = signed_motion < 0.0f ? 1U : 0U;
#if MOTOR_COMMAND_DIRECTION_INVERT
    direction ^= 1U;
#endif
    return direction;
}

static bool motor_write(const uint8_t *frame, size_t length)
{
    if (frame == NULL || length == 0U) return false;
    return uart_write_bytes(MOTOR_UART_PORT, (const char *)frame, length) == (int)length;
}

/* 位置数据中可能出现 0x6B，必须按命令对应的固定长度组帧。 */
static size_t response_length_for_code(uint8_t code)
{
    switch (code) {
    case 0x22U: return 18U;
    case 0x36U: return 8U;
    case 0x3CU: return 5U;
    case 0x0AU:
    case 0x3AU:
    case 0x3BU:
    case 0x9AU:
    case 0x9CU:
    case 0x93U:
    case 0xCBU:
    case 0xC6U:
    case 0xF3U:
    case 0xF5U:
    case 0xF6U:
    case 0xFBU:
    case 0xFEU:
    case 0xFFU:
        return 4U;
    default:
        return 0U;
    }
}

static bool read_next_frame(uint8_t *out, size_t capacity, size_t *length,
                            uint32_t timeout_ms)
{
    if (out == NULL || length == NULL || capacity < 4U) return false;
    int64_t deadline = esp_timer_get_time() + (int64_t)timeout_ms * 1000;
    size_t used = 0U;
    size_t expected = 0U;

    while (esp_timer_get_time() < deadline) {
        uint8_t byte = 0U;
        TickType_t wait_ticks = pdMS_TO_TICKS(5);
        if (wait_ticks == 0U) wait_ticks = 1U;
        if (uart_read_bytes(MOTOR_UART_PORT, &byte, 1U, wait_ticks) != 1) continue;
        if (used == 0U) {
            if (byte != MOTOR_ADDR) continue;
            out[used++] = byte;
            continue;
        }
        if (used >= capacity) {
            used = byte == MOTOR_ADDR ? 1U : 0U;
            expected = 0U;
            if (used == 1U) out[0] = byte;
            continue;
        }

        out[used++] = byte;
        if (used == 2U) expected = response_length_for_code(out[1]);
        if (expected > capacity) {
            used = 0U;
            expected = 0U;
            continue;
        }
        if (expected > 0U && used == expected) {
            if (out[used - 1U] == MOTOR_FRAME_END) {
                *length = used;
                return true;
            }
            used = 0U;
            expected = 0U;
        } else if (expected == 0U && used > 2U && byte == MOTOR_FRAME_END) {
            *length = used;
            return true;
        }
    }
    return false;
}

static bool wait_for_frame(uint8_t code, size_t expected_length,
                           uint8_t *out, uint32_t timeout_ms)
{
    int64_t deadline = esp_timer_get_time() + (int64_t)timeout_ms * 1000;
    while (esp_timer_get_time() < deadline) {
        int64_t remaining_us = deadline - esp_timer_get_time();
        uint32_t remaining_ms = remaining_us > 0 ?
            (uint32_t)((remaining_us + 999) / 1000) : 0U;
        uint8_t frame[MOTOR_RX_FRAME_MAX];
        size_t length = 0U;
        if (!read_next_frame(frame, sizeof(frame), &length, remaining_ms)) return false;
        if (length == expected_length && frame[0] == MOTOR_ADDR &&
            frame[1] == code && frame[length - 1U] == MOTOR_FRAME_END) {
            if (out != NULL) memcpy(out, frame, length);
            return true;
        }
    }
    return false;
}

static void discard_rx(void)
{
    (void)uart_flush_input(MOTOR_UART_PORT);
}

static bool configure_uart_pins(int tx_gpio, int rx_gpio)
{
    if (uart_set_pin(MOTOR_UART_PORT, tx_gpio, rx_gpio,
                     UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) != ESP_OK) {
        return false;
    }
    s_uart_tx_gpio = tx_gpio;
    s_uart_rx_gpio = rx_gpio;
    discard_rx();
    ESP_LOGI(TAG, "trying motor UART%d TX=%d RX=%d",
             MOTOR_UART_PORT, tx_gpio, rx_gpio);
    return true;
}

static void decode_status(uint8_t raw, motor_status_t *status)
{
    status->raw = raw;
    status->encoder_ready = (raw & 0x01U) != 0U;
    status->calibration_ready = (raw & 0x02U) != 0U;
    status->homing = (raw & 0x04U) != 0U;
    status->homing_failed = (raw & 0x08U) != 0U;
    status->over_temperature = (raw & 0x10U) != 0U;
    status->over_current = (raw & 0x20U) != 0U;
}

static bool send_read_status(void)
{
    const uint8_t frame[3] = {MOTOR_ADDR, 0x3BU, MOTOR_FRAME_END};
    return motor_write(frame, sizeof(frame));
}

static bool read_status(motor_status_t *status, uint32_t timeout_ms)
{
    uint8_t frame[4];
    discard_rx();
    if (!send_read_status() || !wait_for_frame(0x3BU, sizeof(frame), frame, timeout_ms)) {
        return false;
    }
    decode_status(frame[2], status);
    return true;
}

static bool read_angle_raw(float *angle, uint32_t timeout_ms)
{
    if (angle == NULL) return false;
    const uint8_t request[3] = {MOTOR_ADDR, 0x36U, MOTOR_FRAME_END};
    uint8_t frame[8];
    discard_rx();
    if (!motor_write(request, sizeof(request)) ||
        !wait_for_frame(0x36U, sizeof(frame), frame, timeout_ms) || frame[2] > 1U) {
        return false;
    }

    uint32_t raw = ((uint32_t)frame[3] << 24) |
                   ((uint32_t)frame[4] << 16) |
                   ((uint32_t)frame[5] << 8) |
                   (uint32_t)frame[6];
    float decoded = frame[2] == 1U ? -(float)raw / 10.0f : (float)raw / 10.0f;
#if MOTOR_ANGLE_SIGN_INVERT
    decoded = -decoded;
#endif
    if (!isfinite(decoded)) return false;
    *angle = decoded;
    return true;
}

static bool command_explicitly_rejected(uint8_t command, uint32_t timeout_ms)
{
    uint8_t frame[4];
    if (!wait_for_frame(command, sizeof(frame), frame, timeout_ms)) return false;
    return frame[2] == MOTOR_REPLY_PARAM_ERROR || frame[2] == MOTOR_REPLY_FORMAT_ERROR;
}

static bool send_enable_command(bool enabled)
{
    const uint8_t frame[6] = {
        MOTOR_ADDR, 0xF3U, 0xABU, enabled ? 1U : 0U, 0U, MOTOR_FRAME_END,
    };
    return motor_write(frame, sizeof(frame));
}

static bool motor_enable(bool enabled, uint32_t timeout_ms)
{
    discard_rx();
    if (!send_enable_command(enabled)) return false;
    uint8_t frame[4];
    if (!wait_for_frame(0xF3U, sizeof(frame), frame, timeout_ms)) return true;
    return frame[2] == MOTOR_REPLY_OK || frame[2] == MOTOR_REPLY_COMPLETE;
}

static bool send_home(void)
{
    const uint8_t frame[5] = {MOTOR_ADDR, 0x9AU, 0U, 0U, MOTOR_FRAME_END};
    return motor_write(frame, sizeof(frame));
}

static bool send_zero(void)
{
    const uint8_t frame[4] = {MOTOR_ADDR, 0x0AU, 0x6DU, MOTOR_FRAME_END};
    return motor_write(frame, sizeof(frame));
}

static bool send_velocity(float velocity, uint8_t direction, uint16_t current)
{
    uint16_t speed = scale_abs_10_u16(velocity);
    uint8_t frame[11] = {
        MOTOR_ADDR, 0xC6U, direction,
        (uint8_t)(TC_ACCEL >> 8), (uint8_t)TC_ACCEL,
        (uint8_t)(speed >> 8), (uint8_t)speed, 0U,
        (uint8_t)(current >> 8), (uint8_t)current, MOTOR_FRAME_END,
    };
    return motor_write(frame, sizeof(frame));
}

static bool send_position_limited(float target_angle)
{
    uint8_t direction = command_direction_for_signed_motion(target_angle);
    uint16_t speed = scale_abs_10_u16(SELF_CHECK_SPEED_RPM);
    uint32_t position = scale_abs_10_u32(target_angle);
    uint8_t frame[14] = {
        MOTOR_ADDR, 0xCBU, direction,
        (uint8_t)(speed >> 8), (uint8_t)speed,
        (uint8_t)(position >> 24), (uint8_t)(position >> 16),
        (uint8_t)(position >> 8), (uint8_t)position,
        1U, 0U,
        (uint8_t)(SELF_CHECK_CURRENT_MA >> 8), (uint8_t)SELF_CHECK_CURRENT_MA,
        MOTOR_FRAME_END,
    };
    return motor_write(frame, sizeof(frame));
}

static void motor_safe_release(void)
{
    const uint8_t interrupt[4] = {MOTOR_ADDR, 0x9CU, 0x48U, MOTOR_FRAME_END};
    const uint8_t torque_zero[9] = {
        MOTOR_ADDR, 0xF5U, 0U, 0x03U, 0xE8U, 0U, 0U, 0U, MOTOR_FRAME_END,
    };
    discard_rx();
    (void)motor_write(interrupt, sizeof(interrupt));
    (void)command_explicitly_rejected(0x9CU, 50U);
    (void)motor_write(torque_zero, sizeof(torque_zero));
    (void)command_explicitly_rejected(0xF5U, 50U);
    (void)send_enable_command(false);
    (void)command_explicitly_rejected(0xF3U, 50U);
    s_output_active = false;
}

static bool fail_init(angle_ctrl_error_t error, uint8_t raw_status)
{
    s_error = error;
    s_ready = false;
    ESP_LOGE(TAG, "%s, status=0x%02X", angle_ctrl_error_text(), raw_status);
    motor_safe_release();
    return false;
}

static bool home_preflight(motor_status_t *status)
{
    bool link_seen = false;
    int64_t deadline = esp_timer_get_time() + 2000000LL;
    while (esp_timer_get_time() < deadline) {
        if (read_status(status, MOTOR_INIT_READ_TIMEOUT_MS)) {
            link_seen = true;
            if (status->over_current || status->over_temperature ||
                (status->encoder_ready && status->calibration_ready)) break;
        }
        vTaskDelay(pdMS_TO_TICKS(50));
    }
    return link_seen;
}

static bool home_stored_origin(float *final_angle)
{
    motor_status_t status = {0};
    if (!home_preflight(&status)) return fail_init(ANGLE_CTRL_ERROR_NO_MOTOR, 0U);
    if (status.over_current || status.over_temperature) {
        return fail_init(ANGLE_CTRL_ERROR_PROTECTED, status.raw);
    }
    if (!status.encoder_ready || !status.calibration_ready) {
        return fail_init(ANGLE_CTRL_ERROR_NOT_READY, status.raw);
    }

    discard_rx();
    if (!send_home()) return fail_init(ANGLE_CTRL_ERROR_HOME_TX, status.raw);
    bool observed_homing = false;
    bool status_seen = false;
    bool explicit_completion = false;
    bool completion_candidate = false;
    int64_t started = esp_timer_get_time();
    int64_t deadline = started + (int64_t)MOTOR_HOME_TIMEOUT_MS * 1000;
    int64_t last_poll = started - (int64_t)MOTOR_HOME_POLL_MS * 1000;

    while (esp_timer_get_time() < deadline) {
        int64_t now = esp_timer_get_time();
        if ((now - last_poll) / 1000 >= MOTOR_HOME_POLL_MS) {
            last_poll = now;
            if (!send_read_status()) return fail_init(ANGLE_CTRL_ERROR_HOME_TX, status.raw);
        }

        uint8_t frame[MOTOR_RX_FRAME_MAX];
        size_t length = 0U;
        if (!read_next_frame(frame, sizeof(frame), &length, 20U)) continue;
        if (length < 4U || frame[0] != MOTOR_ADDR ||
            frame[length - 1U] != MOTOR_FRAME_END) continue;

        if (frame[1] == 0x9AU && length == 4U) {
            if (frame[2] == MOTOR_REPLY_ALREADY_ZERO || frame[2] == MOTOR_REPLY_COMPLETE) {
                explicit_completion = true;
            } else if (frame[2] == MOTOR_REPLY_PARAM_ERROR ||
                       frame[2] == MOTOR_REPLY_FORMAT_ERROR) {
                return fail_init(ANGLE_CTRL_ERROR_HOME_REJECTED, status.raw);
            }
            continue;
        }
        if (frame[1] != 0x3BU || length != 4U) continue;

        decode_status(frame[2], &status);
        status_seen = true;
        if (status.over_current || status.over_temperature) {
            return fail_init(ANGLE_CTRL_ERROR_PROTECTED, status.raw);
        }
        if (!status.encoder_ready || !status.calibration_ready) {
            return fail_init(ANGLE_CTRL_ERROR_NOT_READY, status.raw);
        }
        if (status.homing_failed) {
            return fail_init(ANGLE_CTRL_ERROR_HOME_FAILED, status.raw);
        }
        if (status.homing) {
            observed_homing = true;
            completion_candidate = false;
            continue;
        }
        if (explicit_completion || observed_homing ||
            (esp_timer_get_time() - started) / 1000 >= MOTOR_HOME_STATUS_GRACE_MS) {
            completion_candidate = true;
            break;
        }
    }
    if (!status_seen || !completion_candidate) {
        return fail_init(ANGLE_CTRL_ERROR_HOME_TIMEOUT, status.raw);
    }

    discard_rx();
    if (!send_zero()) return fail_init(ANGLE_CTRL_ERROR_HOME_TX, status.raw);
    if (command_explicitly_rejected(0x0AU, 100U)) {
        return fail_init(ANGLE_CTRL_ERROR_HOME_REJECTED, status.raw);
    }

    bool angle_seen = false;
    int64_t zero_deadline = esp_timer_get_time() +
                            (int64_t)MOTOR_ZERO_SYNC_TIMEOUT_MS * 1000;
    while (esp_timer_get_time() < zero_deadline) {
        float angle = 0.0f;
        if (read_angle_raw(&angle, MOTOR_INIT_READ_TIMEOUT_MS)) {
            angle_seen = true;
            if (fabsf(angle) <= MOTOR_ZERO_TOLERANCE_DEG) {
                if (final_angle != NULL) *final_angle = angle;
                return true;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    return fail_init(angle_seen ? ANGLE_CTRL_ERROR_ZERO_SYNC
                                : ANGLE_CTRL_ERROR_NO_MOTOR,
                     status.raw);
}

static bool move_absolute(float target_angle, uint32_t timeout_ms)
{
    if (!isfinite(target_angle) || fabsf(target_angle) > MOTOR_ANGLE_LIMIT) return false;
    discard_rx();
    if (!send_position_limited(target_angle)) return false;
    if (command_explicitly_rejected(0xCBU, 100U)) return false;

    int64_t deadline = esp_timer_get_time() + (int64_t)timeout_ms * 1000;
    float last_angle = 0.0f;
    while (esp_timer_get_time() < deadline) {
        float angle = 0.0f;
        if (read_angle_raw(&angle, MOTOR_INIT_READ_TIMEOUT_MS)) {
            last_angle = angle;
            if (fabsf(angle - target_angle) <= SELF_CHECK_TOLERANCE_DEG) return true;
        }
        vTaskDelay(pdMS_TO_TICKS(50));
    }
    ESP_LOGE(TAG, "position target=%.1f last=%.1f timeout=%ums",
             target_angle, last_angle, (unsigned)timeout_ms);
    return false;
}

static bool run_self_check(float *final_angle)
{
    if (!motor_enable(true, 500U)) return fail_init(ANGLE_CTRL_ERROR_ENABLE, 0U);
    vTaskDelay(pdMS_TO_TICKS(100));
    if (!move_absolute(-MOTOR_ANGLE_LIMIT, SELF_CHECK_LEFT_TIMEOUT_MS)) {
        return fail_init(ANGLE_CTRL_ERROR_CHECK_LEFT, 0U);
    }
    if (!move_absolute(MOTOR_ANGLE_LIMIT, SELF_CHECK_RIGHT_TIMEOUT_MS)) {
        return fail_init(ANGLE_CTRL_ERROR_CHECK_RIGHT, 0U);
    }
    if (!move_absolute(0.0f, SELF_CHECK_HOME_TIMEOUT_MS)) {
        return fail_init(ANGLE_CTRL_ERROR_CHECK_HOME, 0U);
    }
    float angle = 0.0f;
    if (!read_angle_raw(&angle, MOTOR_INIT_READ_TIMEOUT_MS) ||
        fabsf(angle) > SELF_CHECK_TOLERANCE_DEG) {
        return fail_init(ANGLE_CTRL_ERROR_CHECK_ZERO, 0U);
    }
    if (final_angle != NULL) *final_angle = angle;
    return true;
}

static float speed_scale(float vehicle_speed)
{
    float ratio = (fabsf(vehicle_speed) - TC_FEEL_SPEED_LOW) /
                  (TC_FEEL_SPEED_HIGH - TC_FEEL_SPEED_LOW);
    if (ratio < 0.0f) ratio = 0.0f;
    if (ratio > 1.0f) ratio = 1.0f;
    float smooth = ratio * ratio * (3.0f - 2.0f * ratio);
    return TC_TORQUE_SCALE_LOW +
           smooth * (TC_TORQUE_SCALE_HIGH - TC_TORQUE_SCALE_LOW);
}

static uint16_t centering_current(float absolute_angle, float scale)
{
    if (absolute_angle <= TC_STOP_THRESHOLD) return 0U;
    float base;
    if (absolute_angle < TC_SOFT_ZONE) {
        float ratio = (absolute_angle - TC_STOP_THRESHOLD) /
                      (TC_SOFT_ZONE - TC_STOP_THRESHOLD);
        if (ratio < 0.0f) ratio = 0.0f;
        if (ratio > 1.0f) ratio = 1.0f;
        base = TC_SOFT_MIN_CURRENT +
               ratio * ratio * (TC_MIN_CURRENT - TC_SOFT_MIN_CURRENT);
    } else {
        float ratio = (absolute_angle - TC_SOFT_ZONE) /
                      (MOTOR_ANGLE_LIMIT - TC_SOFT_ZONE);
        if (ratio > 1.0f) ratio = 1.0f;
        base = TC_MIN_CURRENT +
               ratio * ratio * (TC_MAX_CURRENT - TC_MIN_CURRENT);
    }
    float current = base * scale;
    if (current < TC_SOFT_MIN_CURRENT) current = TC_SOFT_MIN_CURRENT;
    if (current > TC_MAX_CURRENT) current = TC_MAX_CURRENT;
    return (uint16_t)(current + 0.5f);
}

static float centering_velocity(float absolute_angle)
{
    if (absolute_angle <= TC_STOP_THRESHOLD) return 0.0f;
    if (absolute_angle < TC_SOFT_ZONE) {
        float ratio = (absolute_angle - TC_STOP_THRESHOLD) /
                      (TC_SOFT_ZONE - TC_STOP_THRESHOLD);
        if (ratio < 0.0f) ratio = 0.0f;
        if (ratio > 1.0f) ratio = 1.0f;
        return TC_SOFT_MIN_SPEED + ratio * (TC_MIN_SPEED - TC_SOFT_MIN_SPEED);
    }
    float ratio = (absolute_angle - TC_SOFT_ZONE) /
                  (MOTOR_ANGLE_LIMIT - TC_SOFT_ZONE);
    if (ratio > 1.0f) ratio = 1.0f;
    return TC_MIN_SPEED + sqrtf(ratio) * (TC_MAX_SPEED - TC_MIN_SPEED);
}

bool angle_ctrl_init(void)
{
    s_ready = false;
    s_output_active = false;
    s_runtime_read_failures = 0U;
    s_error = ANGLE_CTRL_ERROR_NONE;
    uart_config_t config = {
        .baud_rate = MOTOR_UART_BAUDRATE,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    esp_err_t install = uart_driver_install(MOTOR_UART_PORT, 512, 0, 0, NULL, 0);
    if (install != ESP_OK && install != ESP_ERR_INVALID_STATE) {
        s_error = ANGLE_CTRL_ERROR_UART_INIT;
        return false;
    }
    if (uart_param_config(MOTOR_UART_PORT, &config) != ESP_OK ||
        !configure_uart_pins(MOTOR_UART_TX_GPIO, MOTOR_UART_RX_GPIO)) {
        s_error = ANGLE_CTRL_ERROR_UART_INIT;
        return false;
    }

    discard_rx();
    vTaskDelay(pdMS_TO_TICKS(MOTOR_POWER_ON_DELAY_MS));

    /* 当前工程保留了用户改过的 11/10 映射；无回包时自动尝试主控制器的 10/11。 */
    motor_status_t probe = {0};
    if (!home_preflight(&probe) &&
        (MOTOR_ALT_UART_TX_GPIO != MOTOR_UART_TX_GPIO ||
         MOTOR_ALT_UART_RX_GPIO != MOTOR_UART_RX_GPIO)) {
        if (!configure_uart_pins(MOTOR_ALT_UART_TX_GPIO, MOTOR_ALT_UART_RX_GPIO) ||
            !home_preflight(&probe)) {
            s_error = ANGLE_CTRL_ERROR_NO_MOTOR;
            ESP_LOGE(TAG, "%s on TX=%d RX=%d", angle_ctrl_error_text(),
                     s_uart_tx_gpio, s_uart_rx_gpio);
            motor_safe_release();
            return false;
        }
    }
    float angle = 0.0f;
    if (!home_stored_origin(&angle) || !run_self_check(&angle)) return false;

    s_angle = angle;
    s_previous_angle = angle;
    s_torque_scale = TC_TORQUE_SCALE_LOW;
    s_dead_zone_since = 0;
    s_error = ANGLE_CTRL_ERROR_NONE;
    s_ready = true;
    (void)send_velocity(0.0f, 0U, 0U);
    ESP_LOGI(TAG, "ready UART%d TX=%d RX=%d angle=%.1f",
             MOTOR_UART_PORT, s_uart_tx_gpio, s_uart_rx_gpio, angle);
    return true;
}

void angle_ctrl_service(float vehicle_speed)
{
    if (!s_ready) return;
    float angle = 0.0f;
    if (!read_angle_raw(&angle, MOTOR_RUNTIME_READ_TIMEOUT_MS)) {
        if (s_runtime_read_failures < UINT8_MAX) s_runtime_read_failures++;
        if (s_runtime_read_failures >= MOTOR_RUNTIME_FAILURE_LIMIT) {
            s_error = ANGLE_CTRL_ERROR_ANGLE_RX;
            ESP_LOGE(TAG, "%s", angle_ctrl_error_text());
            motor_safe_release();
            s_ready = false;
        }
        return;
    }
    s_runtime_read_failures = 0U;
    s_angle = angle;
    s_torque_scale += TC_TORQUE_SCALE_ALPHA *
                      (speed_scale(vehicle_speed) - s_torque_scale);
    float absolute = fabsf(angle);
    float angular_velocity = fabsf(angle - s_previous_angle) / 0.02f;
    s_previous_angle = angle;

    if (absolute <= TC_STOP_THRESHOLD ||
        (absolute < TC_DEAD_ZONE && angular_velocity < TC_ANG_VEL_THRESH &&
         s_dead_zone_since != 0 &&
         esp_timer_get_time() - s_dead_zone_since >= (int64_t)TC_HOLD_TIME_MS * 1000)) {
        if (s_output_active) {
            (void)send_velocity(0.0f, 0U, 0U);
            s_output_active = false;
        }
        return;
    }
    if (absolute < TC_DEAD_ZONE && s_dead_zone_since == 0) {
        s_dead_zone_since = esp_timer_get_time();
    } else if (absolute >= TC_DEAD_ZONE) {
        s_dead_zone_since = 0;
    }

    if (!send_velocity(centering_velocity(absolute),
                       command_direction_for_signed_motion(-angle),
                       centering_current(absolute, s_torque_scale))) {
        s_error = ANGLE_CTRL_ERROR_UART_TX;
        motor_safe_release();
        s_ready = false;
        return;
    }
    s_output_active = true;
}

float angle_ctrl_read(void)
{
    float mapped = s_angle * ANGLE_MAX / MOTOR_ANGLE_LIMIT;
    if (mapped > ANGLE_MAX) mapped = ANGLE_MAX;
    if (mapped < -ANGLE_MAX) mapped = -ANGLE_MAX;
    return mapped;
}

bool angle_ctrl_ready(void)
{
    return s_ready;
}

angle_ctrl_error_t angle_ctrl_error(void)
{
    return s_error;
}

const char *angle_ctrl_error_text(void)
{
    switch (s_error) {
    case ANGLE_CTRL_ERROR_NONE: return "MOTOR OK";
    case ANGLE_CTRL_ERROR_UART_INIT: return "UART INIT";
    case ANGLE_CTRL_ERROR_NO_MOTOR: return "NO MOTOR";
    case ANGLE_CTRL_ERROR_NOT_READY: return "MOTOR NOT READY";
    case ANGLE_CTRL_ERROR_PROTECTED: return "MOTOR PROTECTED";
    case ANGLE_CTRL_ERROR_HOME_TX: return "HOME UART TX";
    case ANGLE_CTRL_ERROR_HOME_REJECTED: return "HOME CMD ERROR";
    case ANGLE_CTRL_ERROR_HOME_FAILED: return "HOME FAILED";
    case ANGLE_CTRL_ERROR_HOME_TIMEOUT: return "HOME TIMEOUT";
    case ANGLE_CTRL_ERROR_ZERO_SYNC: return "ZERO SYNC";
    case ANGLE_CTRL_ERROR_ENABLE: return "ENABLE FAILED";
    case ANGLE_CTRL_ERROR_CHECK_LEFT: return "CHECK LEFT";
    case ANGLE_CTRL_ERROR_CHECK_RIGHT: return "CHECK RIGHT";
    case ANGLE_CTRL_ERROR_CHECK_HOME: return "CHECK HOME";
    case ANGLE_CTRL_ERROR_CHECK_ZERO: return "CHECK ZERO";
    case ANGLE_CTRL_ERROR_ANGLE_RX: return "ANGLE RX LOST";
    case ANGLE_CTRL_ERROR_UART_TX: return "MOTOR UART TX";
    case ANGLE_CTRL_ERROR_STOPPED: return "RESTART MOTOR";
    default: return "MOTOR ERROR";
    }
}

void angle_ctrl_stop(void)
{
    if (!s_ready) return;
    motor_safe_release();
    s_error = ANGLE_CTRL_ERROR_STOPPED;
    s_ready = false;
}
