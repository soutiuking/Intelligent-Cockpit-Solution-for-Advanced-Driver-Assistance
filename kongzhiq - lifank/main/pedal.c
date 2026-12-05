/**
 * @file    pedal.c
 * @brief   踏板 ADC 采样、滤波、换挡去抖与虚拟车速积分。
 *
 * 数据来源：GPIO5/GPIO6 的 12 位 ADC 原始值和 GPIO38 低有效换挡按键。
 * 数据流向：原始值归一化 -> 一阶低通 -> 死区/非线性映射 -> 按固定周期积分为车速；
 * 最终 PedalState_t 快照供显示、驾驶员接管检测和 ESP-NOW 下发使用。
 * 本模块不直接驱动真实油门/制动器，它生成的是演示系统统一使用的车辆状态模型。
 */

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#include "pedal.h"

#include "driver/gpio.h"
#include "esp_adc/adc_oneshot.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define PEDAL_ADC_MAX_VALUE  4095.0f
#define PEDAL_SPEED_ZERO_EPS   0.01f

typedef struct {
    float throttle;
    float brake;
} pedal_input_t;

typedef struct {
    bool stable_pressed;
    bool last_sample_pressed;
    uint32_t last_change_ms;
} pedal_button_t;

/** ADC1 驱动句柄，由 Pedal_Init() 创建，后续采样函数只读。 */
static adc_oneshot_unit_handle_t s_adc_handle = NULL;
/** 最新完整踏板状态；控制任务写，显示/通信任务通过快照读取。 */
static PedalState_t s_pedal = {0};
/** 换挡按键去抖历史，仅在 Pedal_Update() 所在控制上下文中更新。 */
static pedal_button_t s_shift_button = {0};
/** 保护 s_pedal 的短临界区；使用自旋锁是因为只复制小结构且不能阻塞实时循环。 */
static portMUX_TYPE s_pedal_lock = portMUX_INITIALIZER_UNLOCKED;

static float clamp_float(float value, float min_value, float max_value)
{
    if (value < min_value) return min_value;
    if (value > max_value) return max_value;
    return value;
}

static float read_adc_normalized(adc_channel_t channel)
{
    int raw = 0;
    if (adc_oneshot_read(s_adc_handle, channel, &raw) != ESP_OK) {
        return 0.0f;
    }

    /* raw 来自 ADC 驱动，归一化后送入滤波器。再次限幅可吸收硬件/驱动异常边界值。 */
    return clamp_float((float)raw / PEDAL_ADC_MAX_VALUE, 0.0f, 1.0f);
}

static float alpha_filter(float new_val, float old_filtered, float alpha)
{
    return alpha * new_val + (1.0f - alpha) * old_filtered;
}

static float apply_deadzone(float value, float deadzone)
{
    if (value <= deadzone) return 0.0f;
    return clamp_float((value - deadzone) / (1.0f - deadzone), 0.0f, 1.0f);
}

static float approach_float(float current, float target, float max_step)
{
    if (current < target) {
        current += max_step;
        return current > target ? target : current;
    }
    if (current > target) {
        current -= max_step;
        return current < target ? target : current;
    }
    return current;
}

static float pedal_map_pow2(float depth)
{
    return depth * depth;
}

static float pedal_map_throttle(float depth)
{
    float quadratic = pedal_map_pow2(depth);
    return (SPEED_THROTTLE_LINEAR * depth) + (SPEED_THROTTLE_CURVE * quadratic);
}

static bool pedal_shift_button_read_pressed(void)
{
    return gpio_get_level((gpio_num_t)PEDAL_GEAR_BUTTON_GPIO) == 0;
}

static bool pedal_shift_allowed(const PedalState_t *state)
{
    return fabsf(state->current_speed) <= PEDAL_SHIFT_MAX_SPEED &&
           state->brake_filtered >= PEDAL_SHIFT_MIN_BRAKE;
}

static void pedal_cycle_gear(PedalState_t *state)
{
    switch (state->gear) {
    case PEDAL_GEAR_DRIVE:
        state->gear = PEDAL_GEAR_NEUTRAL;
        break;

    case PEDAL_GEAR_NEUTRAL:
        state->gear = PEDAL_GEAR_REVERSE;
        break;

    case PEDAL_GEAR_REVERSE:
    default:
        state->gear = PEDAL_GEAR_DRIVE;
        break;
    }
}

static void pedal_update_shift_button(PedalState_t *state)
{
    bool sample_pressed = pedal_shift_button_read_pressed();
    uint32_t now = xTaskGetTickCount() * portTICK_PERIOD_MS;

    if (sample_pressed != s_shift_button.last_sample_pressed) {
        s_shift_button.last_sample_pressed = sample_pressed;
        s_shift_button.last_change_ms = now;
        return;
    }

    if ((now - s_shift_button.last_change_ms) < PEDAL_SHIFT_DEBOUNCE_MS) {
        return;
    }

    if (sample_pressed == s_shift_button.stable_pressed) {
        return;
    }

    s_shift_button.stable_pressed = sample_pressed;
    if (s_shift_button.stable_pressed && pedal_shift_allowed(state)) {
        pedal_cycle_gear(state);
        state->current_speed = 0.0f;
    }
}

static pedal_input_t pedal_read_inputs(void)
{
    pedal_input_t input = {
        .throttle = read_adc_normalized(ADC_CHANNEL_4),
        .brake = read_adc_normalized(ADC_CHANNEL_5),
    };

    return input;
}

static void pedal_update_raw(PedalState_t *state, pedal_input_t input)
{
    state->throttle_raw = input.throttle;
    state->brake_raw = input.brake;
}

static void pedal_update_filter(PedalState_t *state)
{
    state->throttle_filtered = alpha_filter(state->throttle_raw,
                                            state->throttle_filtered,
                                            PEDAL_ALPHA);
    state->brake_filtered = alpha_filter(state->brake_raw,
                                         state->brake_filtered,
                                         PEDAL_ALPHA);
}

static void pedal_update_speed(PedalState_t *state, float dt)
{
    /* filtered 值来自本周期低通结果；死区消除踏板零位噪声，之后按挡位生成目标方向。
       刹车优先于油门，N 挡只允许滑行衰减，符合安全控制中的制动优先原则。 */
    float throttle = apply_deadzone(state->throttle_filtered, PEDAL_DEADZONE);
    float brake = apply_deadzone(state->brake_filtered, PEDAL_DEADZONE);
    float speed_limit = (state->gear == PEDAL_GEAR_REVERSE) ? SPEED_REVERSE_MAX : SPEED_MAX;
    float direction = (state->gear == PEDAL_GEAR_REVERSE) ? -1.0f : 1.0f;

    if (brake > 0.0f) {
        float decel_ratio = SPEED_BRAKE_MIN_RATIO +
                            ((1.0f - SPEED_BRAKE_MIN_RATIO) * pedal_map_pow2(brake));
        state->current_speed = approach_float(state->current_speed, 0.0f,
                                               SPEED_DECEL_RATE * decel_ratio * dt);
    } else if (state->gear == PEDAL_GEAR_NEUTRAL) {
        float coast_decel = SPEED_COAST_DECEL + (fabsf(state->current_speed) * SPEED_DRAG_FACTOR);
        state->current_speed = approach_float(state->current_speed, 0.0f,
                                               coast_decel * dt);
    } else {
        float throttle_ratio = pedal_map_throttle(throttle);
        if (throttle_ratio > 0.0f) {
            float target_speed = direction * speed_limit * throttle_ratio;
            float accel_ratio = SPEED_ACCEL_MIN_RATIO +
                                ((1.0f - SPEED_ACCEL_MIN_RATIO) * throttle_ratio);
            state->current_speed = approach_float(state->current_speed,
                                                   target_speed,
                                                   SPEED_ACCEL_RATE * accel_ratio * dt);
        } else {
            float coast_decel = SPEED_COAST_DECEL + (fabsf(state->current_speed) * SPEED_DRAG_FACTOR);
            state->current_speed = approach_float(state->current_speed, 0.0f,
                                                   coast_decel * dt);
        }
    }

    if (fabsf(state->current_speed) < PEDAL_SPEED_ZERO_EPS) {
        state->current_speed = 0.0f;
    }

    state->current_speed = clamp_float(state->current_speed, -SPEED_REVERSE_MAX, speed_limit);
}

static void pedal_reset_state(void)
{
    s_pedal.throttle_raw = 0.0f;
    s_pedal.brake_raw = 0.0f;
    s_pedal.throttle_filtered = 0.0f;
    s_pedal.brake_filtered = 0.0f;
    s_pedal.current_speed = 0.0f;
    s_pedal.gear = PEDAL_GEAR_NEUTRAL;
    s_shift_button.stable_pressed = false;
    s_shift_button.last_sample_pressed = false;
    s_shift_button.last_change_ms = 0;
}

bool Pedal_Init(void)
{
    adc_oneshot_unit_init_cfg_t unit_cfg = {
        .unit_id = ADC_UNIT_1,
    };
    if (adc_oneshot_new_unit(&unit_cfg, &s_adc_handle) != ESP_OK) {
        return false;
    }

    adc_oneshot_chan_cfg_t chan_cfg = {
        .atten = ADC_ATTEN_DB_11,
        .bitwidth = ADC_BITWIDTH_12,
    };
    if (adc_oneshot_config_channel(s_adc_handle, ADC_CHANNEL_4, &chan_cfg) != ESP_OK ||
        adc_oneshot_config_channel(s_adc_handle, ADC_CHANNEL_5, &chan_cfg) != ESP_OK) {
        return false;
    }

    gpio_config_t shift_cfg = {
        .pin_bit_mask = (1ULL << PEDAL_GEAR_BUTTON_GPIO),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    if (gpio_config(&shift_cfg) != ESP_OK) {
        return false;
    }

    pedal_reset_state();
    return true;
}

void Pedal_Update(void)
{
    const float dt = (float)SPEED_CTRL_PERIOD_MS / 1000.0f;
    PedalState_t next;

    /* 先把共享状态复制到栈上 next，所有 ADC/浮点运算均在锁外完成；最后一次性发布。
       这样既保证读者拿到字段一致的快照，又把关中断时间限制在结构体复制范围内。 */
    portENTER_CRITICAL(&s_pedal_lock);
    next = s_pedal;
    portEXIT_CRITICAL(&s_pedal_lock);

    pedal_input_t input = pedal_read_inputs();
    pedal_update_raw(&next, input);
    pedal_update_filter(&next);
    pedal_update_shift_button(&next);
    pedal_update_speed(&next, dt);

    portENTER_CRITICAL(&s_pedal_lock);
    s_pedal = next;
    portEXIT_CRITICAL(&s_pedal_lock);
}

PedalState_t Pedal_GetSnapshot(void)
{
    PedalState_t snapshot;
    portENTER_CRITICAL(&s_pedal_lock);
    snapshot = s_pedal;
    portEXIT_CRITICAL(&s_pedal_lock);
    return snapshot;
}

void Pedal_ResetSpeed(void)
{
    portENTER_CRITICAL(&s_pedal_lock);
    s_pedal.current_speed = 0.0f;
    portEXIT_CRITICAL(&s_pedal_lock);
}

void Pedal_AdoptDriveState(float signed_speed_kmh, PedalGear_t gear)
{
    float minimum = (gear == PEDAL_GEAR_REVERSE) ? -SPEED_REVERSE_MAX : 0.0f;
    float maximum = (gear == PEDAL_GEAR_DRIVE) ? SPEED_MAX : 0.0f;

    portENTER_CRITICAL(&s_pedal_lock);
    s_pedal.current_speed = clamp_float(signed_speed_kmh, minimum, maximum);
    s_pedal.gear = gear;
    portEXIT_CRITICAL(&s_pedal_lock);
}

const char *Pedal_GetGearText(void)
{
    switch (Pedal_GetSnapshot().gear) {
    case PEDAL_GEAR_DRIVE:
        return "D";

    case PEDAL_GEAR_NEUTRAL:
        return "N";

    case PEDAL_GEAR_REVERSE:
        return "R";

    default:
        return "?";
    }
}
