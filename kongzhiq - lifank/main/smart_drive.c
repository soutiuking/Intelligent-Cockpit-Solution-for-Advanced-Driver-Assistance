/**
 * @file    smart_drive.c
 * @brief   辅助驾驶控制权状态机、安全校验、本地按键与协议应答。
 *
 * @details
 * 输入来源有三类：ESP8266 UART 控制帧、本地请求/确认/急停 GPIO，以及电机角度和
 * 踏板反馈。状态机在通信任务中校验控制权、序号、超时和安全边界，再把有效目标
 * 送往电机服务与速度/显示模块；执行结果通过 UART ACK、车辆状态帧和 OLED 返回。
 *
 * 本文件刻意把“收到命令”与“允许执行”分开。远端数据通过 CRC 只代表传输正确，
 * 仍须经过本地确认、链路新鲜度、挡位/范围及驾驶员接管检测，避免通信正常但系统
 * 状态不安全时直接驱动执行器。
 */

#include "smart_drive.h"

#include <math.h>
#include <string.h>

#include "driver/gpio.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "Config/system_config.h"
#include "X_V2.h"
#include "app_common.h"
#include "display_mgr.h"
#include "drive_data.h"
#include "esp8266_uart.h"
#include "espnow_controller.h"
#include "pedal.h"
#include "smart_drive_torque.h"
#include "motor_service.h"
#include "vehicle_protocol.h"

#define SMART_REQUEST_GPIO              36
#define SMART_CONFIRM_GPIO              37
#define SMART_ESTOP_GPIO                PANEL_ESTOP_BUTTON_GPIO
#define SMART_BUTTON_DEBOUNCE_MS        40U
#define SMART_LED_BLINK_MS             250U
#define SMART_COMM_TASK_STACK         6144U
#define SMART_COMM_TASK_PRIORITY         6U
/* Must be at least one tick with the current CONFIG_FREERTOS_HZ=100. */
#define SMART_UART_POLL_MS              10U
#define SMART_CONTROL_LOOP_MS            10U
#define SMART_ANGLE_READ_TIMEOUT_MS      500U
#define SMART_ANGLE_FEEDBACK_LOSS_MS    2000U
#define SMART_STATUS_PERIOD_MS           25U
#define SMART_HEARTBEAT_PERIOD_MS       500U
#define SMART_LINK_TIMEOUT_MS          1500U
#define SMART_ORIGIN_CONFIRM_TIMEOUT_MS 10000U
#define SMART_ORIGIN_MAX_SPEED_KMH        0.1f
#define SMART_RANGE_SET_CENTER_MAX_DEG    10.0f
#define SMART_TAKEOVER_TIMEOUT_MS       500U
#define SMART_ASSIST_TIMEOUT_MS       30000U
#define SMART_CONTROL_TIMEOUT_MS        250U
#define SMART_ARMED_TIMEOUT_MS         5000U
#define SMART_READY_REPEAT_MS           100U
#define SMART_OVERRIDE_DEBOUNCE_MS      100U
#define SMART_OVERRIDE_RECOVERY_MS      200U
#define SMART_OVERRIDE_ANGLE_DEG          9.0f
#define SMART_OVERRIDE_AWAY_STEP_DEG       0.8f
#define SMART_OVERRIDE_THROTTLE_RATIO     0.50f
#define SMART_OVERRIDE_BRAKE_RATIO        0.50f
#define SMART_OVERRIDE_FLAG_ANGLE         0x01U
#define SMART_OVERRIDE_FLAG_THROTTLE      0x02U
#define SMART_OVERRIDE_FLAG_BRAKE         0x04U
#define SMART_DRIVER_TRANSITION_EPS_DEG   0.5f
#define SMART_DEFAULT_STEER_SPEED_X100 9000U
#define SMART_FAULT_NONE                   0U
#define SMART_REASON_DRIVER_REQUEST        1U
#define SMART_RELEASE_ARMED_TIMEOUT    0x0201U
#define SMART_RELEASE_CONTROL_TIMEOUT  0x0202U
#define SMART_RELEASE_ANGLE_FEEDBACK   0x0301U
#define SMART_SAFE_ACTION_HOLD_THEN_STOP   1U

typedef enum {
    SMART_STATE_MANUAL = 0,
    SMART_STATE_WAIT_TAKEOVER,
    SMART_STATE_WAIT_ASSIST,
    SMART_STATE_CONTROL_ARMED,
    SMART_STATE_CONTROL,
    SMART_STATE_DRIVER_TRANSITION,
    SMART_STATE_CONTROL_TIMEOUT,
    SMART_STATE_ESTOP,
    SMART_STATE_WAIT_ESTOP_RECOVERY,
} smart_state_t;

typedef enum {
    SMART_PENDING_NONE = 0,
    SMART_PENDING_TAKEOVER,
    SMART_PENDING_ASSIST,
} smart_pending_kind_t;

typedef struct {
    uint8_t mode;                  /**< 来源：CONTROL 载荷；限定为协议控制模式。 */
    uint8_t gear;                  /**< 来源：远端挡位；与 speed_kmh 合成带符号车速。 */
    uint8_t flags;                 /**< 来源：远端控制位；决定哪些执行字段有效。 */
    uint8_t speed_kmh;             /**< 来源：远端目标车速；去向：踏板速度模型/状态帧。 */
    int8_t ackermann_deg;          /**< 来源：远端前轮角；经几何映射后送往转向电机。 */
    uint16_t max_steer_speed_x100; /**< 来源：远端限速；单位 0.01 r/min，限制转向变化。 */
    uint8_t torque_percent;        /**< 来源：远端；去向：电机电流上限换算。 */
    uint8_t transition;            /**< 来源：远端；定义目标切换策略。 */
    uint16_t speed_ramp_ms;        /**< 车速软切换时间，抑制接管瞬间阶跃。 */
    uint16_t angle_ramp_ms;        /**< 转角软切换时间，抑制方向盘突跳。 */
    uint16_t hold_ms;              /**< 通信丢失后的保持窗口，随后进入安全停止。 */
    uint16_t session;              /**< 接管会话号，阻止上一会话命令跨会话生效。 */
    uint16_t timestamp;            /**< 对端采样时间低 16 位，保留作诊断。 */
    uint16_t frame_seq;            /**< 外层协议序号，用于拒绝重复/倒序控制帧。 */
} smart_command_t;

typedef struct {
    bool stable_pressed;
    bool last_sample_pressed;
    uint32_t changed_ms;
} smart_button_t;

typedef struct {
    bool sample_valid;             /**< 是否已有上一角度样本，避免首帧计算虚假跳变量。 */
    bool angle_latched;            /**< 转向接管已确认后锁存，防止阈值附近反复触发。 */
    bool pedal_baseline_valid;     /**< 接管瞬间踏板基线是否已采集。 */
    float previous_actual;         /**< 上一周期电机实角，来源：编码器反馈。 */
    float previous_error;          /**< 上一周期目标误差，用于识别驾驶员反向施力趋势。 */
    float previous_target;         /**< 上一远端目标；目标变化时重置稳定计时。 */
    float throttle_baseline;       /**< 接管时油门深度；当前值偏离过大视为人工介入。 */
    float brake_baseline;          /**< 接管时刹车深度；当前值偏离过大视为人工介入。 */
    uint32_t target_stable_since_ms; /**< 目标保持时刻，用于去抖接管判断。 */
} override_detector_t;

typedef struct {
    bool initialized;
    float applied_speed;
    float applied_ackermann;
    float speed_start;
    float speed_target;
    float angle_start;
    float angle_target;
    uint32_t speed_started_ms;
    uint32_t angle_started_ms;
    uint32_t last_update_ms;
    uint16_t speed_duration_ms;
    uint16_t angle_duration_ms;
    uint16_t max_steer_speed_x100;
    uint8_t target_gear;
} control_ramp_t;

typedef struct {
    bool active;
    uint32_t started_ms;
    float initial_output_ackermann;
    float initial_wheel_ackermann;
    float output_ackermann;
    uint16_t max_steer_speed_x100;
} driver_transition_t;

typedef struct {
    portMUX_TYPE lock;             /**< 保护通信任务与人驾任务共享的整个上下文。 */
    smart_state_t state;           /**< 当前控制权阶段；决定哪些协议事件可被接受。 */
    smart_pending_kind_t pending_kind; /**< 正等待本地确认的请求类型。 */
    bool initialized;
    bool link_online;
    bool local_confirmed;
    bool remote_confirmed;
    bool executor_ready;
    bool command_valid;
    bool command_pending;
    bool origin_set_pending;
    bool origin_set_confirmed;
    bool origin_set_processing;
    bool origin_set_inhibited;
    bool manual_transition_requested;
    bool manual_ack_pending;
    bool have_control_seq;
    uint16_t tx_seq;               /**< 本机 UART 发帧序号，由 next_tx_seq() 单调递增。 */
    uint16_t status_seq;           /**< 车辆状态帧序号，供对端判断状态是否更新。 */
    uint16_t session_seq;          /**< 每次取得控制权更新，隔离不同接管会话。 */
    uint16_t pending_request_seq;
    uint16_t last_control_seq;
    uint16_t override_event_seq;
    uint16_t origin_set_request_seq;
    uint32_t pending_since_ms;
    uint32_t pending_timeout_ms;
    uint32_t last_control_ms;      /**< 最近合法 CONTROL 到达时间，用于控制看门狗。 */
    uint32_t last_link_rx_ms;      /**< 最近任意合法对端帧时间，用于链路在线判定。 */
    uint32_t origin_set_requested_ms;
    uint32_t armed_since_ms;
    uint32_t last_ready_ms;
    uint32_t timeout_started_ms;
    uint32_t timeout_hold_ms;
    float actual_motor_angle;      /**< 来源：电机编码器；去向：闭环控制与状态上报。 */
    float actual_ackermann;        /**< 由电机角映射所得；去向：显示和 UART 状态帧。 */
    float display_speed;           /**< 当前执行车速快照；去向：显示和远端监控。 */
    uint8_t display_gear;          /**< 当前执行挡位快照；去向：显示和远端监控。 */
    uint8_t last_ack_result;
    smart_command_t command;
} smart_context_t;

static smart_context_t s_smart = {
    .lock = portMUX_INITIALIZER_UNLOCKED,
    .state = SMART_STATE_MANUAL,
    .display_gear = VP_GEAR_NEUTRAL,
};

/** UART 发送互斥锁：多个应答路径共用同一串口，整帧发送期间禁止字节交叉。 */
static SemaphoreHandle_t s_tx_mutex = NULL;
/** 三个 GPIO 的去抖状态仅由通信任务更新，稳定按下沿再送入状态机。 */
static smart_button_t s_request_button = {0};
static smart_button_t s_confirm_button = {0};
static smart_button_t s_estop_button = {0};

static void enter_emergency_stop(void);
static void handle_emergency_stop_frame(const vp_frame_t *frame);

static uint32_t smart_now_ms(void)
{
    return xTaskGetTickCount() * portTICK_PERIOD_MS;
}

static uint32_t smart_elapsed_ms(uint32_t now, uint32_t since)
{
    int32_t elapsed = (int32_t)(now - since);
    return (elapsed < 0) ? 0U : (uint32_t)elapsed;
}

static float clamp_float(float value, float minimum, float maximum)
{
    if (value < minimum) return minimum;
    if (value > maximum) return maximum;
    return value;
}

static uint8_t clamp_u8_from_float(float value)
{
    value = clamp_float(value, 0.0f, 255.0f);
    return (uint8_t)(value + 0.5f);
}

/* The ESP8266/software steering coordinate is opposite to the controller's
   local coordinate. Keep the conversion at outgoing protocol boundaries. */
static float transmit_steering_angle(float controller_angle)
{
    return -controller_angle;
}

static int8_t clamp_i8_angle(float value)
{
    value = clamp_float(value, -45.0f, 45.0f);
    return (int8_t)lroundf(value);
}

static float command_signed_speed(const smart_command_t *command)
{
    /* 协议在线上传输“挡位 + 无符号速度”，内部统一改为带符号 km/h，便于踏板、
       显示和 ESP-NOW 共用同一物理量；N 挡强制为零，不能遗留 D/R 挡旧速度。 */
    if (command->gear == VP_GEAR_REVERSE) {
        return -(float)command->speed_kmh;
    }
    if (command->gear == VP_GEAR_DRIVE) {
        return (float)command->speed_kmh;
    }
    return 0.0f;
}

static const char *gear_text(uint8_t gear)
{
    switch (gear) {
    case VP_GEAR_DRIVE: return "D";
    case VP_GEAR_REVERSE: return "R";
    case VP_GEAR_NEUTRAL: return "N";
    default: return "?";
    }
}

static uint16_t next_tx_seq(void)
{
    uint16_t seq;
    portENTER_CRITICAL(&s_smart.lock);
    seq = ++s_smart.tx_seq;
    portEXIT_CRITICAL(&s_smart.lock);
    return seq;
}

static bool send_frame_with_seq(uint8_t type,
                                const uint8_t *payload,
                                uint16_t payload_len,
                                uint16_t *out_seq)
{
    /* payload 来自各业务应答函数，Vp_BuildFrame() 加入地址/序号/CRC 后形成 frame；
       frame 随后经专用 UART 到 ESP8266。数组放在栈上可避免共享发送缓存被并发覆盖。 */
    uint8_t frame[VP_MAX_FRAME_LEN];
    uint16_t seq = next_tx_seq();
    size_t frame_len = Vp_BuildFrame(type,
                                    VP_NODE_ESP32S3,
                                    VP_NODE_ESP8266,
                                    seq,
                                    payload,
                                    payload_len,
                                    frame);
    if (frame_len == 0U || s_tx_mutex == NULL) {
        return false;
    }

    bool sent = false;
    if (xSemaphoreTake(s_tx_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
        sent = Esp8266Uart_Write(frame, frame_len);
        xSemaphoreGive(s_tx_mutex);
    }
    if (sent && out_seq != NULL) {
        *out_seq = seq;
    }
    return sent;
}

static bool send_frame(uint8_t type, const uint8_t *payload, uint16_t payload_len)
{
    return send_frame_with_seq(type, payload, payload_len, NULL);
}

static PedalGear_t protocol_gear_to_manual(uint8_t gear)
{
    switch (gear) {
    case VP_GEAR_DRIVE: return PEDAL_GEAR_DRIVE;
    case VP_GEAR_REVERSE: return PEDAL_GEAR_REVERSE;
    case VP_GEAR_NEUTRAL:
    default: return PEDAL_GEAR_NEUTRAL;
    }
}

static float ramp_value(float start, float target, uint32_t elapsed_ms, uint16_t duration_ms)
{
    if (duration_ms == 0U || elapsed_ms >= duration_ms) {
        return target;
    }
    float ratio = (float)elapsed_ms / (float)duration_ms;
    return start + ((target - start) * ratio);
}

static float rate_limit(float current, float target, float maximum_step)
{
    if (maximum_step <= 0.0f) return current;
    float difference = target - current;
    if (difference > maximum_step) return current + maximum_step;
    if (difference < -maximum_step) return current - maximum_step;
    return target;
}

static uint8_t gear_for_signed_speed(float signed_speed, uint8_t target_gear)
{
    if (signed_speed > 0.05f) return VP_GEAR_DRIVE;
    if (signed_speed < -0.05f) return VP_GEAR_REVERSE;
    return (target_gear == VP_GEAR_NEUTRAL) ? VP_GEAR_NEUTRAL : target_gear;
}

static void control_ramp_advance(control_ramp_t *ramp, uint32_t now)
{
    if (!ramp->initialized) return;

    ramp->applied_speed = ramp_value(ramp->speed_start,
                                     ramp->speed_target,
                                     smart_elapsed_ms(now, ramp->speed_started_ms),
                                     ramp->speed_duration_ms);
    float desired_angle = ramp_value(ramp->angle_start,
                                     ramp->angle_target,
                                     smart_elapsed_ms(now, ramp->angle_started_ms),
                                     ramp->angle_duration_ms);
    uint32_t elapsed = smart_elapsed_ms(now, ramp->last_update_ms);
    float max_angle_step = ((float)ramp->max_steer_speed_x100 / 100.0f) *
                           ((float)elapsed / 1000.0f);
    ramp->applied_ackermann = rate_limit(ramp->applied_ackermann,
                                         desired_angle,
                                         max_angle_step);
    ramp->last_update_ms = now;
}

static void control_ramp_set_target(control_ramp_t *ramp,
                                    const smart_command_t *command,
                                    float initial_speed,
                                    float initial_ackermann,
                                    uint32_t now)
{
    bool first_target = !ramp->initialized;
    if (first_target) {
        ramp->initialized = true;
        ramp->applied_speed = initial_speed;
        ramp->applied_ackermann = initial_ackermann;
        ramp->last_update_ms = now;
    } else {
        control_ramp_advance(ramp, now);
    }

    float target_speed = command_signed_speed(command);
    float target_angle = (float)command->ackermann_deg;
    if (first_target || target_speed != ramp->speed_target || command->gear != ramp->target_gear) {
        ramp->speed_start = ramp->applied_speed;
        ramp->speed_target = target_speed;
        ramp->speed_started_ms = now;
        ramp->speed_duration_ms = command->speed_ramp_ms;
        ramp->target_gear = command->gear;
    }
    if (first_target || target_angle != ramp->angle_target ||
        command->max_steer_speed_x100 != ramp->max_steer_speed_x100) {
        ramp->angle_start = ramp->applied_ackermann;
        ramp->angle_target = target_angle;
        ramp->angle_started_ms = now;
        ramp->angle_duration_ms = command->angle_ramp_ms;
        ramp->max_steer_speed_x100 = command->max_steer_speed_x100;
    }
}

static void send_origin_set_result(uint16_t request_seq, uint8_t result)
{
    uint8_t payload[3] = {0};
    Vp_WriteU16Le(payload, request_seq);
    payload[2] = result;
    (void)send_frame(VP_TYPE_ORIGIN_SET_RSP, payload, sizeof(payload));
}

static void send_steering_range_result(uint16_t request_seq, uint8_t result)
{
    uint16_t total_degrees = SteeringRange_GetTotalDegrees();
    uint8_t payload[6] = {0};
    Vp_WriteU16Le(payload, request_seq);
    payload[2] = result;
    payload[3] = (total_degrees == STEERING_RANGE_DEMO_DEG)
                     ? VP_STEERING_RANGE_DEMO
                     : VP_STEERING_RANGE_NORMAL;
    Vp_WriteU16Le(&payload[4], total_degrees);
    (void)send_frame(VP_TYPE_STEERING_RANGE_RSP, payload, sizeof(payload));
}

static uint8_t manual_gear_to_protocol(PedalGear_t gear)
{
    switch (gear) {
    case PEDAL_GEAR_DRIVE: return VP_GEAR_DRIVE;
    case PEDAL_GEAR_REVERSE: return VP_GEAR_REVERSE;
    case PEDAL_GEAR_NEUTRAL:
    default: return VP_GEAR_NEUTRAL;
    }
}

static void refresh_manual_snapshot(void)
{
    smart_state_t state;
    portENTER_CRITICAL(&s_smart.lock);
    state = s_smart.state;
    portEXIT_CRITICAL(&s_smart.lock);
    if (state == SMART_STATE_CONTROL_ARMED || state == SMART_STATE_CONTROL ||
        state == SMART_STATE_DRIVER_TRANSITION || state == SMART_STATE_CONTROL_TIMEOUT ||
        state == SMART_STATE_ESTOP || state == SMART_STATE_WAIT_ESTOP_RECOVERY) {
        return;
    }

    float data[DRIVE_DATA_COUNT];
    DriveData_Get(data);
    PedalState_t pedal = Pedal_GetSnapshot();
    uint8_t gear = manual_gear_to_protocol(pedal.gear);
    float motor_angle = AngleState_Get();
    portENTER_CRITICAL(&s_smart.lock);
    s_smart.display_speed = data[DRIVE_DATA_SPEED];
    s_smart.display_gear = gear;
    s_smart.actual_motor_angle = motor_angle;
    s_smart.actual_ackermann = data[DRIVE_DATA_ACKERMANN];
    portEXIT_CRITICAL(&s_smart.lock);
}

static void snapshot_actual(float *speed, uint8_t *gear, float *ackermann)
{
    refresh_manual_snapshot();
    portENTER_CRITICAL(&s_smart.lock);
    *speed = s_smart.display_speed;
    *gear = s_smart.display_gear;
    *ackermann = s_smart.actual_ackermann;
    portEXIT_CRITICAL(&s_smart.lock);
}

static void send_link_hello_ack(void)
{
    uint8_t payload[7] = {0};
    smart_state_t state;
    portENTER_CRITICAL(&s_smart.lock);
    state = s_smart.state;
    portEXIT_CRITICAL(&s_smart.lock);

    payload[0] = 0x01U;
    payload[1] = (state == SMART_STATE_CONTROL_ARMED || state == SMART_STATE_CONTROL) ? VP_RUN_ASSIST :
                 ((state == SMART_STATE_ESTOP || state == SMART_STATE_WAIT_ESTOP_RECOVERY)
                      ? VP_RUN_ESTOP : VP_RUN_MANUAL);
    payload[2] = (state == SMART_STATE_CONTROL_ARMED || state == SMART_STATE_CONTROL) ? VP_OWNER_ESP8266 : VP_OWNER_ESP32S3;
    Vp_WriteU16Le(&payload[3], SMART_FAULT_NONE);
    Vp_WriteU16Le(&payload[5], s_smart.status_seq);
    (void)send_frame(VP_TYPE_LINK_HELLO_ACK, payload, sizeof(payload));
}

static void send_takeover_rsp(uint8_t result)
{
    float speed;
    float ackermann;
    uint8_t gear;
    snapshot_actual(&speed, &gear, &ackermann);
    (void)gear;

    uint8_t payload[9] = {0};
    payload[0] = result;
    payload[1] = (result == VP_TAKEOVER_ALLOW_NOW) ? VP_OWNER_ESP8266 : VP_OWNER_ESP32S3;
    payload[2] = VP_MODE_ASSIST;
    payload[3] = clamp_u8_from_float(fabsf(speed));
    payload[4] = (uint8_t)clamp_i8_angle(transmit_steering_angle(ackermann));
    Vp_WriteU16Le(&payload[5], 0U);
    Vp_WriteU16Le(&payload[7], 0U);
    (void)send_frame(VP_TYPE_TAKEOVER_RSP, payload, sizeof(payload));
}

static void send_assist_request(void)
{
    float speed;
    float ackermann;
    uint8_t gear;
    snapshot_actual(&speed, &gear, &ackermann);

    uint8_t payload[11] = {0};
    payload[0] = 0x01U;
    payload[1] = 0x00U;
    Vp_WriteU16Le(&payload[2], SMART_REASON_DRIVER_REQUEST);
    payload[4] = clamp_u8_from_float(fabsf(speed));
    payload[5] = gear;
    payload[6] = (uint8_t)clamp_i8_angle(transmit_steering_angle(ackermann));
    payload[7] = clamp_u8_from_float(fabsf(speed));
    payload[8] = (uint8_t)clamp_i8_angle(transmit_steering_angle(ackermann));
    Vp_WriteU16Le(&payload[9], SMART_ASSIST_TIMEOUT_MS);

    uint16_t seq = 0U;
    if (send_frame_with_seq(VP_TYPE_ASSIST_REQ, payload, sizeof(payload), &seq)) {
        portENTER_CRITICAL(&s_smart.lock);
        s_smart.state = SMART_STATE_WAIT_ASSIST;
        s_smart.pending_kind = SMART_PENDING_ASSIST;
        s_smart.pending_request_seq = seq;
        s_smart.pending_since_ms = smart_now_ms();
        s_smart.pending_timeout_ms = SMART_ASSIST_TIMEOUT_MS;
        s_smart.local_confirmed = false;
        s_smart.remote_confirmed = false;
        portEXIT_CRITICAL(&s_smart.lock);
        DispMgr_SmartMessage("ASSIST REQUEST");
    }
}

static void send_control_ack(uint16_t control_seq, uint8_t result)
{
    float speed;
    float ackermann;
    uint8_t gear;
    uint16_t status_seq;
    uint16_t session;
    smart_state_t state;
    smart_command_t command;

    portENTER_CRITICAL(&s_smart.lock);
    speed = s_smart.display_speed;
    gear = s_smart.display_gear;
    ackermann = s_smart.actual_ackermann;
    status_seq = s_smart.status_seq;
    session = s_smart.session_seq;
    state = s_smart.state;
    command = s_smart.command;
    s_smart.last_ack_result = result;
    portEXIT_CRITICAL(&s_smart.lock);

    uint8_t payload[20] = {0};
    Vp_WriteU16Le(&payload[0], control_seq);
    payload[2] = result;
    payload[3] = (state == SMART_STATE_ESTOP || state == SMART_STATE_WAIT_ESTOP_RECOVERY)
                     ? VP_RUN_ESTOP :
                 ((state == SMART_STATE_CONTROL_ARMED || state == SMART_STATE_CONTROL || state == SMART_STATE_CONTROL_TIMEOUT)
                      ? VP_RUN_ASSIST : VP_RUN_MANUAL);
    payload[4] = clamp_u8_from_float(fabsf(speed));
    payload[5] = gear;
    payload[6] = (uint8_t)clamp_i8_angle(transmit_steering_angle(ackermann));
    payload[7] = command.speed_kmh;
    payload[8] = (uint8_t)command.ackermann_deg;
    Vp_WriteU16Le(&payload[9], SMART_CONTROL_LOOP_MS);
    Vp_WriteU16Le(&payload[11], SMART_FAULT_NONE);
    payload[13] = 0U;
    payload[14] = 0U;
    payload[15] = (result == VP_ACK_EXECUTED || result == VP_ACK_PARTIAL) ? 50U : 0U;
    Vp_WriteU16Le(&payload[16], status_seq);
    Vp_WriteU16Le(&payload[18], session);
    (void)send_frame(VP_TYPE_CONTROL_ACK, payload, sizeof(payload));
}

static void send_vehicle_status(void)
{
    smart_state_t state;
    float speed;
    float ackermann;
    float motor_angle;
    float target_motor_angle;
    uint8_t gear;
    uint16_t status_seq;
    uint32_t last_control_ms;
    bool command_valid;
    smart_command_t command;
    PedalState_t pedal = Pedal_GetSnapshot();

    refresh_manual_snapshot();
    portENTER_CRITICAL(&s_smart.lock);
    state = s_smart.state;
    speed = s_smart.display_speed;
    gear = s_smart.display_gear;
    ackermann = s_smart.actual_ackermann;
    motor_angle = s_smart.actual_motor_angle;
    command_valid = s_smart.command_valid;
    command = s_smart.command;
    status_seq = ++s_smart.status_seq;
    last_control_ms = s_smart.last_control_ms;
    portEXIT_CRITICAL(&s_smart.lock);

    bool assisted = state == SMART_STATE_CONTROL_ARMED ||
                    state == SMART_STATE_CONTROL ||
                    state == SMART_STATE_CONTROL_TIMEOUT;
    target_motor_angle = (assisted && command_valid)
                           ? SmartDriveTorque_TargetMotorAngle((float)command.ackermann_deg)
                           : motor_angle;
    float reported_ackermann = transmit_steering_angle(ackermann);
    float reported_motor_angle = transmit_steering_angle(motor_angle);

    uint8_t payload[30] = {0};
    if (state == SMART_STATE_ESTOP || state == SMART_STATE_WAIT_ESTOP_RECOVERY) payload[0] = VP_RUN_ESTOP;
    else if (state == SMART_STATE_CONTROL_ARMED || state == SMART_STATE_CONTROL || state == SMART_STATE_CONTROL_TIMEOUT) payload[0] = VP_RUN_ASSIST;
    else payload[0] = VP_RUN_MANUAL;
    payload[1] = (state == SMART_STATE_CONTROL_ARMED || state == SMART_STATE_CONTROL || state == SMART_STATE_CONTROL_TIMEOUT)
                   ? VP_OWNER_ESP8266 : VP_OWNER_ESP32S3;
    payload[2] = clamp_u8_from_float(fabsf(speed));
    payload[3] = gear;
    payload[4] = (uint8_t)clamp_i8_angle(reported_ackermann);
    /* V1's int16 degree*100 field cannot hold the raw +/-720 degree wheel range. */
    Vp_WriteI16Le(&payload[5], (int16_t)lroundf(reported_ackermann * 100.0f));
    Vp_WriteU16Le(&payload[7], 0U);
    Vp_WriteI16Le(&payload[9], (int16_t)lroundf(reported_ackermann * 100.0f));
    Vp_WriteU16Le(&payload[11], 0xFFFFU);
    Vp_WriteU16Le(&payload[13], SMART_FAULT_NONE);
    payload[15] = 0U;
    uint32_t age = (last_control_ms == 0U) ? 0xFFFFU : (smart_now_ms() - last_control_ms);
    Vp_WriteU16Le(&payload[16], (age > 0xFFFFU) ? 0xFFFFU : (uint16_t)age);
    Vp_WriteU16Le(&payload[18], status_seq);
    payload[20] = ControllerEspNow_IsConnected() ? 0x01U : 0x00U;
    payload[21] = clamp_u8_from_float(pedal.throttle_filtered * 100.0f);
    payload[22] = clamp_u8_from_float(pedal.brake_filtered * 100.0f);
    Vp_WriteI16Le(&payload[23], (int16_t)lroundf(clamp_float(reported_motor_angle, -720.0f, 720.0f) * 10.0f));
    Vp_WriteI16Le(&payload[25], (int16_t)lroundf(clamp_float(target_motor_angle, -720.0f, 720.0f) * 10.0f));
    uint16_t steering_range = SteeringRange_GetTotalDegrees();
    payload[27] = (steering_range == STEERING_RANGE_DEMO_DEG)
                      ? VP_STEERING_RANGE_DEMO
                      : VP_STEERING_RANGE_NORMAL;
    Vp_WriteU16Le(&payload[28], steering_range);
    (void)send_frame(VP_TYPE_VEHICLE_STATUS, payload, sizeof(payload));
}

static void send_heartbeat(uint8_t type)
{
    smart_state_t state;
    uint16_t last_control_seq;
    uint16_t status_seq;

    portENTER_CRITICAL(&s_smart.lock);
    state = s_smart.state;
    last_control_seq = s_smart.last_control_seq;
    status_seq = s_smart.status_seq;
    portEXIT_CRITICAL(&s_smart.lock);

    uint8_t payload[8] = {0};
    bool assisted = state == SMART_STATE_CONTROL_ARMED || state == SMART_STATE_CONTROL || state == SMART_STATE_CONTROL_TIMEOUT;
    payload[0] = assisted ? VP_RUN_ASSIST :
                 ((state == SMART_STATE_ESTOP || state == SMART_STATE_WAIT_ESTOP_RECOVERY)
                      ? VP_RUN_ESTOP : VP_RUN_MANUAL);
    payload[1] = assisted ? VP_OWNER_ESP8266 : VP_OWNER_ESP32S3;
    Vp_WriteU16Le(&payload[2], last_control_seq);
    Vp_WriteU16Le(&payload[4], status_seq);
    Vp_WriteU16Le(&payload[6], SMART_FAULT_NONE);
    (void)send_frame(type, payload, sizeof(payload));
}

static void send_release_timeout(uint16_t reason)
{
    float speed;
    float ackermann;
    uint8_t gear;
    snapshot_actual(&speed, &gear, &ackermann);

    uint8_t payload[10] = {0};
    payload[0] = 0x02U;
    Vp_WriteU16Le(&payload[1], reason);
    payload[3] = VP_OWNER_ESP8266;
    payload[4] = clamp_u8_from_float(fabsf(speed));
    payload[5] = gear;
    payload[6] = (uint8_t)clamp_i8_angle(transmit_steering_angle(ackermann));
    payload[7] = SMART_SAFE_ACTION_HOLD_THEN_STOP;
    Vp_WriteU16Le(&payload[8], 0U);
    (void)send_frame(VP_TYPE_RELEASE, payload, sizeof(payload));
}

static void send_driver_override(uint8_t reason_flags, int8_t angle_difference, uint8_t pedal_percent)
{
    uint16_t event_seq;
    portENTER_CRITICAL(&s_smart.lock);
    event_seq = ++s_smart.override_event_seq;
    portEXIT_CRITICAL(&s_smart.lock);

    uint8_t payload[10] = {0};
    bool angle_override = (reason_flags & SMART_OVERRIDE_FLAG_ANGLE) != 0U;
    bool pedal_override = (reason_flags & (SMART_OVERRIDE_FLAG_THROTTLE |
                                            SMART_OVERRIDE_FLAG_BRAKE)) != 0U;
    payload[0] = (angle_override && pedal_override) ? 0x03U :
                 (angle_override ? 0x01U : 0x02U);
    payload[1] = reason_flags;
    payload[2] = (uint8_t)angle_difference;
    payload[3] = pedal_percent;
    payload[4] = 50U;
    payload[5] = 100U;
    Vp_WriteU16Le(&payload[6], SMART_OVERRIDE_RECOVERY_MS);
    Vp_WriteU16Le(&payload[8], event_seq);
    (void)send_frame(VP_TYPE_DRIVER_OVERRIDE, payload, sizeof(payload));
}

static void send_control_ready(void)
{
    uint16_t session;
    portENTER_CRITICAL(&s_smart.lock);
    session = s_smart.session_seq;
    portEXIT_CRITICAL(&s_smart.lock);

    uint8_t payload[3] = {0};
    Vp_WriteU16Le(&payload[0], session);
    payload[2] = VP_MODE_ASSIST;
    (void)send_frame(VP_TYPE_CONTROL_READY, payload, sizeof(payload));
}

static void send_control_cancel(uint16_t reason)
{
    uint8_t payload[2] = {0};
    Vp_WriteU16Le(payload, reason);
    (void)send_frame(VP_TYPE_CONTROL_CANCEL, payload, sizeof(payload));
}

static bool pending_confirmations_complete(void)
{
    bool complete;
    portENTER_CRITICAL(&s_smart.lock);
    complete = s_smart.local_confirmed && s_smart.remote_confirmed;
    portEXIT_CRITICAL(&s_smart.lock);
    return complete;
}

static void enter_control_if_confirmed(void)
{
    if (!pending_confirmations_complete()) {
        return;
    }

    smart_pending_kind_t kind;
    portENTER_CRITICAL(&s_smart.lock);
    kind = s_smart.pending_kind;
    s_smart.state = SMART_STATE_CONTROL_ARMED;
    s_smart.pending_kind = SMART_PENDING_NONE;
    s_smart.session_seq++;
    s_smart.command_valid = false;
    s_smart.command_pending = false;
    s_smart.manual_transition_requested = false;
    s_smart.manual_ack_pending = false;
    s_smart.executor_ready = false;
    s_smart.have_control_seq = false;
    s_smart.last_control_ms = 0U;
    s_smart.armed_since_ms = smart_now_ms();
    s_smart.last_ready_ms = 0U;
    portEXIT_CRITICAL(&s_smart.lock);

    if (kind == SMART_PENDING_TAKEOVER) {
        send_takeover_rsp(VP_TAKEOVER_ALLOW_NOW);
    } else if (kind == SMART_PENDING_ASSIST) {
        /* Notify ESP8266 immediately; it cannot see the local GPIO37 event. */
        send_vehicle_status();
    }
    DispMgr_SmartMessage("ARMING MOTOR");
}

static bool button_pressed_edge(smart_button_t *button, gpio_num_t gpio, uint32_t now)
{
    bool sample = gpio_get_level(gpio) == 0;
    if (sample != button->last_sample_pressed) {
        button->last_sample_pressed = sample;
        button->changed_ms = now;
        return false;
    }
    if ((now - button->changed_ms) < SMART_BUTTON_DEBOUNCE_MS ||
        sample == button->stable_pressed) {
        return false;
    }
    button->stable_pressed = sample;
    return sample;
}

static void handle_request_button(void)
{
    bool can_request;
    portENTER_CRITICAL(&s_smart.lock);
    can_request = s_smart.link_online &&
                  s_smart.state == SMART_STATE_MANUAL &&
                  !s_smart.origin_set_pending &&
                  !s_smart.origin_set_processing;
    portEXIT_CRITICAL(&s_smart.lock);
    if (can_request) {
        send_assist_request();
    }
}

static void handle_confirm_button(void)
{
    smart_state_t state;
    bool origin_confirmed = false;
    portENTER_CRITICAL(&s_smart.lock);
    state = s_smart.state;
    if (s_smart.origin_set_pending &&
        !s_smart.origin_set_confirmed &&
        state == SMART_STATE_MANUAL) {
        s_smart.origin_set_confirmed = true;
        origin_confirmed = true;
    } else if (state == SMART_STATE_WAIT_TAKEOVER || state == SMART_STATE_WAIT_ASSIST) {
        s_smart.local_confirmed = true;
    } else if (state == SMART_STATE_CONTROL_TIMEOUT) {
        s_smart.state = SMART_STATE_MANUAL;
        s_smart.pending_kind = SMART_PENDING_NONE;
    } else if (state == SMART_STATE_WAIT_ESTOP_RECOVERY) {
        s_smart.state = SMART_STATE_MANUAL;
        s_smart.pending_kind = SMART_PENDING_NONE;
    }
    portEXIT_CRITICAL(&s_smart.lock);

    if (origin_confirmed) {
        DispMgr_SmartMessage("ZERO: SETTING");
    } else if (state == SMART_STATE_WAIT_TAKEOVER || state == SMART_STATE_WAIT_ASSIST) {
        enter_control_if_confirmed();
        if (!pending_confirmations_complete()) {
            DispMgr_SmartMessage("WAIT ESP8266");
        }
    } else if (state == SMART_STATE_WAIT_ESTOP_RECOVERY) {
        DispMgr_SmartMessage("MANUAL READY");
    }
}

static bool valid_control_values(const vp_frame_t *frame, uint8_t *reject_result)
{
    if (frame->len != 20U) {
        *reject_result = VP_ACK_DATA_ERROR;
        return false;
    }

    uint8_t gear = frame->payload[2];
    uint8_t speed = frame->payload[4];
    int8_t angle = (int8_t)frame->payload[5];
    uint16_t steer_speed = Vp_ReadU16Le(&frame->payload[6]);
    uint16_t session = Vp_ReadU16Le(&frame->payload[16]);

    if (frame->payload[0] != 0x01U || frame->payload[1] != VP_MODE_ASSIST ||
        frame->payload[8] != 50U || session != s_smart.session_seq) {
        *reject_result = VP_ACK_MODE_REJECT;
        return false;
    }
    if ((gear == VP_GEAR_DRIVE && speed > 150U) ||
        (gear == VP_GEAR_REVERSE && speed > 50U) ||
        (gear == VP_GEAR_NEUTRAL && speed != 0U) ||
        (gear != VP_GEAR_DRIVE && gear != VP_GEAR_REVERSE && gear != VP_GEAR_NEUTRAL) ||
        angle < -45 || angle > 45 || steer_speed > 9000U) {
        *reject_result = VP_ACK_DATA_ERROR;
        return false;
    }
    return true;
}

static void handle_control(const vp_frame_t *frame)
{
    uint8_t reject_result = VP_ACK_RECEIVED;
    smart_state_t state;
    bool stale = false;

    portENTER_CRITICAL(&s_smart.lock);
    state = s_smart.state;
    if (s_smart.have_control_seq && !Vp_SeqIsNewer(frame->seq, s_smart.last_control_seq)) {
        stale = true;
    }
    portEXIT_CRITICAL(&s_smart.lock);

    if (state != SMART_STATE_CONTROL_ARMED && state != SMART_STATE_CONTROL) {
        send_control_ack(frame->seq, VP_ACK_MODE_REJECT);
        return;
    }
    if (stale) {
        send_control_ack(frame->seq, VP_ACK_STALE_SEQ);
        return;
    }
    if (!valid_control_values(frame, &reject_result)) {
        send_control_ack(frame->seq, reject_result);
        return;
    }
    if ((frame->payload[3] & 0x01U) == 0U) {
        send_control_ack(frame->seq, VP_ACK_RECEIVED);
        return;
    }

    smart_command_t command = {
        .mode = frame->payload[1],
        .gear = frame->payload[2],
        .flags = frame->payload[3],
        .speed_kmh = frame->payload[4],
        .ackermann_deg = (int8_t)frame->payload[5],
        .max_steer_speed_x100 = Vp_ReadU16Le(&frame->payload[6]),
        .torque_percent = frame->payload[8],
        .transition = frame->payload[9],
        .speed_ramp_ms = Vp_ReadU16Le(&frame->payload[10]),
        .angle_ramp_ms = Vp_ReadU16Le(&frame->payload[12]),
        .hold_ms = Vp_ReadU16Le(&frame->payload[14]),
        .session = Vp_ReadU16Le(&frame->payload[16]),
        .timestamp = Vp_ReadU16Le(&frame->payload[18]),
        .frame_seq = frame->seq,
    };

    if ((command.flags & (1U << 4)) != 0U) {
        enter_emergency_stop();
        send_control_ack(frame->seq, VP_ACK_RECEIVED);
        return;
    }

    portENTER_CRITICAL(&s_smart.lock);
    if (s_smart.state == SMART_STATE_CONTROL_ARMED) {
        s_smart.state = SMART_STATE_CONTROL;
    }
    s_smart.command = command;
    s_smart.command_valid = true;
    s_smart.command_pending = true;
    s_smart.have_control_seq = true;
    s_smart.last_control_seq = frame->seq;
    s_smart.last_control_ms = smart_now_ms();
    portEXIT_CRITICAL(&s_smart.lock);
}

static void handle_takeover_request(const vp_frame_t *frame)
{
    if (frame->len != 8U || frame->payload[1] != VP_MODE_ASSIST) {
        send_takeover_rsp(VP_TAKEOVER_REJECT);
        return;
    }

    smart_state_t state;
    bool origin_busy;
    uint32_t requested_hold_ms = Vp_ReadU16Le(&frame->payload[6]);
    if (requested_hold_ms < SMART_TAKEOVER_TIMEOUT_MS) requested_hold_ms = SMART_TAKEOVER_TIMEOUT_MS;
    if (requested_hold_ms > SMART_ASSIST_TIMEOUT_MS) requested_hold_ms = SMART_ASSIST_TIMEOUT_MS;

    portENTER_CRITICAL(&s_smart.lock);
    state = s_smart.state;
    origin_busy = s_smart.origin_set_pending || s_smart.origin_set_processing;
    portEXIT_CRITICAL(&s_smart.lock);
    if (origin_busy) {
        send_takeover_rsp(VP_TAKEOVER_WAIT_SAFE);
        return;
    }
    if (state == SMART_STATE_CONTROL_ARMED || state == SMART_STATE_CONTROL) {
        send_takeover_rsp(VP_TAKEOVER_ALREADY_8266);
        return;
    }
    if (state != SMART_STATE_MANUAL) {
        send_takeover_rsp(VP_TAKEOVER_REJECT);
        return;
    }

    portENTER_CRITICAL(&s_smart.lock);
    s_smart.state = SMART_STATE_WAIT_TAKEOVER;
    s_smart.pending_kind = SMART_PENDING_TAKEOVER;
    s_smart.pending_request_seq = frame->seq;
    s_smart.pending_since_ms = smart_now_ms();
    s_smart.pending_timeout_ms = requested_hold_ms;
    s_smart.local_confirmed = false;
    s_smart.remote_confirmed = frame->payload[5] == 0x01U;
    portEXIT_CRITICAL(&s_smart.lock);
    send_takeover_rsp(VP_TAKEOVER_WAIT_DRIVER);
    DispMgr_SmartMessage("PRESS CONFIRM");
}

static void send_manual_ack(bool accepted)
{
    uint8_t payload[1] = {accepted ? 0x01U : 0x00U};
    (void)send_frame(VP_TYPE_MANUAL_ACK, payload, sizeof(payload));
}

static void handle_origin_set_request(const vp_frame_t *frame)
{
    if (frame->len != 1U || frame->payload[0] != 0xA5U) {
        send_origin_set_result(frame->seq, VP_ORIGIN_SET_BAD_REQUEST);
        return;
    }

    smart_state_t state;
    bool busy;
    bool inhibited;
    portENTER_CRITICAL(&s_smart.lock);
    state = s_smart.state;
    busy = s_smart.origin_set_pending || s_smart.origin_set_processing;
    inhibited = s_smart.origin_set_inhibited;
    if (!busy && !inhibited && state == SMART_STATE_MANUAL) {
        s_smart.origin_set_pending = true;
        s_smart.origin_set_confirmed = false;
        s_smart.origin_set_request_seq = frame->seq;
        s_smart.origin_set_requested_ms = smart_now_ms();
    }
    portEXIT_CRITICAL(&s_smart.lock);

    if (busy) {
        send_origin_set_result(frame->seq, VP_ORIGIN_SET_BUSY);
    } else if (inhibited) {
        send_origin_set_result(frame->seq, VP_ORIGIN_SET_REJECT_MOVING);
    } else if (state != SMART_STATE_MANUAL) {
        send_origin_set_result(frame->seq, VP_ORIGIN_SET_REJECT_MODE);
    } else {
        send_origin_set_result(frame->seq, VP_ORIGIN_SET_WAIT_LOCAL);
        DispMgr_SmartMessage("ZERO: CONFIRM");
    }
}

static void handle_steering_range_request(const vp_frame_t *frame)
{
    uint8_t result = VP_STEERING_RANGE_BAD_REQUEST;
    uint16_t requested_degrees = 0U;
    uint8_t requested_mode = 0xFFU;

    if (frame->len == 4U) {
        requested_mode = frame->payload[0];
        requested_degrees = Vp_ReadU16Le(&frame->payload[1]);
    }
    bool request_valid = frame->len == 4U && frame->payload[3] == 0xA5U &&
        ((requested_mode == VP_STEERING_RANGE_NORMAL &&
          requested_degrees == STEERING_RANGE_NORMAL_DEG) ||
         (requested_mode == VP_STEERING_RANGE_DEMO &&
          requested_degrees == STEERING_RANGE_DEMO_DEG));

    if (request_valid) {
        refresh_manual_snapshot();
        PedalState_t pedal = Pedal_GetSnapshot();
        float motor_angle = AngleState_Get();
        smart_state_t state;
        bool busy;
        portENTER_CRITICAL(&s_smart.lock);
        state = s_smart.state;
        busy = s_smart.origin_set_pending || s_smart.origin_set_processing ||
               s_smart.origin_set_inhibited;
        portEXIT_CRITICAL(&s_smart.lock);

        if (busy) {
            result = VP_STEERING_RANGE_BUSY;
        } else if (state != SMART_STATE_MANUAL) {
            result = VP_STEERING_RANGE_REJECT_MODE;
        } else if (pedal.gear != PEDAL_GEAR_NEUTRAL ||
                   fabsf(pedal.current_speed) > SMART_ORIGIN_MAX_SPEED_KMH) {
            result = VP_STEERING_RANGE_REJECT_MOVING;
        } else if (fabsf(motor_angle) > SMART_RANGE_SET_CENTER_MAX_DEG) {
            result = VP_STEERING_RANGE_REJECT_NOT_CENTERED;
        } else if (SteeringRange_SetTotalDegrees(requested_degrees)) {
            result = VP_STEERING_RANGE_OK;
        }
    }

    send_steering_range_result(frame->seq, result);
    if (result == VP_STEERING_RANGE_OK) {
        DispMgr_SmartMessage(requested_degrees == STEERING_RANGE_DEMO_DEG
                                 ? "RANGE 720 OK"
                                 : "RANGE 1440 OK");
    }
}

static void handle_local_estop_button(void)
{
    bool already_stopped;
    portENTER_CRITICAL(&s_smart.lock);
    already_stopped = s_smart.state == SMART_STATE_ESTOP ||
                      s_smart.state == SMART_STATE_WAIT_ESTOP_RECOVERY;
    portEXIT_CRITICAL(&s_smart.lock);
    if (already_stopped) {
        return;
    }

    enter_emergency_stop();
    uint8_t payload[2] = {1U, 1U};
    (void)send_frame(VP_TYPE_EMERGENCY_STOP, payload, sizeof(payload));
}

static void update_local_panel(uint32_t now)
{
    smart_state_t state;
    bool online;
    portENTER_CRITICAL(&s_smart.lock);
    state = s_smart.state;
    online = s_smart.link_online;
    portEXIT_CRITICAL(&s_smart.lock);

    bool smart_mode = state == SMART_STATE_CONTROL_ARMED ||
                      state == SMART_STATE_CONTROL ||
                      state == SMART_STATE_CONTROL_TIMEOUT;
    bool assist_pending = state == SMART_STATE_WAIT_TAKEOVER ||
                          state == SMART_STATE_WAIT_ASSIST;
    bool fault = state == SMART_STATE_CONTROL_TIMEOUT ||
                 state == SMART_STATE_ESTOP ||
                 state == SMART_STATE_WAIT_ESTOP_RECOVERY;
    bool pending_led = ((now / SMART_LED_BLINK_MS) & 1U) != 0U;

    gpio_set_level(PANEL_LED_SYSTEM_GPIO, 1);
    gpio_set_level(PANEL_LED_8266_GPIO, online ? 1 : 0);
    gpio_set_level(PANEL_LED_ASSIST_GPIO,
                   (smart_mode || (assist_pending && pending_led)) ? 1 : 0);
    gpio_set_level(PANEL_LED_FAULT_GPIO, fault ? 1 : 0);
    DispMgr_ControlStatus(online, smart_mode, SteeringRange_GetTotalDegrees());
}

static void handle_driver_confirm(const vp_frame_t *frame)
{
    if (frame->len != 7U) {
        return;
    }

    uint8_t original_type = frame->payload[0];
    uint16_t original_seq = Vp_ReadU16Le(&frame->payload[1]);
    bool accepted = frame->payload[3] == 0x01U;
    bool matches = false;

    portENTER_CRITICAL(&s_smart.lock);
    matches = s_smart.state == SMART_STATE_WAIT_TAKEOVER &&
              original_type == VP_TYPE_TAKEOVER_REQ &&
              original_seq == s_smart.pending_request_seq;
    if (matches) {
        if (accepted) {
            s_smart.remote_confirmed = true;
        } else {
            s_smart.state = SMART_STATE_MANUAL;
            s_smart.pending_kind = SMART_PENDING_NONE;
        }
    }
    portEXIT_CRITICAL(&s_smart.lock);

    if (matches && accepted) {
        enter_control_if_confirmed();
    }
}

static void handle_assist_response(const vp_frame_t *frame)
{
    if (frame->len != 10U) {
        return;
    }

    bool accepted = frame->payload[0] == VP_ASSIST_ACCEPT &&
                    frame->payload[1] == VP_MODE_ASSIST;
    portENTER_CRITICAL(&s_smart.lock);
    bool waiting = s_smart.state == SMART_STATE_WAIT_ASSIST;
    if (waiting && accepted) {
        s_smart.remote_confirmed = frame->payload[7] == 0x01U;
        s_smart.pending_since_ms = smart_now_ms();
        s_smart.command.mode = VP_MODE_ASSIST;
        s_smart.command.speed_kmh = frame->payload[2];
        s_smart.command.gear = frame->payload[3];
        s_smart.command.ackermann_deg = (int8_t)frame->payload[4];
        s_smart.command.max_steer_speed_x100 = SMART_DEFAULT_STEER_SPEED_X100;
        s_smart.command.torque_percent = 50U;
    } else if (waiting && !accepted) {
        s_smart.state = SMART_STATE_MANUAL;
        s_smart.pending_kind = SMART_PENDING_NONE;
    }
    portEXIT_CRITICAL(&s_smart.lock);

    if (waiting && accepted) {
        enter_control_if_confirmed();
        if (!pending_confirmations_complete()) {
            DispMgr_SmartMessage("PRESS CONFIRM");
        }
    }
}

static void enter_emergency_stop(void)
{
    bool cancel_origin;
    uint16_t origin_request_seq;
    portENTER_CRITICAL(&s_smart.lock);
    cancel_origin = s_smart.origin_set_pending && !s_smart.origin_set_processing;
    origin_request_seq = s_smart.origin_set_request_seq;
    s_smart.origin_set_pending = false;
    s_smart.origin_set_confirmed = false;
    s_smart.state = SMART_STATE_ESTOP;
    s_smart.pending_kind = SMART_PENDING_NONE;
    s_smart.manual_transition_requested = false;
    s_smart.manual_ack_pending = false;
    portEXIT_CRITICAL(&s_smart.lock);
    if (cancel_origin) {
        send_origin_set_result(origin_request_seq, VP_ORIGIN_SET_REJECT_MODE);
    }
    DispMgr_SmartMessage("EMERGENCY STOP");
}

static void handle_emergency_stop_frame(const vp_frame_t *frame)
{
    /* V1 safety extension: {action=0, driver_confirmed=1} requests recovery. */
    bool recovery_request = frame->len >= 2U &&
                            frame->payload[0] == 0x00U &&
                            frame->payload[1] == 0x01U;
    if (!recovery_request) {
        enter_emergency_stop();
        return;
    }

    bool accepted = false;
    portENTER_CRITICAL(&s_smart.lock);
    if (s_smart.state == SMART_STATE_ESTOP) {
        s_smart.state = SMART_STATE_WAIT_ESTOP_RECOVERY;
        accepted = true;
    }
    portEXIT_CRITICAL(&s_smart.lock);

    if (accepted) {
        DispMgr_SmartMessage("PRESS CONFIRM");
    }
}

static void handle_manual_request(void)
{
    bool accepted = false;
    bool deferred = false;
    portENTER_CRITICAL(&s_smart.lock);
    if (s_smart.state == SMART_STATE_CONTROL) {
        /* 只登记请求，实际速度/转角交接由方向盘端 10 ms 控制循环执行。 */
        s_smart.manual_transition_requested = true;
        s_smart.manual_ack_pending = true;
        deferred = true;
    } else if (s_smart.state == SMART_STATE_DRIVER_TRANSITION) {
        s_smart.manual_ack_pending = true;
        deferred = true;
    } else if (s_smart.state != SMART_STATE_ESTOP &&
               s_smart.state != SMART_STATE_WAIT_ESTOP_RECOVERY &&
               s_smart.state != SMART_STATE_CONTROL_TIMEOUT) {
        s_smart.state = SMART_STATE_MANUAL;
        s_smart.pending_kind = SMART_PENDING_NONE;
        s_smart.command_valid = false;
        s_smart.command_pending = false;
        accepted = true;
    }
    portEXIT_CRITICAL(&s_smart.lock);

    if (!deferred) {
        send_manual_ack(accepted);
    }
    if (accepted && !deferred) {
        DispMgr_SmartMessage("MANUAL MODE");
    }
}

static void handle_frame(const vp_frame_t *frame)
{
    if (frame->src != VP_NODE_ESP8266 ||
        (frame->dst != VP_NODE_ESP32S3 && frame->dst != VP_NODE_BROADCAST)) {
        return;
    }

    portENTER_CRITICAL(&s_smart.lock);
    s_smart.link_online = true;
    s_smart.last_link_rx_ms = smart_now_ms();
    portEXIT_CRITICAL(&s_smart.lock);

    if (frame->type == VP_TYPE_LINK_HELLO) {
        send_link_hello_ack();
        return;
    }

    switch (frame->type) {
    case VP_TYPE_TAKEOVER_REQ:
        handle_takeover_request(frame);
        break;
    case VP_TYPE_ASSIST_RSP:
        handle_assist_response(frame);
        break;
    case VP_TYPE_DRIVER_CONFIRM:
        handle_driver_confirm(frame);
        break;
    case VP_TYPE_CONTROL:
        handle_control(frame);
        break;
    case VP_TYPE_HEARTBEAT:
        send_heartbeat(VP_TYPE_HEARTBEAT_ACK);
        break;
    case VP_TYPE_RELEASE_ACK:
        break;
    case VP_TYPE_EMERGENCY_STOP:
        handle_emergency_stop_frame(frame);
        break;
    case VP_TYPE_MANUAL_REQ:
        handle_manual_request();
        break;
    case VP_TYPE_ORIGIN_SET_REQ:
        handle_origin_set_request(frame);
        break;
    case VP_TYPE_STEERING_RANGE_REQ:
        handle_steering_range_request(frame);
        break;
    default:
        break;
    }
}

static void check_protocol_timeouts(uint32_t now)
{
    bool request_expired = false;
    bool ready_due = false;
    bool armed_expired = false;
    bool control_expired = false;
    bool link_expired = false;
    bool origin_expired = false;
    uint16_t origin_request_seq = 0U;
    float speed = 0.0f;

    portENTER_CRITICAL(&s_smart.lock);
    if (s_smart.link_online &&
        smart_elapsed_ms(now, s_smart.last_link_rx_ms) > SMART_LINK_TIMEOUT_MS) {
        s_smart.link_online = false;
        link_expired = true;
        if (s_smart.origin_set_pending && !s_smart.origin_set_processing) {
            s_smart.origin_set_pending = false;
            s_smart.origin_set_confirmed = false;
        }
        if (s_smart.state == SMART_STATE_WAIT_TAKEOVER ||
            s_smart.state == SMART_STATE_WAIT_ASSIST ||
            s_smart.state == SMART_STATE_CONTROL_ARMED) {
            s_smart.state = SMART_STATE_MANUAL;
            s_smart.pending_kind = SMART_PENDING_NONE;
            s_smart.command_valid = false;
            s_smart.command_pending = false;
        }
    }
    if (s_smart.origin_set_pending &&
        !s_smart.origin_set_confirmed &&
        smart_elapsed_ms(now, s_smart.origin_set_requested_ms) >=
            SMART_ORIGIN_CONFIRM_TIMEOUT_MS) {
        origin_request_seq = s_smart.origin_set_request_seq;
        s_smart.origin_set_pending = false;
        origin_expired = true;
    }
    uint32_t request_timeout = s_smart.pending_timeout_ms;
    if (request_timeout == 0U) request_timeout = SMART_TAKEOVER_TIMEOUT_MS;
    if ((s_smart.state == SMART_STATE_WAIT_TAKEOVER || s_smart.state == SMART_STATE_WAIT_ASSIST) &&
        smart_elapsed_ms(now, s_smart.pending_since_ms) >= request_timeout) {
        s_smart.state = SMART_STATE_MANUAL;
        s_smart.pending_kind = SMART_PENDING_NONE;
        request_expired = true;
    }
    if (s_smart.state == SMART_STATE_CONTROL_ARMED) {
        if (smart_elapsed_ms(now, s_smart.armed_since_ms) >= SMART_ARMED_TIMEOUT_MS) {
            s_smart.state = SMART_STATE_MANUAL;
            armed_expired = true;
        } else if (s_smart.executor_ready &&
                   (s_smart.last_ready_ms == 0U ||
                    smart_elapsed_ms(now, s_smart.last_ready_ms) >= SMART_READY_REPEAT_MS)) {
            s_smart.last_ready_ms = now;
            ready_due = true;
        }
    }
    if (s_smart.state == SMART_STATE_CONTROL &&
        smart_elapsed_ms(now, s_smart.last_control_ms) > SMART_CONTROL_TIMEOUT_MS) {
        s_smart.state = SMART_STATE_CONTROL_TIMEOUT;
        s_smart.timeout_started_ms = now;
        speed = fabsf(s_smart.display_speed);
        float speed_mps = speed / 3.6f;
        float hold_seconds = 5.0f / fmaxf(speed_mps, 1.0f);
        hold_seconds = clamp_float(hold_seconds, 0.5f, 3.0f);
        s_smart.timeout_hold_ms = (uint32_t)(hold_seconds * 1000.0f);
        control_expired = true;
    }
    portEXIT_CRITICAL(&s_smart.lock);

    if (link_expired) {
        DispMgr_SmartMessage("8266 LINK LOST");
    }
    if (request_expired) {
        send_control_cancel(0x0001U);
        DispMgr_SmartMessage("REQUEST TIMEOUT");
    }
    if (origin_expired) {
        send_origin_set_result(origin_request_seq, VP_ORIGIN_SET_CONFIRM_TIMEOUT);
        DispMgr_SmartMessage("ZERO: TIMEOUT");
    }
    if (ready_due) {
        send_control_ready();
    }
    if (armed_expired) {
        send_release_timeout(SMART_RELEASE_ARMED_TIMEOUT);
        DispMgr_SmartMessage("CONTROL NRDY");
    }
    if (control_expired) {
        send_release_timeout(SMART_RELEASE_CONTROL_TIMEOUT);
        DispMgr_SmartMessage("PLEASE TAKEOVER");
    }
}

static void smart_comm_task(void *arg)
{
    (void)arg;
    vp_parser_t parser;
    Vp_ParserInit(&parser);
    uint32_t last_status_ms = smart_now_ms();
    uint32_t last_heartbeat_ms = smart_now_ms();
    uint8_t rx[64];
    TickType_t last_wake = xTaskGetTickCount();

    while (1) {
        int count = Esp8266Uart_Read(rx, sizeof(rx), SMART_UART_POLL_MS);
        for (int i = 0; i < count; ++i) {
            vp_frame_t frame;
            if (Vp_ParserPush(&parser, rx[i], &frame)) {
                handle_frame(&frame);
            }
        }

        uint32_t now = smart_now_ms();
        if (button_pressed_edge(&s_estop_button, SMART_ESTOP_GPIO, now)) {
            handle_local_estop_button();
        }
        if (button_pressed_edge(&s_request_button, SMART_REQUEST_GPIO, now)) {
            handle_request_button();
        }
        if (button_pressed_edge(&s_confirm_button, SMART_CONFIRM_GPIO, now)) {
            handle_confirm_button();
        }

        /* Button handlers can update state timestamps after the old snapshot. */
        now = smart_now_ms();
        check_protocol_timeouts(now);
        update_local_panel(now);

        bool online;
        portENTER_CRITICAL(&s_smart.lock);
        online = s_smart.link_online;
        portEXIT_CRITICAL(&s_smart.lock);
        if (online && now - last_status_ms >= SMART_STATUS_PERIOD_MS) {
            last_status_ms = now;
            send_vehicle_status();
        }
        if (online && now - last_heartbeat_ms >= SMART_HEARTBEAT_PERIOD_MS) {
            last_heartbeat_ms = now;
            send_heartbeat(VP_TYPE_HEARTBEAT);
        }

        /*
         * Keep this high-priority task periodic even if UART2 is continuously
         * readable.  Otherwise it can starve motor feedback and the UI.
         */
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(SMART_UART_POLL_MS));
    }
}

bool SmartDrive_Init(void)
{
    if (s_smart.initialized) {
        return true;
    }
    if (!DriveData_Init() || !Esp8266Uart_Init()) {
        return false;
    }

    s_tx_mutex = xSemaphoreCreateMutex();
    if (s_tx_mutex == NULL) {
        return false;
    }

    gpio_config_t button_config = {
        .pin_bit_mask = (1ULL << SMART_REQUEST_GPIO) |
                        (1ULL << SMART_CONFIRM_GPIO) |
                        (1ULL << SMART_ESTOP_GPIO),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    if (gpio_config(&button_config) != ESP_OK) {
        return false;
    }

    gpio_config_t led_config = {
        .pin_bit_mask = (1ULL << PANEL_LED_SYSTEM_GPIO) |
                        (1ULL << PANEL_LED_8266_GPIO) |
                        (1ULL << PANEL_LED_ASSIST_GPIO) |
                        (1ULL << PANEL_LED_FAULT_GPIO),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    if (gpio_config(&led_config) != ESP_OK) {
        return false;
    }
    gpio_set_level(PANEL_LED_SYSTEM_GPIO, 1);
    gpio_set_level(PANEL_LED_8266_GPIO, 0);
    gpio_set_level(PANEL_LED_ASSIST_GPIO, 0);
    gpio_set_level(PANEL_LED_FAULT_GPIO, 0);

    BaseType_t created = xTaskCreatePinnedToCore(smart_comm_task,
                                                 "smart_comm",
                                                 SMART_COMM_TASK_STACK,
                                                 NULL,
                                                 SMART_COMM_TASK_PRIORITY,
                                                 NULL,
                                                 tskNO_AFFINITY);
    if (created != pdPASS) {
        return false;
    }

    portENTER_CRITICAL(&s_smart.lock);
    s_smart.initialized = true;
    s_smart.state = SMART_STATE_MANUAL;
    portEXIT_CRITICAL(&s_smart.lock);
    return true;
}

bool SmartDrive_IsActive(void)
{
    bool active;
    portENTER_CRITICAL(&s_smart.lock);
    active = s_smart.state == SMART_STATE_CONTROL_ARMED ||
             s_smart.state == SMART_STATE_CONTROL ||
             s_smart.state == SMART_STATE_DRIVER_TRANSITION ||
             s_smart.state == SMART_STATE_CONTROL_TIMEOUT ||
             s_smart.state == SMART_STATE_ESTOP ||
             s_smart.state == SMART_STATE_WAIT_ESTOP_RECOVERY;
    portEXIT_CRITICAL(&s_smart.lock);
    return active;
}

bool SmartDrive_OriginSetPending(void)
{
    bool pending;
    portENTER_CRITICAL(&s_smart.lock);
    pending = s_smart.origin_set_pending || s_smart.origin_set_processing;
    portEXIT_CRITICAL(&s_smart.lock);
    return pending;
}

void SmartDrive_SetOriginSetInhibited(bool inhibited)
{
    bool cancel_pending = false;
    uint16_t request_seq = 0U;
    portENTER_CRITICAL(&s_smart.lock);
    s_smart.origin_set_inhibited = inhibited;
    if (inhibited && s_smart.origin_set_pending && !s_smart.origin_set_processing) {
        cancel_pending = true;
        request_seq = s_smart.origin_set_request_seq;
        s_smart.origin_set_pending = false;
        s_smart.origin_set_confirmed = false;
    }
    portEXIT_CRITICAL(&s_smart.lock);

    if (cancel_pending) {
        send_origin_set_result(request_seq, VP_ORIGIN_SET_REJECT_MOVING);
    }
}

static uint8_t origin_result_to_protocol(motor_origin_set_result_t result)
{
    switch (result) {
    case MOTOR_ORIGIN_SET_OK: return VP_ORIGIN_SET_OK;
    case MOTOR_ORIGIN_SET_TX_FAILED: return VP_ORIGIN_SET_MOTOR_TX_FAILED;
    case MOTOR_ORIGIN_SET_NO_REPLY: return VP_ORIGIN_SET_MOTOR_NO_REPLY;
    case MOTOR_ORIGIN_SET_REJECTED: return VP_ORIGIN_SET_MOTOR_REJECTED;
    case MOTOR_ORIGIN_SET_ZERO_SYNC_FAILED: return VP_ORIGIN_SET_ZERO_SYNC_FAILED;
    default: return VP_ORIGIN_SET_MOTOR_REJECTED;
    }
}

static const char *origin_result_text(uint8_t result)
{
    switch (result) {
    case VP_ORIGIN_SET_OK: return "ZERO: SAVED";
    case VP_ORIGIN_SET_REJECT_MODE: return "ZERO: MODE";
    case VP_ORIGIN_SET_REJECT_MOVING: return "ZERO: MOVING";
    case VP_ORIGIN_SET_MOTOR_NO_REPLY: return "ZERO: NO REPLY";
    case VP_ORIGIN_SET_MOTOR_REJECTED: return "ZERO: REJECT";
    case VP_ORIGIN_SET_MOTOR_TX_FAILED: return "ZERO: UART TX";
    case VP_ORIGIN_SET_ZERO_SYNC_FAILED: return "ZERO: SYNC FAIL";
    default: return "ZERO: FAILED";
    }
}

bool SmartDrive_ServiceOriginSet(void)
{
    bool pending;
    bool confirmed;
    bool processing;
    smart_state_t state;
    uint16_t request_seq;

    portENTER_CRITICAL(&s_smart.lock);
    pending = s_smart.origin_set_pending;
    confirmed = s_smart.origin_set_confirmed;
    processing = s_smart.origin_set_processing;
    state = s_smart.state;
    request_seq = s_smart.origin_set_request_seq;
    if (pending && confirmed && !processing) {
        s_smart.origin_set_pending = false;
        s_smart.origin_set_processing = true;
        processing = true;
    }
    portEXIT_CRITICAL(&s_smart.lock);

    if (!pending && !processing) {
        return false;
    }
    if (!confirmed || !processing) {
        return true;
    }

    uint8_t protocol_result = VP_ORIGIN_SET_REJECT_MODE;
    PedalState_t pedal = Pedal_GetSnapshot();
    if (state == SMART_STATE_MANUAL) {
        if (pedal.gear != PEDAL_GEAR_NEUTRAL ||
            fabsf(pedal.current_speed) > SMART_ORIGIN_MAX_SPEED_KMH) {
            protocol_result = VP_ORIGIN_SET_REJECT_MOVING;
        } else {
            Pedal_ResetSpeed();
            DriveData_Update(0.0f, MapAngleToServo(AngleState_Get()));
            protocol_result = origin_result_to_protocol(
                MotorService_StoreCurrentAsOrigin());
            if (protocol_result == VP_ORIGIN_SET_OK) {
                AngleState_Set(0.0f);
                DriveData_Update(0.0f, 0.0f);
                portENTER_CRITICAL(&s_smart.lock);
                s_smart.actual_motor_angle = 0.0f;
                s_smart.actual_ackermann = 0.0f;
                s_smart.display_speed = 0.0f;
                s_smart.display_gear = VP_GEAR_NEUTRAL;
                portEXIT_CRITICAL(&s_smart.lock);
            }
        }
    }

    portENTER_CRITICAL(&s_smart.lock);
    s_smart.origin_set_processing = false;
    s_smart.origin_set_confirmed = false;
    portEXIT_CRITICAL(&s_smart.lock);
    send_origin_set_result(request_seq, protocol_result);
    DispMgr_SmartMessage(origin_result_text(protocol_result));
    return true;
}

static bool take_pending_command(smart_command_t *command, bool *is_new)
{
    bool valid;
    portENTER_CRITICAL(&s_smart.lock);
    valid = s_smart.command_valid;
    *is_new = s_smart.command_pending;
    if (valid) {
        *command = s_smart.command;
        s_smart.command_pending = false;
    }
    portEXIT_CRITICAL(&s_smart.lock);
    return valid;
}

static uint8_t override_condition(float actual_ackermann,
                                  float target_ackermann,
                                  uint16_t angle_ramp_ms,
                                  const PedalState_t *pedal,
                                  override_detector_t *detector,
                                  int8_t *angle_difference,
                                  uint8_t *pedal_percent)
{
    float difference = target_ackermann - actual_ackermann;
    float throttle_change = 0.0f;
    float brake_change = 0.0f;
    uint8_t flags = 0U;
    uint32_t now = smart_now_ms();

    if (!detector->sample_valid || fabsf(target_ackermann - detector->previous_target) >= 0.05f) {
        detector->target_stable_since_ms = now;
        detector->angle_latched = false;
    }

    if (!detector->pedal_baseline_valid) {
        detector->throttle_baseline = pedal->throttle_filtered;
        detector->brake_baseline = pedal->brake_filtered;
        detector->pedal_baseline_valid = true;
    } else {
        throttle_change = fabsf(pedal->throttle_filtered - detector->throttle_baseline);
        brake_change = fabsf(pedal->brake_filtered - detector->brake_baseline);
    }

    uint32_t settle_ms = angle_ramp_ms;
    if (settle_ms < 300U) settle_ms = 300U;
    if (settle_ms > 2000U) settle_ms = 2000U;
    bool target_settled = smart_elapsed_ms(now, detector->target_stable_since_ms) >= settle_ms;

    if (fabsf(difference) < SMART_OVERRIDE_ANGLE_DEG ||
        (detector->sample_valid && difference * detector->previous_error <= 0.0f)) {
        detector->angle_latched = false;
    } else if (detector->sample_valid) {
        float actual_step = actual_ackermann - detector->previous_actual;
        bool moving_away = fabsf(actual_step) >= SMART_OVERRIDE_AWAY_STEP_DEG &&
                           actual_step * difference < 0.0f;
        if (moving_away) {
            detector->angle_latched = true;
        }
    }
    if (target_settled && fabsf(difference) >= SMART_OVERRIDE_ANGLE_DEG) {
        detector->angle_latched = true;
    }
    if (detector->angle_latched) flags |= SMART_OVERRIDE_FLAG_ANGLE;
    if (throttle_change > SMART_OVERRIDE_THROTTLE_RATIO) {
        flags |= SMART_OVERRIDE_FLAG_THROTTLE;
    }
    if (brake_change > SMART_OVERRIDE_BRAKE_RATIO ||
        pedal->brake_filtered > SMART_OVERRIDE_BRAKE_RATIO) {
        flags |= SMART_OVERRIDE_FLAG_BRAKE;
    }

    detector->sample_valid = true;
    detector->previous_actual = actual_ackermann;
    detector->previous_error = difference;
    detector->previous_target = target_ackermann;
    *angle_difference = clamp_i8_angle(difference);
    *pedal_percent = clamp_u8_from_float(fmaxf(throttle_change, brake_change) * 100.0f);
    return flags;
}

static void start_driver_transition(driver_transition_t *transition,
                                    const control_ramp_t *ramp,
                                    float motor_angle,
                                    const smart_command_t *command,
                                    uint8_t flags,
                                    int8_t angle_difference,
                                    uint8_t pedal_percent,
                                    bool notify_override)
{
    float wheel_ackermann = MapAngleToServo(motor_angle);
    uint8_t applied_gear = gear_for_signed_speed(ramp->applied_speed, command->gear);

    /* 先把智驾当前输出交给人工模型。刹车下一周期从当前速度减速；油门下一周期从
       当前速度继续加速，二者都不会经过“清零后再起步”的伪制动。 */
    Pedal_AdoptDriveState(ramp->applied_speed,
                          protocol_gear_to_manual(applied_gear));

    transition->active = true;
    transition->started_ms = smart_now_ms();
    transition->initial_output_ackermann = ramp->applied_ackermann;
    transition->initial_wheel_ackermann = wheel_ackermann;
    transition->output_ackermann = ramp->applied_ackermann;
    transition->max_steer_speed_x100 = command->max_steer_speed_x100;

    if (notify_override) {
        send_driver_override(flags, angle_difference, pedal_percent);
    }
    /* 接管意图成立后立即撤销智驾方向盘驱动力；车辆转角/速度仍由本地过渡状态连续输出。 */
    SmartDriveTorque_Stop();
    portENTER_CRITICAL(&s_smart.lock);
    s_smart.state = SMART_STATE_DRIVER_TRANSITION;
    s_smart.pending_kind = SMART_PENDING_NONE;
    portEXIT_CRITICAL(&s_smart.lock);
    DispMgr_SmartMessage((flags & SMART_OVERRIDE_FLAG_BRAKE) ?
                         "BRAKE OVERRIDE" : "DRIVER HANDOVER");
}

static void run_control_state(uint32_t *override_started_ms,
                              override_detector_t *override_detector,
                              uint32_t *angle_feedback_lost_since_ms,
                              control_ramp_t *ramp,
                              driver_transition_t *transition)
{
    smart_command_t command;
    bool is_new = false;
    bool have_command = take_pending_command(&command, &is_new);

    Pedal_Update();
    float motor_angle = 0.0f;
    if (!Serial_ReadAngleTimeout(&motor_angle, SMART_ANGLE_READ_TIMEOUT_MS)) {
        SmartDriveTorque_Stop();
        uint32_t now = smart_now_ms();
        if (*angle_feedback_lost_since_ms == 0U) {
            *angle_feedback_lost_since_ms = now;
        } else if (smart_elapsed_ms(now, *angle_feedback_lost_since_ms) >=
                   SMART_ANGLE_FEEDBACK_LOSS_MS) {
            portENTER_CRITICAL(&s_smart.lock);
            s_smart.state = SMART_STATE_MANUAL;
            portEXIT_CRITICAL(&s_smart.lock);
            send_release_timeout(SMART_RELEASE_ANGLE_FEEDBACK);
            DispMgr_SmartMessage("ANGLE RX LOST");
        }
        return;
    }
    *angle_feedback_lost_since_ms = 0U;
    float actual_ackermann = MapAngleToServo(motor_angle);

    float previous_display_speed;
    portENTER_CRITICAL(&s_smart.lock);
    previous_display_speed = s_smart.display_speed;
    s_smart.actual_motor_angle = motor_angle;
    s_smart.actual_ackermann = actual_ackermann;
    portEXIT_CRITICAL(&s_smart.lock);

    if (!have_command) {
        return;
    }

    uint32_t now = smart_now_ms();
    if (is_new || !ramp->initialized) {
        control_ramp_set_target(ramp,
                                &command,
                                previous_display_speed,
                                actual_ackermann,
                                now);
    } else {
        control_ramp_advance(ramp, now);
    }
    uint8_t applied_gear = gear_for_signed_speed(ramp->applied_speed, command.gear);

    bool manual_transition_requested;
    portENTER_CRITICAL(&s_smart.lock);
    manual_transition_requested = s_smart.manual_transition_requested;
    s_smart.manual_transition_requested = false;
    portEXIT_CRITICAL(&s_smart.lock);
    if (manual_transition_requested) {
        start_driver_transition(transition,
                                ramp,
                                motor_angle,
                                &command,
                                0U,
                                0,
                                0U,
                                false);
        return;
    }

    SmartDriveTorque_Apply50(motor_angle,
                             ramp->applied_ackermann,
                             command.max_steer_speed_x100);
    DriveData_Update(ramp->applied_speed, ramp->applied_ackermann);
    portENTER_CRITICAL(&s_smart.lock);
    s_smart.display_speed = ramp->applied_speed;
    s_smart.display_gear = applied_gear;
    portEXIT_CRITICAL(&s_smart.lock);
    DispMgr_SmartDrive(motor_angle,
                       actual_ackermann,
                       ramp->applied_ackermann,
                       ramp->applied_speed,
                       gear_text(applied_gear),
                       "PARTIAL");

    if (is_new) {
        /* Steering is applied locally; speed/gear are published to the vehicle
           asynchronously, without an execution acknowledgement in V1. */
        send_control_ack(command.frame_seq, VP_ACK_PARTIAL);
    }

    int8_t angle_difference = 0;
    uint8_t pedal_percent = 0U;
    PedalState_t pedal = Pedal_GetSnapshot();
    uint8_t flags = override_condition(actual_ackermann,
                                        ramp->applied_ackermann,
                                        command.angle_ramp_ms,
                                       &pedal,
                                       override_detector,
                                       &angle_difference,
                                       &pedal_percent);
    if (flags == 0U) {
        *override_started_ms = 0U;
    } else if ((flags & SMART_OVERRIDE_FLAG_BRAKE) != 0U) {
        /* 制动优先：达到明确制动阈值后不再等待普通接管消抖。 */
        start_driver_transition(transition,
                                ramp,
                                motor_angle,
                                &command,
                                flags,
                                angle_difference,
                                pedal_percent,
                                true);
        *override_started_ms = 0U;
    } else if (*override_started_ms == 0U) {
        *override_started_ms = now;
    } else if (smart_elapsed_ms(now, *override_started_ms) >= SMART_OVERRIDE_DEBOUNCE_MS) {
        start_driver_transition(transition,
                                ramp,
                                motor_angle,
                                &command,
                                flags,
                                angle_difference,
                                pedal_percent,
                                true);
        *override_started_ms = 0U;
    }
}

static void run_driver_transition(driver_transition_t *transition)
{
    if (!transition->active) {
        portENTER_CRITICAL(&s_smart.lock);
        s_smart.state = SMART_STATE_MANUAL;
        portEXIT_CRITICAL(&s_smart.lock);
        return;
    }

    Pedal_Update();
    PedalState_t pedal = Pedal_GetSnapshot();
    float motor_angle = 0.0f;
    if (!Serial_ReadAngleTimeout(&motor_angle, SMART_ANGLE_READ_TIMEOUT_MS)) {
        SmartDriveTorque_Stop();
        return;
    }

    uint32_t now = smart_now_ms();
    uint32_t elapsed = smart_elapsed_ms(now, transition->started_ms);
    float wheel_ackermann = MapAngleToServo(motor_angle);
    float relative_target = transition->initial_output_ackermann +
                            (wheel_ackermann - transition->initial_wheel_ackermann);
    float blend = clamp_float((float)elapsed / (float)SMART_OVERRIDE_RECOVERY_MS, 0.0f, 1.0f);
    /* smoothstep 在首尾斜率为零，避免切换瞬间产生新的转角尖峰。 */
    blend = blend * blend * (3.0f - (2.0f * blend));
    float desired = relative_target + ((wheel_ackermann - relative_target) * blend);
    float maximum_step = ((float)transition->max_steer_speed_x100 / 100.0f) *
                         ((float)SMART_CONTROL_LOOP_MS / 1000.0f);
    transition->output_ackermann = rate_limit(transition->output_ackermann,
                                               desired,
                                               maximum_step);

    uint8_t gear = manual_gear_to_protocol(pedal.gear);
    DriveData_Update(pedal.current_speed, transition->output_ackermann);
    portENTER_CRITICAL(&s_smart.lock);
    s_smart.actual_motor_angle = motor_angle;
    s_smart.actual_ackermann = wheel_ackermann;
    s_smart.display_speed = pedal.current_speed;
    s_smart.display_gear = gear;
    portEXIT_CRITICAL(&s_smart.lock);
    DispMgr_SmartDrive(motor_angle,
                       wheel_ackermann,
                       transition->output_ackermann,
                       pedal.current_speed,
                       gear_text(gear),
                       "HANDOVER");

    bool aligned = fabsf(transition->output_ackermann - wheel_ackermann) <=
                   SMART_DRIVER_TRANSITION_EPS_DEG;
    if (elapsed >= SMART_OVERRIDE_RECOVERY_MS && aligned) {
        transition->active = false;
        DriveData_Update(pedal.current_speed, wheel_ackermann);
        bool send_ack;
        portENTER_CRITICAL(&s_smart.lock);
        send_ack = s_smart.manual_ack_pending;
        s_smart.manual_ack_pending = false;
        s_smart.state = SMART_STATE_MANUAL;
        s_smart.command_valid = false;
        s_smart.command_pending = false;
        s_smart.manual_transition_requested = false;
        s_smart.manual_ack_pending = false;
        s_smart.actual_ackermann = wheel_ackermann;
        portEXIT_CRITICAL(&s_smart.lock);
        if (send_ack) {
            send_manual_ack(true);
        }
        DispMgr_SmartMessage("MANUAL READY");
    }
}

static void run_timeout_state(void)
{
    uint32_t started;
    uint32_t hold_ms;
    float speed;
    float ackermann;
    float motor_angle;
    uint8_t gear;
    smart_command_t command;
    bool command_valid;

    portENTER_CRITICAL(&s_smart.lock);
    started = s_smart.timeout_started_ms;
    hold_ms = s_smart.timeout_hold_ms;
    speed = s_smart.display_speed;
    ackermann = s_smart.actual_ackermann;
    motor_angle = s_smart.actual_motor_angle;
    gear = s_smart.display_gear;
    command = s_smart.command;
    command_valid = s_smart.command_valid;
    portEXIT_CRITICAL(&s_smart.lock);

    if (command_valid && Serial_ReadAngle(&motor_angle)) {
        SmartDriveTorque_Apply50(motor_angle,
                                 (float)command.ackermann_deg,
                                 command.max_steer_speed_x100);
        ackermann = MapAngleToServo(motor_angle);
        portENTER_CRITICAL(&s_smart.lock);
        s_smart.actual_motor_angle = motor_angle;
        s_smart.actual_ackermann = ackermann;
        portEXIT_CRITICAL(&s_smart.lock);
    }

    if (smart_now_ms() - started >= hold_ms) {
        float decrement = 3.6f * ((float)SMART_CONTROL_LOOP_MS / 1000.0f);
        if (speed > 0.0f) speed = fmaxf(0.0f, speed - decrement);
        else if (speed < 0.0f) speed = fminf(0.0f, speed + decrement);
        if (speed == 0.0f) gear = VP_GEAR_NEUTRAL;
        portENTER_CRITICAL(&s_smart.lock);
        s_smart.display_speed = speed;
        s_smart.display_gear = gear;
        portEXIT_CRITICAL(&s_smart.lock);
    }

    DriveData_Update(speed, ackermann);
    DispMgr_SmartDrive(motor_angle, ackermann, ackermann, speed, gear_text(gear), "TAKEOVER");
}

void SmartDrive_Run(void)
{
    if (!SmartDrive_IsActive()) {
        return;
    }

    smart_state_t entry_state;
    portENTER_CRITICAL(&s_smart.lock);
    entry_state = s_smart.state;
    portEXIT_CRITICAL(&s_smart.lock);

    if (entry_state == SMART_STATE_ESTOP ||
        entry_state == SMART_STATE_WAIT_ESTOP_RECOVERY) {
        SmartDriveTorque_Stop();
        MotorService_SafeRelease();
    } else if (!MotorService_Enable(true, RESP_TIMEOUT_DEFAULT)) {
        portENTER_CRITICAL(&s_smart.lock);
        s_smart.state = SMART_STATE_MANUAL;
        portEXIT_CRITICAL(&s_smart.lock);
        DispMgr_SmartMessage("MOTOR EN FAIL");
        return;
    }
    SmartDriveTorque_Stop();
    portENTER_CRITICAL(&s_smart.lock);
    if (s_smart.state == SMART_STATE_CONTROL_ARMED) {
        s_smart.executor_ready = true;
        s_smart.armed_since_ms = smart_now_ms();
        s_smart.last_ready_ms = 0U;
    }
    portEXIT_CRITICAL(&s_smart.lock);
    uint32_t override_started_ms = 0U;
    override_detector_t override_detector = {0};
    uint32_t angle_feedback_lost_since_ms = 0U;
    control_ramp_t control_ramp = {0};
    driver_transition_t driver_transition = {0};

    while (SmartDrive_IsActive()) {
        smart_state_t state;
        portENTER_CRITICAL(&s_smart.lock);
        state = s_smart.state;
        portEXIT_CRITICAL(&s_smart.lock);

        if (state == SMART_STATE_CONTROL_ARMED) {
            DispMgr_SmartMessage("WAIT CONTROL");
        } else if (state == SMART_STATE_CONTROL) {
            run_control_state(&override_started_ms,
                              &override_detector,
                              &angle_feedback_lost_since_ms,
                              &control_ramp,
                              &driver_transition);
        } else if (state == SMART_STATE_DRIVER_TRANSITION) {
            run_driver_transition(&driver_transition);
        } else if (state == SMART_STATE_CONTROL_TIMEOUT) {
            run_timeout_state();
        } else if (state == SMART_STATE_ESTOP || state == SMART_STATE_WAIT_ESTOP_RECOVERY) {
            SmartDriveTorque_Stop();
            if (state == SMART_STATE_ESTOP) {
                DispMgr_SmartMessage("EMERGENCY STOP");
            }
        }

        DelayMs(SMART_CONTROL_LOOP_MS);
    }

    SmartDriveTorque_Stop();
    MotorService_SafeRelease();
}
