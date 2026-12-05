/**
 * ESP32-S3 外部智能驾驶意图控制器。
 *
 * 本模块连接 ESP8266 热点，只发送经过校验的 UDP 意图帧；不包含小车地址，
 * 也不直接实现 ESP8266 与主方向盘之间的 UART CONTROL 协议。
 */

#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "lwip/inet.h"
#include "lwip/sockets.h"
#include "nvs_flash.h"
#include "controller_config.h"
#include "intent_protocol.h"
#include "speed_ctrl.h"
#include "angle_ctrl.h"
#include "panel_io.h"
#include "oled.h"

static const char *TAG = "udp_intent_ctrl";

#define INTENT_INTERVAL_MS  20
#define STATUS_TIMEOUT_MS   1200
#define DISPLAY_INTERVAL_MS 100
#define RELEASE_HOLD_MS     3000

static volatile uint8_t g_wifi_connected;
static int g_udp_socket = -1;
static struct sockaddr_in g_esp8266_addr;
static ctrl_status_frame_t g_status;
static uint8_t g_have_status;
static uint16_t g_last_status_seq;
static int64_t g_last_status_time;
static int64_t g_last_send_time;
static int64_t g_last_display_time;
static int64_t g_both_pressed_since;
static uint16_t g_sequence;
static uint16_t g_session;
static uint8_t g_request_latched;
static uint8_t g_controls_armed;
static uint8_t g_remote_active_previous;
static uint8_t g_last_gear;
static uint8_t g_last_speed;
static int8_t g_last_angle;

/* 128x32 OLED：8 像素状态栏 + 24 像素主内容区。 */
static void display_clear_buffer(void)
{
    for (int page = 0; page < 4; ++page) {
        for (int col = 0; col < 128; ++col) OLED_GRAM[col][page] = 0;
    }
}

static void display_fill_rect(uint8_t x, uint8_t y, uint8_t width, uint8_t height)
{
    uint16_t x_end = (uint16_t)x + width;
    uint16_t y_end = (uint16_t)y + height;
    if (x_end > 128U) x_end = 128U;
    if (y_end > 32U) y_end = 32U;
    for (uint16_t px = x; px < x_end; ++px) {
        for (uint16_t py = y; py < y_end; ++py) OLED_DrawPoint(px, py, 1);
    }
}

static void display_center_string(uint8_t left, uint8_t width, uint8_t y,
                                  const char *text, uint8_t size)
{
    size_t length = strlen(text);
    uint8_t char_width = size == 8U ? 6U : (uint8_t)(size / 2U);
    size_t pixel_width = length * char_width;
    uint8_t x = left;
    if (pixel_width < width) x = (uint8_t)(left + (width - pixel_width) / 2U);
    OLED_ShowString(x, y, text, size, 1);
}

static char display_net_mark(bool wifi_connected, bool status_fresh)
{
    if (status_fresh) return '+';
    return wifi_connected ? '?' : '-';
}

static void display_status_bar(const char *state, bool status_fresh)
{
    char header[24];
    snprintf(header, sizeof(header), "%-8.8s S%c N%c", state,
             angle_ctrl_ready() ? '+' : '-',
             display_net_mark(g_wifi_connected, status_fresh));
    display_fill_rect(0, 0, 128, 8);
    OLED_ShowString(2, 0, header, 8, 0);
}

static void display_message(const char *state, const char *title, const char *hint,
                            bool status_fresh)
{
    display_clear_buffer();
    display_status_bar(state, status_fresh);
    display_center_string(0, 128, 8, title, 16);
    display_center_string(0, 128, 24, hint, 8);
    OLED_Refresh();
}

static void display_own_mac(const uint8_t *mac)
{
    char mac_line[24];
    snprintf(mac_line, sizeof(mac_line), "MAC %02X:%02X:%02X:%02X:%02X:%02X",
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    display_clear_buffer();
    display_status_bar("BOOT", false);
    display_center_string(0, 128, 10, "SMART DRIVE CTRL", 8);
    display_center_string(0, 128, 22, mac_line, 8);
    OLED_Refresh();
}

static const char *gear_text(uint8_t gear)
{
    return gear == 2 ? "D" : (gear == 1 ? "R" : "N");
}

static void display_speed_angle(const char *state, bool status_fresh,
                                bool actual_speed_valid)
{
    char value[12];

    display_clear_buffer();
    display_status_bar(state, status_fresh);
    OLED_ShowString(4, 8, "SPEED T/A", 8, 1);
    OLED_ShowString(84, 8, "ANGLE", 8, 1);
    for (uint8_t y = 9; y < 32; ++y) OLED_DrawPoint(69, y, 1);

    if (actual_speed_valid) {
        snprintf(value, sizeof(value), "%s%02u/%02u", gear_text(g_last_gear),
                 g_last_speed, g_status.actual_speed);
    } else {
        snprintf(value, sizeof(value), "%s%02u/--", gear_text(g_last_gear),
                 g_last_speed);
    }
    display_center_string(0, 68, 16, value, 16);
    snprintf(value, sizeof(value), "%+3d", (int)g_last_angle);
    display_center_string(71, 57, 16, value, 16);
    OLED_Refresh();
}

static void display_active_intent(int64_t now, bool status_fresh)
{
    char value[12];
    /* 同时按下加速和减速键保持 3 秒，作为释放智能驾驶的兼容操作。 */
    if (g_both_pressed_since != 0) {
        unsigned held_seconds = (unsigned)((now - g_both_pressed_since) / 1000000) + 1U;
        if (held_seconds > RELEASE_HOLD_MS / 1000) held_seconds = RELEASE_HOLD_MS / 1000;
        snprintf(value, sizeof(value), "HOLD %u/3", held_seconds);
        display_message("RELEASE", value, "BOTH KEYS: MANUAL", status_fresh);
        return;
    }

    display_speed_angle("AUTO", status_fresh, status_fresh);
}

static void display_idle_intent(bool status_fresh)
{
    char title[17];
    snprintf(title, sizeof(title), "READY A%+d", (int)g_last_angle);
    display_message("READY", title, "GPIO37: TAKEOVER", status_fresh);
}

static void display_local_intent(void)
{
    display_speed_angle("LOCAL", false, false);
}

static void display_remote_state(int64_t now)
{
    bool status_fresh = g_have_status &&
                        (now - g_last_status_time) / 1000 <= STATUS_TIMEOUT_MS;
    bool motor_ready = angle_ctrl_ready();
    bool emergency = speed_ctrl_emergency_pressed();
    /* OLED 和 LED 共用同一份远端状态快照，避免两套状态显示不一致。 */
    panel_io_update(g_wifi_connected, g_have_status ? g_status.state : 0U,
                    status_fresh,
                    status_fresh && (g_status.flags & CTRL_STATUS_ENABLED) != 0,
                    motor_ready, emergency);
    if (emergency) {
        display_message("E-STOP", "EMERGENCY", "RELEASE GPIO0", status_fresh);
        return;
    }
    if (!motor_ready) {
        display_message("FAULT", angle_ctrl_error_text(), "CHECK MOTOR/UART", status_fresh);
        return;
    }
    if (!g_wifi_connected) {
        display_local_intent();
        return;
    }
    if (g_udp_socket < 0) {
        display_message("FAULT", "UDP ERROR", "OUTPUT DISABLED", false);
        return;
    }
    if (!status_fresh) {
        display_local_intent();
        return;
    }

    switch (g_status.state) {
    case CTRL_REMOTE_NOT_SELECTED:
        display_message("MANUAL", "SELECT EXT", "ESP8266 WEB PAGE", status_fresh);
        break;
    case CTRL_REMOTE_IDLE:
        if (g_request_latched) {
            display_message("REQUEST", "REQUESTED", "WAIT FOR ESP8266", status_fresh);
        } else {
            display_idle_intent(status_fresh);
        }
        break;
    case CTRL_REMOTE_WAIT_WEB:
        display_message("WAIT WEB", "WEB CONFIRM", "SAFETY CHECK", status_fresh);
        break;
    case CTRL_REMOTE_WAIT_LOCAL:
        display_message("WAIT LOCAL", "PRESS GPIO37", "LOCAL CONFIRM", status_fresh);
        break;
    case CTRL_REMOTE_WAIT_READY:
        display_message("WAIT READY", "CONFIRMED", "CONTROLLER READY", status_fresh);
        break;
    case CTRL_REMOTE_STARTING:
        display_message("STARTING", "STARTING", "WAIT FIRST ACK", status_fresh);
        break;
    case CTRL_REMOTE_ACTIVE:
        if ((g_status.flags & CTRL_STATUS_ENABLED) != 0) {
            display_active_intent(now, status_fresh);
        } else {
            display_message("FAULT", "CTRL DISABLED", "WAIT STATUS", status_fresh);
        }
        break;
    case CTRL_REMOTE_RELEASED:
        display_message("RELEASED", "MANUAL", "GPIO37: TAKEOVER", status_fresh);
        break;
    case CTRL_REMOTE_ESTOP:
        display_message("E-STOP", "EMERGENCY", "WEB RESET + GPIO", status_fresh);
        break;
    case CTRL_REMOTE_TIMEOUT:
        display_message("TIMEOUT", "INPUT LOST", "REQUEST AGAIN", status_fresh);
        break;
    default:
        display_message("REJECTED", "REJECTED", "CHECK WEB EVENT", status_fresh);
        break;
    }
}

static void wifi_event_handler(void *arg, esp_event_base_t event_base,
                               int32_t event_id, void *event_data)
{
    (void)arg;
    (void)event_data;
    /* 断开后自动重连；网络状态只影响意图发送，不改变电机本地回中安全逻辑。 */
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        g_wifi_connected = 1;
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        g_wifi_connected = 0;
        esp_wifi_connect();
    }
}

static void wifi_init_controller(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ESP_ERROR_CHECK(nvs_flash_init());
    } else {
        ESP_ERROR_CHECK(ret);
    }

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    if (!esp_netif_create_default_wifi_sta()) ESP_ERROR_CHECK(ESP_ERR_NO_MEM);

    wifi_init_config_t init_cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&init_cfg));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_event_handler, NULL, NULL));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        IP_EVENT, IP_EVENT_STA_GOT_IP, wifi_event_handler, NULL, NULL));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));

    wifi_config_t wifi_cfg = {0};
    strncpy((char *)wifi_cfg.sta.ssid, CONTROLLER_WIFI_SSID, sizeof(wifi_cfg.sta.ssid) - 1);
    strncpy((char *)wifi_cfg.sta.password, CONTROLLER_WIFI_PASSWORD, sizeof(wifi_cfg.sta.password) - 1);
    wifi_cfg.sta.threshold.authmode = WIFI_AUTH_WPA2_PSK;
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_cfg));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
}

static int udp_init(void)
{
    int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
    if (sock < 0) return -1;

    struct sockaddr_in local = {0};
    local.sin_family = AF_INET;
    local.sin_port = htons(CONTROLLER_UDP_PORT);
    local.sin_addr.s_addr = htonl(INADDR_ANY);
    if (bind(sock, (struct sockaddr *)&local, sizeof(local)) < 0) {
        close(sock);
        return -1;
    }
    int flags = fcntl(sock, F_GETFL, 0);
    if (flags >= 0) fcntl(sock, F_SETFL, flags | O_NONBLOCK);

    memset(&g_esp8266_addr, 0, sizeof(g_esp8266_addr));
    g_esp8266_addr.sin_family = AF_INET;
    g_esp8266_addr.sin_port = htons(ESP8266_UDP_PORT);
    g_esp8266_addr.sin_addr.s_addr = inet_addr(ESP8266_CONTROL_IP);
    return sock;
}

static void poll_udp_status(void)
{
    if (g_udp_socket < 0) return;
    /* 每轮最多处理 4 帧，防止网络突发占用实时控制循环。 */
    for (uint8_t handled = 0; handled < 4; ++handled) {
        ctrl_status_frame_t incoming;
        struct sockaddr_in from = {0};
        socklen_t from_length = sizeof(from);
        ssize_t received = recvfrom(g_udp_socket, &incoming, sizeof(incoming), 0,
                                    (struct sockaddr *)&from, &from_length);
        if (received < 0) {
            if (errno != EAGAIN && errno != EWOULDBLOCK) ESP_LOGW(TAG, "UDP receive error: %d", errno);
            return;
        }
        if (received != sizeof(incoming) ||
            from.sin_addr.s_addr != g_esp8266_addr.sin_addr.s_addr ||
            ntohs(from.sin_port) != ESP8266_UDP_PORT ||
            !intent_verify_status(&incoming) || incoming.echo_session != g_session) continue;

        if (!g_have_status || intent_seq_newer(incoming.sequence, g_last_status_seq)) {
            g_status = incoming;
            g_last_status_seq = incoming.sequence;
            g_have_status = 1;
            g_last_status_time = esp_timer_get_time();
            if (incoming.state == CTRL_REMOTE_RELEASED || incoming.state == CTRL_REMOTE_ESTOP) {
                g_request_latched = 0;
                g_controls_armed = 0;
                speed_ctrl_stop();
            }
        }
    }
}

static void sample_intent(int64_t now, float dt_seconds,
                          uint8_t *flags, uint8_t *gear,
                          uint8_t *speed, int8_t *angle)
{
    /* 数据流：按键 -> 目标速度，电机编码器 -> 目标角度，最后封装为 UDP 意图帧。 */
    uint8_t throttle = 0, brake = 0, emergency = 0;
    speed_ctrl_read_inputs(&throttle, &brake, &emergency);
    float signed_speed = speed_ctrl_update(dt_seconds);
    bool request_event = speed_ctrl_take_request_event();
    bool release_event = speed_ctrl_take_release_event();
    uint8_t status_fresh = g_wifi_connected && g_have_status &&
                           (now - g_last_status_time) / 1000 <= STATUS_TIMEOUT_MS;
    uint8_t remote_active = status_fresh && g_status.state == CTRL_REMOTE_ACTIVE &&
                            (g_status.flags & CTRL_STATUS_ENABLED) != 0;
    /* 离线时保留本地速度预览，但首次进入远端控制时必须从零速开始。 */
    if (remote_active && !g_remote_active_previous) {
        speed_ctrl_stop();
        signed_speed = 0.0f;
    }
    g_remote_active_previous = remote_active;

    if (status_fresh && !throttle && !brake && !emergency) g_controls_armed = 1;
    if (status_fresh && (request_event || (g_controls_armed && (throttle ^ brake)))) {
        g_request_latched = 1;
        g_controls_armed = 0;
    }

    *flags = g_request_latched ? CTRL_INTENT_REQUEST : 0;
    if (!status_fresh) {
        uint8_t remote_was_busy = g_have_status &&
            (g_status.state == CTRL_REMOTE_WAIT_WEB || g_status.state == CTRL_REMOTE_WAIT_LOCAL ||
             g_status.state == CTRL_REMOTE_WAIT_READY || g_status.state == CTRL_REMOTE_STARTING ||
             g_status.state == CTRL_REMOTE_ACTIVE);
        g_request_latched = 0;
        g_controls_armed = 0;
        *flags = remote_was_busy ? CTRL_INTENT_RELEASE : 0;
    }
    if (release_event) {
        speed_ctrl_stop();
        signed_speed = 0.0f;
        g_request_latched = 0;
        g_controls_armed = 0;
        *flags = CTRL_INTENT_RELEASE;
        g_both_pressed_since = 0;
    } else if (emergency) {
        speed_ctrl_stop();
        signed_speed = 0.0f;
        g_request_latched = 0;
        g_controls_armed = 0;
        *flags = CTRL_INTENT_ESTOP;
        g_both_pressed_since = 0;
    } else if (remote_active && throttle && brake) {
        speed_ctrl_stop();
        signed_speed = 0.0f;
        if (g_both_pressed_since == 0) g_both_pressed_since = now;
        if ((now - g_both_pressed_since) / 1000 >= RELEASE_HOLD_MS) {
            g_request_latched = 0;
            g_controls_armed = 0;
            *flags = CTRL_INTENT_RELEASE;
        }
    } else {
        g_both_pressed_since = 0;
    }

    /* 远端未激活时本地值只用于显示，不进入电机速度增益或 UDP 控制输出。 */
    float output_speed = remote_active ? signed_speed : 0.0f;

    /* 急停时卸载并失能电机；正常情况下每 20 ms 执行一次回中控制。 */
    if (emergency) angle_ctrl_stop();
    else angle_ctrl_service(output_speed);

    if (signed_speed > 0.5f) {
        g_last_gear = 2;
        g_last_speed = (uint8_t)(signed_speed + 0.5f);
    } else if (signed_speed < -0.5f) {
        g_last_gear = 1;
        g_last_speed = (uint8_t)(-signed_speed + 0.5f);
    } else {
        g_last_gear = 0;
        g_last_speed = 0;
    }

    if (output_speed > 0.5f) {
        *gear = 2;
        *speed = (uint8_t)(output_speed + 0.5f);
    } else if (output_speed < -0.5f) {
        *gear = 1;
        *speed = (uint8_t)(-output_speed + 0.5f);
    } else {
        *gear = 0;
        *speed = 0;
    }

    float angle_value = angle_ctrl_read();
    if (angle_value > 45.0f) angle_value = 45.0f;
    if (angle_value < -45.0f) angle_value = -45.0f;
    *angle = (int8_t)(angle_value >= 0.0f ? angle_value + 0.5f : angle_value - 0.5f);
}

static void send_intent(int64_t now)
{
    /* 即使 Wi-Fi 暂时断开，也先运行本地电机回中，再决定是否发送网络帧。 */
    float dt_seconds = g_last_send_time == 0 ? 0.05f : (float)(now - g_last_send_time) / 1000000.0f;
    g_last_send_time = now;

    uint8_t flags, gear, speed;
    int8_t angle;
    sample_intent(now, dt_seconds, &flags, &gear, &speed, &angle);
    g_last_angle = angle;

    if (!g_wifi_connected || g_udp_socket < 0) return;
    ctrl_intent_frame_t intent;
    intent_build(&intent, g_sequence++, g_session, flags, gear, speed,
                 angle, (uint16_t)((now / 10000) & 0xFFFFU));
    ssize_t sent = sendto(g_udp_socket, &intent, sizeof(intent), 0,
                          (struct sockaddr *)&g_esp8266_addr, sizeof(g_esp8266_addr));
    if (sent != sizeof(intent)) ESP_LOGW(TAG, "UDP intent send failed: %d", errno);
}

void app_main(void)
{
    /* 初始化顺序：OLED/面板 -> 按键 -> 电机安全门 -> Wi-Fi/UDP。 */
    OLED_Init();
    /* 模拟端屏幕安装方向与主方向盘端一致，统一旋转 180 度。 */
    OLED_DisplayTurn(1U);
    OLED_Clear();
    panel_io_init();
    speed_ctrl_init();
    display_message("BOOT", "SELF TEST", "MOTOR CALIBRATE", false);
    if (!angle_ctrl_init()) {
        ESP_LOGE(TAG, "force-feedback motor initialization failed");
    }
    wifi_init_controller();
    g_udp_socket = udp_init();

    uint8_t own_mac[6] = {0};
    ESP_ERROR_CHECK(esp_read_mac(own_mac, ESP_MAC_WIFI_STA));
    g_session = (uint16_t)esp_random();
    if (g_session == 0) g_session = 1;
    g_sequence = 1;
    ESP_LOGI(TAG, "Controller STA MAC: %02X:%02X:%02X:%02X:%02X:%02X",
             own_mac[0], own_mac[1], own_mac[2], own_mac[3], own_mac[4], own_mac[5]);
    display_own_mac(own_mac);
    vTaskDelay(pdMS_TO_TICKS(1800));

    g_last_send_time = esp_timer_get_time();
    for (;;) {
        int64_t now = esp_timer_get_time();
        poll_udp_status();
        if ((now - g_last_send_time) / 1000 >= INTENT_INTERVAL_MS) send_intent(now);
        if ((now - g_last_display_time) / 1000 >= DISPLAY_INTERVAL_MS) {
            g_last_display_time = now;
            display_remote_state(now);
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}
