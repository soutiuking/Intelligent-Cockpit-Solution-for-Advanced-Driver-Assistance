/*
 * 方向盘面板的四路共阴极 LED 状态输出。
 * 共阴极接法下 GPIO 输出高电平表示点亮，低电平表示熄灭。
 */
#include "panel_io.h"

#include "driver/gpio.h"
#include "esp_timer.h"

/* 保留本地状态值，避免 LED 模块依赖 UDP 协议头，启动早期也可以独立工作。 */
#define STATE_WAIT_WEB      2U
#define STATE_WAIT_LOCAL    3U
#define STATE_WAIT_READY    4U
#define STATE_STARTING      5U
#define STATE_ACTIVE        6U
#define STATE_ESTOP         8U
#define STATE_TIMEOUT      10U
#define STATE_REJECTED      9U

void panel_io_init(void)
{
    gpio_config_t config = {
        .pin_bit_mask = (1ULL << PANEL_LED_SYSTEM) |
                        (1ULL << PANEL_LED_LINK) |
                        (1ULL << PANEL_LED_ASSIST) |
                        (1ULL << PANEL_LED_FAULT),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    /* 上电先关闭全部指示灯，待主循环根据真实状态更新。 */
    (void)gpio_config(&config);
    gpio_set_level(PANEL_LED_SYSTEM, 0);
    gpio_set_level(PANEL_LED_LINK, 0);
    gpio_set_level(PANEL_LED_ASSIST, 0);
    gpio_set_level(PANEL_LED_FAULT, 0);
}

void panel_io_update(bool wifi_connected, uint8_t remote_state,
                     bool status_fresh, bool remote_enabled,
                     bool motor_ready, bool emergency)
{
    gpio_set_level(PANEL_LED_SYSTEM, motor_ready ? 1 : 0);

    /* 联网但尚未收到有效状态时慢闪，状态链路正常后常亮。 */
    bool slow_blink = ((esp_timer_get_time() / 500000) & 1) != 0;
    gpio_set_level(PANEL_LED_LINK,
                   status_fresh || (wifi_connected && slow_blink) ? 1 : 0);

    /* 等待双端确认时闪烁，已经进入智能驾驶时常亮。 */
    bool waiting = remote_state == STATE_WAIT_WEB ||
                   remote_state == STATE_WAIT_LOCAL ||
                   remote_state == STATE_WAIT_READY ||
                   remote_state == STATE_STARTING;
    bool fast_blink = ((esp_timer_get_time() / 250000) & 1) != 0;
    gpio_set_level(PANEL_LED_ASSIST,
                   status_fresh &&
                   ((remote_state == STATE_ACTIVE && remote_enabled) ||
                    (waiting && fast_blink)) ? 1 : 0);

    /* 电机未就绪、急停、链路超时或远端故障时点亮故障灯。 */
    bool timeout = !status_fresh && wifi_connected;
    bool remote_fault = remote_state == STATE_ESTOP ||
                        remote_state == STATE_TIMEOUT ||
                        remote_state == STATE_REJECTED ||
                        (remote_state == STATE_ACTIVE && !remote_enabled);
    gpio_set_level(PANEL_LED_FAULT,
                   (!motor_ready || emergency || timeout || remote_fault) ? 1 : 0);
}
