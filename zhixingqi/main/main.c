/**
 * @file    main.c
 * @brief   ESP32-S3 ????? - ESP-NOW + ???? + PWM??? + ??? + OLED????
 *
 * ======================== ?????? ========================
 *
 *  1. ??????? (WiFi + ESP-NOW + PWM + ??? + OLED)
 *  2. ????????????????, ?????????????????
 *  3. ??????????????????????
 *  4. ?????: ???????/??? ?? ??????PWM ?? ????????? ?? OLED?????
 *
 * ======================== ????? ========================
 *
 *  espnow_protocol.h/c  - ESP-NOW??????? (????+?????)
 *  oled.h/c             - OLED SSD1306 ????
 *  oledfont.h           - ???
 *  main.c               - ?????? (?????)
 *
 * ======================== ??????? ========================
 *
 *  ??????           ????    ???                    ????????
 *  ------           ------    ----                    --------
 *  SPEED_MAX         200.0f   ???????              ??????????, PWM????????
 *  SERVO_DUTY_0      410      0??????               ??????0??????
 *  SERVO_DUTY_90     1229     90??????              ??????????
 *  SERVO_DUTY_180    2048     180??????             ??????180??????
 *  MOTOR_FREQ_HZ     1000     ???PWM???            ????????????????, ?????????????
 *  NO_DATA_TIMEOUT   3000     ??????(ms)           ??????????????????????
 *
 * ================================================================
 */

#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/ledc.h"
#include "esp_wifi.h"
#include "esp_now.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_system.h"
#include "nvs_flash.h"
#include "espnow_protocol.h"

#define ENABLE_OLED_DEBUG 0
#if ENABLE_OLED_DEBUG
#include "oled.h"
#endif

static const char *TAG = "receiver";

/* ======================== ESP-NOW ???? ======================== */
/* ?????MAC??? */
static const uint8_t peer_mac[6] = {0x28, 0x84, 0x85, 0x46, 0xC7, 0xA8};
static const uint8_t espnow_pmk[ESP_NOW_KEY_LEN] = {
    0x51, 0x52, 0x53, 0x2D, 0x45, 0x53, 0x50, 0x4E,
    0x4F, 0x57, 0x2D, 0x50, 0x4D, 0x4B, 0x30, 0x31
};
static const uint8_t espnow_lmk[ESP_NOW_KEY_LEN] = {
    0x51, 0x52, 0x53, 0x2D, 0x45, 0x53, 0x50, 0x4E,
    0x4F, 0x57, 0x2D, 0x4C, 0x4D, 0x4B, 0x30, 0x31
};

#define ESPNOW_CHANNEL       1

/* ======================== ??????? ======================== */
#define PIN_MOTOR_FWD     36       /* ??? PWM (BTS??: PWM>0 → ????) */
#define PIN_MOTOR_REV     35       /* ??? PWM (BTS??: PWM>0 → ????) */
#define PIN_SERVO         18       /* ??? PWM */

/* ======================== ??????? (???) ======================== */
#define SERVO_FREQ_HZ     50
#define SERVO_DUTY_0      410      /* 0?? ???? */
#define SERVO_DUTY_90     1229     /* 90?? ???? */
#define SERVO_DUTY_180    2048     /* 180?? ???? */

/* ======================== ?????? ======================== */
#define MOTOR_FREQ_HZ     25000
#define MOTOR_DUTY_RES    LEDC_TIMER_11_BIT
#define MOTOR_DUTY_MAX    2047.0f
#define MOTOR_FORWARD_COMMAND_MAX       150.0f
#define MOTOR_REVERSE_COMMAND_MAX        50.0f
#define MOTOR_START_DUTY_RATIO            0.17f
#define MOTOR_REVERSE_MAX_DUTY_RATIO      0.30f
#define MOTOR_COMMAND_DEADBAND            0.5f
#define MOTOR_DUTY_RISE_STEP             40U
#define MOTOR_DUTY_FALL_STEP             80U
#define STEER_MAX_DEG     40.0f
#define STEER_DIRECTION   (-1.0f)

#define NO_DATA_TIMEOUT   500
#define KEEPALIVE_INTERVAL_MS 500
#define HEALTH_LOG_INTERVAL_MS 5000
#define FAILURES_BEFORE_RECOVERY 5
#define TX_CALLBACK_TIMEOUT_MS 300

static volatile uint8_t  g_connected    = 0;

/* ???????? (volatile, ?????/???????) */
static volatile float    g_rx_speed     = 0.0f;
static volatile float    g_rx_angle     = 0.0f;
static volatile uint8_t  g_rx_data_flag = 0;
static volatile TickType_t g_last_data_tick = 0;

static volatile TickType_t g_last_keepalive_tick = 0;
static uint8_t g_keepalive_seq = 0;
static QueueHandle_t g_espnow_tx_queue = NULL;
static volatile uint32_t g_tx_queue_drops = 0;
static esp_reset_reason_t g_boot_reset_reason = ESP_RST_UNKNOWN;
static volatile uint8_t g_tx_pending = 0;
static volatile TickType_t g_tx_start_tick = 0;
static volatile uint8_t g_send_status_ready = 0;
static volatile esp_now_send_status_t g_last_send_status = ESP_NOW_SEND_FAIL;

/* ======================== OLED ?????? ======================== */
#if ENABLE_OLED_DEBUG
static volatile uint8_t  g_oled_phase   = 0;     /* 0=???, 1=?????? */
static volatile float    g_oled_speed   = 0.0f;  /* OLED???????? */
static volatile float    g_oled_angle   = 0.0f;  /* OLED??????? */

/**
 * @brief OLED???????????
 */
static void display_two_lines(const char *line1, const char *line2)
{
    /* ???? */
    for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 128; j++) {
            OLED_GRAM[j][i] = 0;
        }
    }
    OLED_ShowString(0, 0, (char *)line1, 16, 1);
    OLED_ShowString(0, 16, (char *)line2, 16, 1);
    OLED_Refresh();
}

/**
 * @brief OLED????????? (???+???)
 */
static void display_running(float speed, float angle)
{
    char buf[22];

    /* ???? */
    for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 128; j++) {
            OLED_GRAM[j][i] = 0;
        }
    }

    /* ?????: ??? */
    if (angle >= 0) {
        int int_part = (int)angle;
        int dec_part = (int)((angle - int_part) * 10.0f + 0.5f);
        if (dec_part >= 10) { dec_part = 0; int_part++; }
        snprintf(buf, sizeof(buf), "Angle: %d.%d", int_part, dec_part);
    } else {
        int int_part = (int)(-angle);
        int dec_part = (int)((-angle - int_part) * 10.0f + 0.5f);
        if (dec_part >= 10) { dec_part = 0; int_part++; }
        snprintf(buf, sizeof(buf), "Angle: -%d.%d", int_part, dec_part);
    }
    OLED_ShowString(0, 0, buf, 16, 1);

    /* ?????: ??? */
    int spd = (int)(speed + 0.5f);
    snprintf(buf, sizeof(buf), "Speed: %d", spd);
    OLED_ShowString(0, 16, buf, 16, 1);

    OLED_Refresh();
}

/* ======================== ESP-NOW ??? ======================== */

/**
 * @brief ?????? (WiFi??????????, ????????)
 *
 * ???????:
 *   HB_REQ ?? ????????, ???? HB_RSP
 *   DATA   ?? ???????/???????
 *   KEEPALIVE ?? ????(???????)
 */
#endif /* ENABLE_OLED_DEBUG */

static void on_data_sent(const esp_now_send_info_t *info,
                         esp_now_send_status_t status)
{
    (void)info;
    g_last_send_status = status;
    g_send_status_ready = 1;
    g_tx_pending = 0;
}

static void on_data_recv(const esp_now_recv_info_t *info, const uint8_t *data, int len)
{
    static uint8_t last_data_seq = 0;
    static bool data_seq_valid = false;

    if (info == NULL || data == NULL) return;
    if (memcmp(info->src_addr, peer_mac, sizeof(peer_mac)) != 0) return;
    if (len != PKT_LEN) return;

    const espnow_pkt_t *pkt = (const espnow_pkt_t *)data;
    if (!espnow_verify_pkt(pkt)) return;
    if (pkt->type < PKT_TYPE_HB_REQ || pkt->type > PKT_TYPE_KEEPALIVE) return;

    /* TickType_t is 32-bit and atomic on ESP32-S3. Unsigned subtraction also
       remains correct when the FreeRTOS tick counter wraps around. */
    TickType_t now = xTaskGetTickCount();

    /* ?????????????(??????????) */
    if (pkt->type == PKT_TYPE_HB_REQ) {
        data_seq_valid = false;
        /* ---- ????: ???????????, ??????? ---- */
        uint8_t challenge  = (uint8_t)(pkt->data1);
        uint8_t response   = challenge ^ HANDSHAKE_KEY;

        espnow_pkt_t rsp;
        espnow_build_pkt(&rsp, PKT_TYPE_HB_RSP, pkt->seq,
                         (float)response, (float)g_boot_reset_reason);
        if (g_espnow_tx_queue != NULL) {
            if (xQueueSend(g_espnow_tx_queue, &rsp, 0) != pdTRUE) {
                g_tx_queue_drops++;
            }
        }

        g_connected = 1;
        g_last_keepalive_tick = now;
#if ENABLE_OLED_DEBUG
        g_oled_phase = 1;
#endif

    } else if (pkt->type == PKT_TYPE_DATA) {
        if (data_seq_valid && !seq_is_newer(pkt->seq, last_data_seq)) return;
        last_data_seq = pkt->seq;
        data_seq_valid = true;
        /* ---- ????????: ?????????? ---- */
        g_rx_speed      = pkt->data1;
        g_rx_angle      = pkt->data2;
        g_rx_data_flag  = 1;
        g_connected = 1;   /* ?????????????????? */

    } else if (pkt->type == PKT_TYPE_KEEPALIVE) {
        /* ?????????keepalive???????? */
    }

    /* Every valid packet refreshes the link timeout exactly once. */
    g_last_data_tick = now;
}

/* ======================== WiFi + ESP-NOW ????? ======================== */

static void wifi_init_sta(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
    ESP_ERROR_CHECK(esp_wifi_set_max_tx_power(78));
    ESP_ERROR_CHECK(esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE));
}

static esp_err_t configure_controller_peer(void)
{
    esp_now_peer_info_t peer_info = {0};
    memcpy(peer_info.peer_addr, peer_mac, sizeof(peer_mac));
    peer_info.ifidx = WIFI_IF_STA;
    peer_info.channel = ESPNOW_CHANNEL;
    peer_info.encrypt = true;
    memcpy(peer_info.lmk, espnow_lmk, ESP_NOW_KEY_LEN);

    if (esp_now_is_peer_exist(peer_mac)) {
        return esp_now_mod_peer(&peer_info);
    }
    return esp_now_add_peer(&peer_info);
}

static esp_err_t start_espnow_stack(void)
{
    esp_err_t err = esp_now_init();
    if (err != ESP_OK) return err;

    err = esp_now_set_pmk(espnow_pmk);
    if (err == ESP_OK) err = esp_now_register_recv_cb(on_data_recv);
    if (err == ESP_OK) err = esp_now_register_send_cb(on_data_sent);
    if (err == ESP_OK) err = configure_controller_peer();
    if (err != ESP_OK) (void)esp_now_deinit();
    return err;
}

static bool recover_espnow_stack(void)
{
    g_tx_pending = 0;
    g_send_status_ready = 0;
    g_connected = 0;
    xQueueReset(g_espnow_tx_queue);

    esp_err_t deinit_err = esp_now_deinit();
    if (deinit_err != ESP_OK && deinit_err != ESP_ERR_ESPNOW_NOT_INIT) {
        ESP_LOGW(TAG, "ESP-NOW deinit during recovery failed: %s",
                 esp_err_to_name(deinit_err));
    }

    esp_err_t stop_err = esp_wifi_stop();
    bool wifi_stopped = (stop_err == ESP_OK);
    if (!wifi_stopped) {
        ESP_LOGW(TAG, "Wi-Fi stop during recovery failed: %s",
                 esp_err_to_name(stop_err));
    }

    vTaskDelay(pdMS_TO_TICKS(20));
    esp_err_t err = ESP_OK;
    if (wifi_stopped) err = esp_wifi_start();
    if (err == ESP_OK) err = esp_wifi_set_ps(WIFI_PS_NONE);
    if (err == ESP_OK) err = esp_wifi_set_max_tx_power(78);
    if (err == ESP_OK) err = esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);
    if (err == ESP_OK) err = start_espnow_stack();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "ESP-NOW full recovery failed: %s", esp_err_to_name(err));
        return false;
    }

    ESP_LOGW(TAG, "Wi-Fi and ESP-NOW stack fully rebuilt");
    return true;
}

static void espnow_init(void)
{
    g_espnow_tx_queue = xQueueCreate(4, sizeof(espnow_pkt_t));
    if (g_espnow_tx_queue == NULL) {
        ESP_LOGE(TAG, "Failed to create ESP-NOW transmit queue");
        abort();
    }

    ESP_ERROR_CHECK(start_espnow_stack());
}

/* ======================== PWM ????? ======================== */

/**
 * @brief ????? LEDC PWM (??? + ???)
 */
static void pwm_init(void)
{
    /* ---- ???????? ---- */
    ledc_timer_config_t motor_timer = {
        .speed_mode      = LEDC_LOW_SPEED_MODE,
        .duty_resolution = MOTOR_DUTY_RES,
        .timer_num       = LEDC_TIMER_0,
        .freq_hz         = MOTOR_FREQ_HZ,
        .clk_cfg         = LEDC_AUTO_CLK,
    };
    ledc_timer_config(&motor_timer);

    /* Forward motor PWM: GPIO36. */
    ledc_channel_config_t ch_fwd = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel    = LEDC_CHANNEL_0,
        .timer_sel  = LEDC_TIMER_0,
        .gpio_num   = PIN_MOTOR_FWD,
        .duty       = 0,
        .hpoint     = 0,
    };
    ledc_channel_config(&ch_fwd);

    /* Reverse motor PWM: GPIO35. */
    ledc_channel_config_t ch_rev = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel    = LEDC_CHANNEL_1,
        .timer_sel  = LEDC_TIMER_0,
        .gpio_num   = PIN_MOTOR_REV,
        .duty       = 0,
        .hpoint     = 0,
    };
    ledc_channel_config(&ch_rev);

    /* ---- ???????? (50Hz) ---- */
    ledc_timer_config_t servo_timer = {
        .speed_mode      = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LEDC_TIMER_14_BIT,
        .timer_num       = LEDC_TIMER_1,
        .freq_hz         = SERVO_FREQ_HZ,
        .clk_cfg         = LEDC_AUTO_CLK,
    };
    ledc_timer_config(&servo_timer);

    /* Steering servo PWM: GPIO18. */
    ledc_channel_config_t ch_s = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel    = LEDC_CHANNEL_2,
        .timer_sel  = LEDC_TIMER_1,
        .gpio_num   = PIN_SERVO,
        .duty       = SERVO_DUTY_90,
        .hpoint     = 0,
    };
    ledc_channel_config(&ch_s);
}

/* ======================== ??????? ======================== */

/**
 * @brief 设置电机速度 (支持正反转)
 *
 * BTS 驱动:
 *   Forward channel: CH0 / GPIO36
 *   Reverse channel: CH1 / GPIO35
 *
 * @param speed 速度值: 正数前进, 负数倒车, 0停止
 */
#if 0
static void motor_set_speed(float speed)
{
    uint32_t duty_fwd = 0;  /* 正转占空比 */
    uint32_t duty_rev = 0;  /* 反转占空比 */

    if (speed > 0.0f) {
        /* 前进: 正转引脚有PWM，占空比 = speed / 200 */
        float ratio = speed / SPEED_MAX;
        if (ratio > 1.0f) ratio = 1.0f;
        duty_fwd = (uint32_t)(ratio * MOTOR_DUTY_MAX);
    } else if (speed < 0.0f) {
        /* 倒车: 反转引脚有PWM，占空比 = |speed| / 200 (最大25%) */
        float ratio = (-speed) / SPEED_MAX;  /* -50 / 200 = 0.25 = 25% */
        if (ratio > 0.25f) ratio = 0.25f;   /* 限制最大25%占空比 */
        duty_rev = (uint32_t)(ratio * MOTOR_DUTY_MAX);
    }

    /* 设置正转通道 */
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, duty_fwd);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);

    /* 设置反转通道 */
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1, duty_rev);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1);
}

#endif

static uint32_t duty_slew(uint32_t current, uint32_t target)
{
    if (current < target) {
        uint32_t next = current + MOTOR_DUTY_RISE_STEP;
        return next > target ? target : next;
    }
    if (current > target) {
        uint32_t step = current - target;
        return step > MOTOR_DUTY_FALL_STEP
            ? current - MOTOR_DUTY_FALL_STEP
            : target;
    }
    return current;
}

static void motor_set_speed(float speed)
{
    static uint32_t duty_fwd = 0;
    static uint32_t duty_rev = 0;
    uint32_t target_fwd = 0;
    uint32_t target_rev = 0;

    if (speed > MOTOR_COMMAND_DEADBAND) {
        float command = speed / MOTOR_FORWARD_COMMAND_MAX;
        if (command > 1.0f) command = 1.0f;
        float ratio = MOTOR_START_DUTY_RATIO +
                      ((1.0f - MOTOR_START_DUTY_RATIO) * command);
        target_fwd = (uint32_t)(ratio * MOTOR_DUTY_MAX);
    } else if (speed < -MOTOR_COMMAND_DEADBAND) {
        float command = (-speed) / MOTOR_REVERSE_COMMAND_MAX;
        if (command > 1.0f) command = 1.0f;
        float ratio = MOTOR_START_DUTY_RATIO +
                      ((MOTOR_REVERSE_MAX_DUTY_RATIO - MOTOR_START_DUTY_RATIO) * command);
        target_rev = (uint32_t)(ratio * MOTOR_DUTY_MAX);
    }

    if (target_fwd > 0U) {
        duty_rev = 0U;
        duty_fwd = duty_slew(duty_fwd, target_fwd);
    } else if (target_rev > 0U) {
        duty_fwd = 0U;
        duty_rev = duty_slew(duty_rev, target_rev);
    } else {
        duty_fwd = 0U;
        duty_rev = 0U;
    }

    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, duty_fwd);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1, duty_rev);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1);
}

static void servo_set_angle(float steer_angle)
{
    if (steer_angle != steer_angle) steer_angle = 0.0f;
    if (steer_angle > STEER_MAX_DEG) steer_angle = STEER_MAX_DEG;
    if (steer_angle < -STEER_MAX_DEG) steer_angle = -STEER_MAX_DEG;

    float target = 90.0f + (STEER_DIRECTION * steer_angle);

    if (target > 180.0f) target = 180.0f;
    if (target < 0.0f)   target = 0.0f;

    uint32_t duty = SERVO_DUTY_0 +
        (uint32_t)((target / 180.0f) * (float)(SERVO_DUTY_180 - SERVO_DUTY_0));

    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_2, duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_2);
}

static void emergency_stop(void)
{
    motor_set_speed(0.0f);
    servo_set_angle(0.0f);
}

/* ======================== ?????? ======================== */

void app_main(void)
{
    g_boot_reset_reason = esp_reset_reason();
    ESP_LOGW(TAG, "Boot reset reason=%d (brownout=%d, task_wdt=%d, panic=%d)",
             (int)g_boot_reset_reason, (int)ESP_RST_BROWNOUT,
             (int)ESP_RST_TASK_WDT, (int)ESP_RST_PANIC);

    /* ????? */
    wifi_init_sta();

    espnow_init();
    pwm_init();

    /* ??????? */
    servo_set_angle(0.0f);

    /* ?????OLED */
#if ENABLE_OLED_DEBUG
    OLED_Init();
    OLED_Clear();
    display_two_lines("RX Waiting...", "for Handshake");
#endif

    ESP_LOGI(TAG, "Receiver ready, waiting for handshake...");

    /* ==================== ????? ==================== */
#if ENABLE_OLED_DEBUG
    uint8_t oled_update_tick = 0;
#endif
    TickType_t last_health_log_tick = xTaskGetTickCount();
    uint8_t consecutive_send_failures = 0;

    while (1) {
        bool force_radio_recovery = false;
        TickType_t loop_now = xTaskGetTickCount();
        if (g_tx_pending &&
            (loop_now - g_tx_start_tick) >=
                pdMS_TO_TICKS(TX_CALLBACK_TIMEOUT_MS)) {
            g_tx_pending = 0;
            force_radio_recovery = true;
            ESP_LOGW(TAG, "ESP-NOW send callback timeout");
        }

        if (g_send_status_ready) {
            esp_now_send_status_t status = g_last_send_status;
            g_send_status_ready = 0;
            if (status == ESP_NOW_SEND_SUCCESS) {
                consecutive_send_failures = 0;
            } else if (consecutive_send_failures < UINT8_MAX) {
                consecutive_send_failures++;
            }
        }

        if (force_radio_recovery ||
            consecutive_send_failures >= FAILURES_BEFORE_RECOVERY) {
            consecutive_send_failures = 0;
            emergency_stop();
            ESP_LOGW(TAG, "Repeated ESP-NOW send failures; rebuilding radio link");
            (void)recover_espnow_stack();
        }

        espnow_pkt_t queued_tx;
        if (!g_tx_pending &&
            xQueueReceive(g_espnow_tx_queue, &queued_tx, 0) == pdTRUE) {
            /* Set before esp_now_send() to avoid racing a fast callback. */
            g_tx_start_tick = xTaskGetTickCount();
            g_tx_pending = 1;
            esp_err_t send_err = esp_now_send(peer_mac,
                                              (uint8_t *)&queued_tx,
                                              PKT_LEN);
            if (send_err != ESP_OK) {
                g_tx_pending = 0;
                if (consecutive_send_failures < UINT8_MAX) {
                    consecutive_send_failures++;
                }
                ESP_LOGW(TAG, "esp_now_send failed: %s",
                         esp_err_to_name(send_err));
            }
        }

        /* ????????? */
        if (g_connected) {
            TickType_t now = xTaskGetTickCount();
            TickType_t elapsed_ticks = now - g_last_data_tick;

            if (g_last_data_tick != 0 &&
                elapsed_ticks > pdMS_TO_TICKS(NO_DATA_TIMEOUT)) {
                /* ???: ????? */
                emergency_stop();
                g_connected = 0;
#if ENABLE_OLED_DEBUG
                g_oled_phase = 0;
#endif
                ESP_LOGW(TAG, "Data timeout, motors stopped (elapsed=%lu ms)",
                         (unsigned long)pdTICKS_TO_MS(elapsed_ticks));
#if ENABLE_OLED_DEBUG
                display_two_lines("DISCONNECTED", "Timeout!");
#endif
            }
        }

        /* ???????? */
        if (g_connected) {
            TickType_t now_ka = xTaskGetTickCount();
            if ((now_ka - g_last_keepalive_tick) >=
                pdMS_TO_TICKS(KEEPALIVE_INTERVAL_MS)) {
                g_last_keepalive_tick = now_ka;
                espnow_pkt_t ka;
                uint32_t free_heap = esp_get_free_heap_size();
                UBaseType_t stack_min = uxTaskGetStackHighWaterMark(NULL);
                espnow_build_pkt(&ka, PKT_TYPE_KEEPALIVE, g_keepalive_seq++,
                                 (float)free_heap, (float)stack_min);
                if (xQueueSend(g_espnow_tx_queue, &ka, 0) != pdTRUE) {
                    g_tx_queue_drops++;
                }
            }
        }

        TickType_t health_now = xTaskGetTickCount();
        if ((health_now - last_health_log_tick) >=
            pdMS_TO_TICKS(HEALTH_LOG_INTERVAL_MS)) {
            last_health_log_tick = health_now;
            ESP_LOGI(TAG,
                     "HEALTH heap=%lu stack_min=%lu queue=%lu drops=%lu connected=%u",
                     (unsigned long)esp_get_free_heap_size(),
                     (unsigned long)uxTaskGetStackHighWaterMark(NULL),
                     (unsigned long)uxQueueMessagesWaiting(g_espnow_tx_queue),
                     (unsigned long)g_tx_queue_drops,
                     (unsigned)g_connected);
        }

        /* ??????????????? */
        if (g_rx_data_flag) {
            g_rx_data_flag = 0;

            float speed = g_rx_speed;
            float angle = g_rx_angle;

            /* ?????????? */
            motor_set_speed(speed);
            servo_set_angle(angle);

            /* ????OLED??????? */
#if ENABLE_OLED_DEBUG
            g_oled_speed = speed;
            g_oled_angle = angle;
#endif
        }

        /* ?200ms???????OLED???(????I2C???????CPU) */
#if ENABLE_OLED_DEBUG
        oled_update_tick++;
        if (oled_update_tick >= 10) {  /* 10 * 20ms = 200ms */
            oled_update_tick = 0;

            if (g_connected) {
                /* ??????: ????????? */
                display_running(g_oled_speed, g_oled_angle);
            } else if (g_oled_phase == 0) {
                /* ??????: ???????? */
                display_two_lines("RX Waiting...", "for Handshake");
            }
        }

#endif

        vTaskDelay(pdMS_TO_TICKS(20));
    }
}
