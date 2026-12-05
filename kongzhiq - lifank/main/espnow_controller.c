/**
 * @file    espnow_controller.c
 * @brief   控制端到阿克曼车辆执行端的 ESP-NOW 加密单播链路。
 *
 * 数据来源：DriveData_GetFresh() 提供人驾/辅助驾驶生成的带符号车速和前轮转角；
 * 数据去向：本模块限幅、封装并周期发送到固定车辆 MAC。车辆回传的握手和健康数据
 * 用于更新链路状态，再送往 OLED。回调只记录轻量状态，重连和周期调度放在任务中，
 * 避免在 Wi-Fi 系统回调上下文执行阻塞操作。
 */

#include "espnow_controller.h"

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "drive_data.h"
#include "display_mgr.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_now.h"
#include "esp_random.h"
#include "esp_wifi.h"
#include "espnow_protocol.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"

static const char *TAG = "espnow_ctrl";

static const uint8_t s_vehicle_mac[ESP_NOW_ETH_ALEN] = {
    0xE0, 0x72, 0xA1, 0xD3, 0x29, 0x84
};
static const uint8_t s_pmk[ESP_NOW_KEY_LEN] = {
    0x51, 0x52, 0x53, 0x2D, 0x45, 0x53, 0x50, 0x4E,
    0x4F, 0x57, 0x2D, 0x50, 0x4D, 0x4B, 0x30, 0x31
};
static const uint8_t s_lmk[ESP_NOW_KEY_LEN] = {
    0x51, 0x52, 0x53, 0x2D, 0x45, 0x53, 0x50, 0x4E,
    0x4F, 0x57, 0x2D, 0x4C, 0x4D, 0x4B, 0x30, 0x31
};

#define ESPNOW_CHANNEL             1U
#define DATA_PERIOD_MS            50U
#define HANDSHAKE_PERIOD_MS      500U
#define LINK_TIMEOUT_MS         2000U
#define TX_STUCK_TIMEOUT_MS       250U
#define DRIVE_DATA_MAX_AGE_MS     300U
#define FAILURES_BEFORE_RECOVERY    5U
#define STEER_LIMIT_DEG          40.0f
#define SPEED_FORWARD_LIMIT     150.0f
#define SPEED_REVERSE_LIMIT     -50.0f

/* 下列 volatile 变量由 Wi-Fi 回调写、ESP-NOW 任务读。volatile 保证每次重新取值，
   但不提供复合操作原子性，因此回调只做单字段赋值，复杂状态迁移由任务完成。 */
static volatile bool s_connected = false;          /**< 握手及保活均有效时置位，供业务查询。 */
static volatile bool s_handshake_ok = false;       /**< 正确挑战应答已到达，任务据此进入数据态。 */
static volatile bool s_tx_pending = false;         /**< 已提交发送且尚未收到发送完成回调。 */
static volatile bool s_send_status_ready = false;  /**< s_last_send_status 有新的回调结果可消费。 */
static volatile esp_now_send_status_t s_last_send_status = ESP_NOW_SEND_FAIL;
static volatile TickType_t s_last_rx_tick = 0;      /**< 来源：合法回包；去向：链路超时判断。 */
static volatile TickType_t s_tx_start_tick = 0;     /**< 来源：发包时刻；去向：回调卡死检测。 */
static volatile uint8_t s_pending_hb_seq = 0;       /**< 最近握手序号，用于匹配应答而非旧包。 */
static volatile uint8_t s_pending_challenge = 0;    /**< 随机挑战值，用于验证应答来自持钥对端。 */
static volatile uint32_t s_vehicle_free_heap = 0;
static volatile uint32_t s_vehicle_stack_min = 0;
static volatile uint32_t s_vehicle_reset_reason = 0;
static uint8_t s_data_seq = 0;

bool ControllerEspNow_IsConnected(void)
{
    return s_connected;
}

static float clamp_float(float value, float min_value, float max_value)
{
    if (value < min_value) return min_value;
    if (value > max_value) return max_value;
    return value;
}

static void on_data_sent(const esp_now_send_info_t *info,
                         esp_now_send_status_t status)
{
    (void)info;
    s_last_send_status = status;
    s_send_status_ready = true;
    s_tx_pending = false;
}

static void on_data_recv(const esp_now_recv_info_t *info,
                         const uint8_t *data,
                         int len)
{
    /* 按“指针/长度 -> 来源 MAC -> CRC/版本 -> 类型”顺序逐层拒绝异常数据，只有完全
       可信的帧才更新在线时间，避免噪声或其他 ESP-NOW 节点维持虚假在线状态。 */
    if (info == NULL || data == NULL || len != (int)PKT_LEN) return;
    if (memcmp(info->src_addr, s_vehicle_mac, ESP_NOW_ETH_ALEN) != 0) return;

    const espnow_pkt_t *pkt = (const espnow_pkt_t *)data;
    if (!espnow_verify_pkt(pkt)) return;
    if (pkt->type < PKT_TYPE_HB_REQ || pkt->type > PKT_TYPE_KEEPALIVE) return;

    if (pkt->type == PKT_TYPE_HB_RSP && pkt->seq == s_pending_hb_seq) {
        uint8_t response = (uint8_t)pkt->data1;
        if (response == (uint8_t)(s_pending_challenge ^ HANDSHAKE_KEY)) {
            s_last_rx_tick = xTaskGetTickCount();
            if (pkt->data2 >= 0.0f) {
                s_vehicle_reset_reason = (uint32_t)pkt->data2;
            }
            s_handshake_ok = true;
        }
    } else if (pkt->type == PKT_TYPE_KEEPALIVE) {
        s_last_rx_tick = xTaskGetTickCount();
        if (pkt->data1 >= 0.0f) s_vehicle_free_heap = (uint32_t)pkt->data1;
        if (pkt->data2 >= 0.0f) s_vehicle_stack_min = (uint32_t)pkt->data2;
    }
}

static bool send_packet(const espnow_pkt_t *pkt)
{
    TickType_t now = xTaskGetTickCount();
    if (s_tx_pending) {
        if ((now - s_tx_start_tick) < pdMS_TO_TICKS(TX_STUCK_TIMEOUT_MS)) {
            return false;
        }
        s_tx_pending = false;
        s_last_send_status = ESP_NOW_SEND_FAIL;
        s_send_status_ready = true;
        ESP_LOGW(TAG, "ESP-NOW send callback timeout");
        return false;
    }

    /* Mark pending before calling ESP-NOW so a very fast send callback cannot
       clear the flag and then have it incorrectly set again here. */
    s_tx_start_tick = now;
    s_tx_pending = true;
    esp_err_t err = esp_now_send(s_vehicle_mac, (const uint8_t *)pkt, PKT_LEN);
    if (err != ESP_OK) {
        s_tx_pending = false;
        s_last_send_status = ESP_NOW_SEND_FAIL;
        s_send_status_ready = true;
        ESP_LOGW(TAG, "esp_now_send failed: %s", esp_err_to_name(err));
        return false;
    }

    return true;
}

static void send_handshake(void)
{
    s_pending_hb_seq++;
    s_pending_challenge = (uint8_t)esp_random();

    espnow_pkt_t pkt;
    espnow_build_pkt(&pkt, PKT_TYPE_HB_REQ, s_pending_hb_seq,
                     (float)s_pending_challenge, 0.0f);
    (void)send_packet(&pkt);
}

static void send_drive_data(void)
{
    float drive[DRIVE_DATA_COUNT];
    /* 数据过期或共享锁失败时 GetFresh 保持数组为零；即使忽略返回值，也会发送停车
       数据而非旧命令。随后再次限幅，形成无线边界处的最后一道数值安全检查。 */
    (void)DriveData_GetFresh(drive, DRIVE_DATA_MAX_AGE_MS);

    float speed = clamp_float(drive[DRIVE_DATA_SPEED],
                              SPEED_REVERSE_LIMIT,
                              SPEED_FORWARD_LIMIT);
    /* The vehicle steering convention is the inverse of the controller's
       local coordinate. Convert only at this transmit boundary so local
       feedback, display, and control logic keep their existing convention. */
    float steer = clamp_float(-drive[DRIVE_DATA_ACKERMANN],
                              -STEER_LIMIT_DEG,
                              STEER_LIMIT_DEG);

    espnow_pkt_t pkt;
    espnow_build_pkt(&pkt, PKT_TYPE_DATA, s_data_seq++, speed, steer);
    (void)send_packet(&pkt);
}

static esp_err_t configure_vehicle_peer(void)
{
    esp_now_peer_info_t peer = {0};
    memcpy(peer.peer_addr, s_vehicle_mac, ESP_NOW_ETH_ALEN);
    peer.ifidx = WIFI_IF_STA;
    peer.channel = ESPNOW_CHANNEL;
    peer.encrypt = true;
    memcpy(peer.lmk, s_lmk, ESP_NOW_KEY_LEN);

    if (esp_now_is_peer_exist(s_vehicle_mac)) {
        return esp_now_mod_peer(&peer);
    }
    return esp_now_add_peer(&peer);
}

static esp_err_t start_espnow_stack(void)
{
    esp_err_t err = esp_now_init();
    if (err != ESP_OK) return err;

    err = esp_now_set_pmk(s_pmk);
    if (err == ESP_OK) err = esp_now_register_recv_cb(on_data_recv);
    if (err == ESP_OK) err = esp_now_register_send_cb(on_data_sent);
    if (err == ESP_OK) err = configure_vehicle_peer();
    if (err != ESP_OK) (void)esp_now_deinit();
    return err;
}

static bool recover_radio_link(void)
{
    s_tx_pending = false;
    s_send_status_ready = false;
    s_handshake_ok = false;
    s_connected = false;

    /* Rebuilding only the peer is not enough when the ESP-NOW internal state
       is stuck. Deinit clears callbacks and peers, then start_espnow_stack()
       installs all of them again. */
    esp_err_t deinit_err = esp_now_deinit();
    if (deinit_err != ESP_OK && deinit_err != ESP_ERR_ESPNOW_NOT_INIT) {
        ESP_LOGW(TAG, "ESP-NOW deinit during recovery failed: %s",
                 esp_err_to_name(deinit_err));
    }

    /* Restart the Wi-Fi driver too. This is intentionally stronger than just
       deleting/re-adding a peer and recovers a wedged radio task without a
       physical reset. */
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

static void espnow_tx_task(void *arg)
{
    (void)arg;
    TickType_t last_handshake = 0;
    TickType_t last_data = 0;
    TickType_t last_health_log = 0;
    uint8_t consecutive_failures = 0;

    while (1) {
        TickType_t now = xTaskGetTickCount();

        if (s_send_status_ready) {
            esp_now_send_status_t status = s_last_send_status;
            s_send_status_ready = false;
            if (status == ESP_NOW_SEND_SUCCESS) {
                consecutive_failures = 0;
                if (!s_connected) DispMgr_LinkStatus("N:WT");
            } else {
                if (consecutive_failures < UINT8_MAX) consecutive_failures++;
                if (!s_connected) DispMgr_LinkStatus("N:NF");

                if (consecutive_failures >= FAILURES_BEFORE_RECOVERY) {
                    consecutive_failures = 0;
                    DispMgr_LinkStatus("N:RC");
                    if (!recover_radio_link()) {
                        DispMgr_LinkStatus("N:ER");
                    }
                }
            }
        }

        if (s_handshake_ok) {
            s_handshake_ok = false;
            if (!s_connected) {
                s_connected = true;
                DispMgr_LinkStatus("N:OK");
                ESP_LOGI(TAG, "Vehicle connected, reset_reason=%lu",
                         (unsigned long)s_vehicle_reset_reason);
            }
        }

        if (s_connected &&
            (now - s_last_rx_tick) > pdMS_TO_TICKS(LINK_TIMEOUT_MS)) {
            s_connected = false;
            DispMgr_LinkStatus("N:TO");
            ESP_LOGW(TAG, "Vehicle link timeout; restarting handshake");
        }

        if (!s_connected) {
            if ((now - last_handshake) >= pdMS_TO_TICKS(HANDSHAKE_PERIOD_MS)) {
                last_handshake = now;
                send_handshake();
            }
        } else if ((now - last_data) >= pdMS_TO_TICKS(DATA_PERIOD_MS)) {
            last_data = now;
            send_drive_data();
        }

        if (s_connected &&
            (now - last_health_log) >= pdMS_TO_TICKS(5000U)) {
            last_health_log = now;
            ESP_LOGI(TAG, "Vehicle health: heap=%lu stack_min=%lu",
                     (unsigned long)s_vehicle_free_heap,
                     (unsigned long)s_vehicle_stack_min);
        }

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

static bool wifi_init(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES ||
        err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        if (nvs_flash_erase() != ESP_OK) return false;
        err = nvs_flash_init();
    }
    if (err != ESP_OK) return false;

    err = esp_netif_init();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) return false;

    err = esp_event_loop_create_default();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) return false;

    if (esp_netif_create_default_wifi_sta() == NULL) return false;

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    if (esp_wifi_init(&cfg) != ESP_OK) return false;
    if (esp_wifi_set_storage(WIFI_STORAGE_RAM) != ESP_OK) return false;
    if (esp_wifi_set_mode(WIFI_MODE_STA) != ESP_OK) return false;
    if (esp_wifi_start() != ESP_OK) return false;
    if (esp_wifi_set_ps(WIFI_PS_NONE) != ESP_OK) return false;
    if (esp_wifi_set_max_tx_power(78) != ESP_OK) return false;
    if (esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE) != ESP_OK) {
        return false;
    }
    return true;
}

bool ControllerEspNow_Init(void)
{
    static bool initialized = false;
    if (initialized) return true;

    DispMgr_LinkStatus("N:IN");

    if (!DriveData_Init()) {
        DispMgr_LinkStatus("N:ER");
        ESP_LOGE(TAG, "DriveData initialization failed");
        return false;
    }
    if (!wifi_init()) {
        DispMgr_LinkStatus("N:ER");
        ESP_LOGE(TAG, "Wi-Fi initialization failed");
        return false;
    }
    if (start_espnow_stack() != ESP_OK) {
        DispMgr_LinkStatus("N:ER");
        ESP_LOGE(TAG, "ESP-NOW initialization failed");
        return false;
    }

    uint8_t local_mac[ESP_NOW_ETH_ALEN] = {0};
    (void)esp_wifi_get_mac(WIFI_IF_STA, local_mac);
    ESP_LOGI(TAG,
             "Controller %02X:%02X:%02X:%02X:%02X:%02X -> vehicle "
             "%02X:%02X:%02X:%02X:%02X:%02X, channel %u",
             local_mac[0], local_mac[1], local_mac[2],
             local_mac[3], local_mac[4], local_mac[5],
             s_vehicle_mac[0], s_vehicle_mac[1], s_vehicle_mac[2],
             s_vehicle_mac[3], s_vehicle_mac[4], s_vehicle_mac[5],
             ESPNOW_CHANNEL);

    if (xTaskCreate(espnow_tx_task, "espnow_tx", 4096, NULL, 5, NULL) != pdPASS) {
        DispMgr_LinkStatus("N:ER");
        ESP_LOGE(TAG, "Failed to create ESP-NOW transmit task");
        return false;
    }

    initialized = true;
    DispMgr_LinkStatus("N:WT");
    return true;
}
