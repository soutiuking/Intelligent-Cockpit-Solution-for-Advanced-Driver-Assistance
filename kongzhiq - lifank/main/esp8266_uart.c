/**
 * @file    esp8266_uart.c
 * @brief   ESP32-S3 与 ESP8266 之间的 UART2 字节通道。
 *
 * 上行字节来自 ESP8266，经 Esp8266Uart_Read() 交给 vehicle_protocol 流式解析器；
 * 下行协议帧由 smart_drive 组装，经 Esp8266Uart_Write() 发往 ESP8266。该层只
 * 管理 UART2、缓冲区和超时，不解释帧语义，使硬件驱动与业务状态机保持解耦。
 * 固定参数为 460800 bit/s、8N1、TX=GPIO13、RX=GPIO14，须与对端完全一致。
 */

#include "esp8266_uart.h"

#include "driver/uart.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"

#define ESP8266_UART_PORT          UART_NUM_2
#define ESP8266_UART_TX_GPIO       13
#define ESP8266_UART_RX_GPIO       14
#define ESP8266_UART_BAUDRATE      460800
#define ESP8266_UART_RX_BUFFER     1024
#define ESP8266_UART_TX_BUFFER      512

/** 驱动安装成功标志；所有收发入口先检查它，避免访问未安装的 IDF UART 驱动。 */
static bool s_uart_initialized = false;

bool Esp8266Uart_Init(void)
{
    if (s_uart_initialized) {
        return true;
    }

    const uart_config_t config = {
        .baud_rate = ESP8266_UART_BAUDRATE,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    esp_err_t err = uart_driver_install(ESP8266_UART_PORT,
                                        ESP8266_UART_RX_BUFFER,
                                        ESP8266_UART_TX_BUFFER,
                                        0,
                                        NULL,
                                        0);
    if (err != ESP_OK) {
        return false;
    }

    err = uart_param_config(ESP8266_UART_PORT, &config);
    if (err != ESP_OK) {
        uart_driver_delete(ESP8266_UART_PORT);
        return false;
    }

    err = uart_set_pin(ESP8266_UART_PORT,
                       ESP8266_UART_TX_GPIO,
                       ESP8266_UART_RX_GPIO,
                       UART_PIN_NO_CHANGE,
                       UART_PIN_NO_CHANGE);
    if (err != ESP_OK) {
        uart_driver_delete(ESP8266_UART_PORT);
        return false;
    }

    s_uart_initialized = true;
    return true;
}

int Esp8266Uart_Read(uint8_t *data, size_t capacity, uint32_t timeout_ms)
{
    if (!s_uart_initialized || data == NULL || capacity == 0U) {
        return -1;
    }

    /* 毫秒向节拍取整可能得到 0；非零超时至少等待一个 tick，保留调用方的等待语义。 */
    TickType_t timeout_ticks = pdMS_TO_TICKS(timeout_ms);
    if (timeout_ms > 0U && timeout_ticks == 0U) {
        timeout_ticks = 1U;
    }

    return uart_read_bytes(ESP8266_UART_PORT,
                           data,
                           (uint32_t)capacity,
                           timeout_ticks);
}

bool Esp8266Uart_Write(const uint8_t *data, size_t length)
{
    if (!s_uart_initialized || data == NULL || length == 0U) {
        return false;
    }

    /* IDF 返回实际进入发送缓冲区的字节数。只有整帧全部接收才算成功，避免状态机
       把截断帧当作已送达；对端解析器会丢弃截断帧，但本端仍需触发重试/超时。 */
    int written = uart_write_bytes(ESP8266_UART_PORT,
                                   (const char *)data,
                                   length);
    return written == (int)length;
}

void Esp8266Uart_FlushRx(void)
{
    if (s_uart_initialized) {
        uart_flush_input(ESP8266_UART_PORT);
    }
}
