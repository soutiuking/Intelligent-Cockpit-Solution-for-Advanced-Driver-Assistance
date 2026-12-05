/**
 * @file    esp8266_uart.h
 * @brief   ESP32-S3 与 ESP8266 的专用全双工 UART 接口。
 *
 * 本接口传递原始字节，不拥有调用方缓冲区，也不解析车辆协议。读缓冲区由调用方提供，
 * 写缓冲区内容在函数返回前提交给 IDF 驱动，因此上层可以安全复用其栈上帧数组。
 */

#ifndef ESP8266_UART_H
#define ESP8266_UART_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

bool Esp8266Uart_Init(void);
int Esp8266Uart_Read(uint8_t *data, size_t capacity, uint32_t timeout_ms);
bool Esp8266Uart_Write(const uint8_t *data, size_t length);
void Esp8266Uart_FlushRx(void);

#ifdef __cplusplus
}
#endif

#endif /* ESP8266_UART_H */
