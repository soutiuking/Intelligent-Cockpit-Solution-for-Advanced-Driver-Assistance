/**
 * @file    usart.h
 * @brief   STM32 HAL UART 适配层 - 为 ESP32 (ESP-IDF) 提供兼容接口
 *
 * 本文件模拟 STM32 HAL 库的 UART 相关类型和函数,
 * 使得原 STM32 工程中的 X_V2.c 业务代码无需修改即可在 ESP32 上编译运行。
 *
 * 适配内容:
 *   - __IO             → 空宏 (ESP32 无需 volatile)
 *   - HAL_StatusTypeDef → 枚举 (HAL_OK / HAL_ERROR / HAL_BUSY / HAL_TIMEOUT)
 *   - UART_HandleTypeDef → 不透明结构体 (仅用于传递句柄指针)
 *   - huart1           → 全局 UART 句柄实例
 *   - HAL_UART_Transmit_DMA() → 通过 ESP-IDF UART 驱动发送数据
 *   - HAL_UART_Receive()      → 阻塞接收 (为兼容性提供)
 *
 * 使用说明:
 *   1. X_V2.h 中 #include "usart.h" 即可获得所有 HAL 定义
 *   2. usart_init() 需在 app_main() 中调用一次完成 UART 初始化
 *   3. uart_poll_response() 用于查询电机返回数据 (替换原 CAN 响应轮询)
 */

#ifndef __USART_H
#define __USART_H

#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/uart.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ======================== 用户可调宏 ======================== */

/** UART 端口号 (ESP32 UART 控制器编号, 0/1/2) */
#define HAL_UART_PORT          UART_NUM_1

/** UART TX 引脚 */
#define HAL_UART_TX_GPIO       10

/** UART RX 引脚 */
#define HAL_UART_RX_GPIO       11

/** UART 波特率 (电机默认 115200) */
#define HAL_UART_BAUDRATE      115200

/** UART RX 缓冲区大小 (字节) */
#define HAL_UART_RX_BUF_SIZE   256

/** 电机响应最大等待时间 (毫秒) */
#define HAL_UART_RX_TIMEOUT_MS 100

/* ======================== STM32 HAL 兼容类型 ======================== */

/**
 * @brief STM32 __IO 宏 - 在 ESP32 上无需特殊处理
 */
#define __IO

/**
 * @brief HAL 状态类型枚举 (与 STM32 HAL 库完全一致)
 */
typedef enum
{
    HAL_OK       = 0x00U,
    HAL_ERROR    = 0x01U,
    HAL_BUSY     = 0x02U,
    HAL_TIMEOUT  = 0x03U
} HAL_StatusTypeDef;

/**
 * @brief UART 句柄类型 (不透明结构体, 仅用作句柄传递)
 *
 * 在 STM32 中本结构体包含大量寄存器配置字段,
 * ESP32 适配层仅保留必要状态, 发送时通过内部映射找到对应 ESP-IDF UART 端口。
 */
typedef struct
{
    uint8_t       Instance;     /* UART 端口号 (存 ESP-IDF uart_port_t) */
    uint8_t       initialized;  /* 是否已初始化 */
} UART_HandleTypeDef;

/* ======================== 全局句柄 ======================== */

/** UART1 句柄 (与 STM32 代码中的 &huart1 对应) */
extern UART_HandleTypeDef huart1;

/* ======================== STM32 HAL 兼容 API ======================== */

/**
 * @brief  通过 UART 发送数据 (DMA 模式模拟)
 *
 * 原型与 STM32 HAL 库完全相同:
 *   HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *huart,
 *                                            uint8_t *pData, uint16_t Size)
 *
 * 内部使用 ESP-IDF uart_write_bytes() 实现, 由于 ESP-IDF 的 UART 驱动
 * 自带硬件 FIFO + 中断发送, 效果等效于 DMA 方式。
 *
 * @param  huart  UART 句柄指针
 * @param  pData  数据缓冲区
 * @param  Size   发送字节数
 * @return HAL_OK    发送成功
 * @return HAL_ERROR 发送失败
 */
HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *huart,
                                         uint8_t *pData, uint16_t Size);

/**
 * @brief  通过 UART 接收数据 (阻塞模式)
 *
 * 原型与 STM32 HAL 库兼容:
 *   HAL_StatusTypeDef HAL_UART_Receive(UART_HandleTypeDef *huart,
 *                                       uint8_t *pData, uint16_t Size,
 *                                       uint32_t Timeout)
 *
 * @param  huart    UART 句柄指针
 * @param  pData    接收缓冲区
 * @param  Size     期望接收字节数
 * @param  Timeout  超时时间 (毫秒)
 * @return HAL_OK    接收成功
 * @return HAL_ERROR 接收失败或超时
 */
HAL_StatusTypeDef HAL_UART_Receive(UART_HandleTypeDef *huart,
                                    uint8_t *pData, uint16_t Size,
                                    uint32_t Timeout);

/* ======================== ESP32 扩展 API ======================== */

/**
 * @brief  初始化 UART (ESP-IDF 驱动)
 *
 * 需在 app_main() 中调用一次, 完成 UART 引脚配置和驱动安装。
 * 内部创建 RX 接收任务, 按协议长度组帧后写入响应队列。
 *
 * @return true  初始化成功
 * @return false 初始化失败
 */
bool usart_init(void);

/**
 * @brief  获取队列中最早一条电机 UART 响应 (非阻塞轮询)
 *
 * 替代原先 steer_wheel.c 中的 can_poll_response()。
 * 每次调用从 RX 帧队列取出一帧；ACK、完成帧和状态帧不会相互覆盖。
 *
 * @param[out] out_len  输出: 实际数据长度 (字节)
 * @return const uint8_t*  响应数据指针 (内部静态缓冲区, 调用者无需释放)
 *         返回 NULL 表示无新响应
 */
const uint8_t *uart_poll_response(uint16_t *out_len);

#ifdef __cplusplus
}
#endif

#endif /* __USART_H */
