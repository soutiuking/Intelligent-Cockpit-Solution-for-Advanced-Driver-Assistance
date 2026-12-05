/**
 * @file    usart.c
 * @brief   STM32 HAL UART ???????? - ESP32 (ESP-IDF)
 *
 * ??? HAL_UART_Transmit_DMA() ???????? UART ????????
 * ??? X_V2.c ?е? `HAL_UART_Transmit_DMA(&huart1, (uint8_t *)cmd, 4)`
 * ???????????????? ESP32 ?????С?
 *
 * ??????:
 *   ???? ?? uart_write_bytes() (ESP-IDF ????, ??? FIFO + ?ж?, ??Ч DMA)
 *   ???? ?? UART ?ж?????, ????д???λ?????, ?????? uart_poll_response() ??????
 */

#include "usart.h"

/* ======================== ????? ======================== */

/** UART1 ??? - ?? X_V2.c ?? &huart1 ???? */
UART_HandleTypeDef huart1 = {
    .Instance    = HAL_UART_PORT,
    .initialized = 0
};

/* ======================== RX frame queue ======================== */

#define MAX_RESP_LEN             64U
#define RX_FRAME_QUEUE_DEPTH     12U

typedef struct {
    uint8_t data[MAX_RESP_LEN];
    uint16_t len;
} uart_response_frame_t;

static QueueHandle_t rx_frame_queue = NULL;
static uint8_t poll_resp[MAX_RESP_LEN];

/* 0x6B is legal inside position data, so used responses are framed by their
 * protocol-defined length instead of searching for the first 0x6B byte. */
static uint16_t response_length_for_code(uint8_t code)
{
    switch (code) {
    case 0x22: return 18U; /* Homing parameters. */
    case 0x36: return 8U;  /* Real-time position. */
    case 0x3C: return 5U;  /* Homing flags + motor flags. */

    case 0x0A: /* Clear current coordinate. */
    case 0x3A: /* Motor flags. */
    case 0x3B: /* Homing flags. */
    case 0x9A: /* Homing ACK/completion. */
    case 0x9C:
    case 0x93: /* Store single-turn origin. */
    case 0xCB: /* Bypass pos LV + max current. */
    case 0xC6:
    case 0xF3:
    case 0xF5:
    case 0xF6:
    case 0xFB:
    case 0xFE:
    case 0xFF:
        return 4U;

    default:
        return 0U;
    }
}

static void queue_response(const uint8_t *data, uint16_t len)
{
    if (rx_frame_queue == NULL || data == NULL || len == 0U || len > MAX_RESP_LEN) {
        return;
    }

    uart_response_frame_t frame = {
        .len = len,
    };
    memcpy(frame.data, data, len);

    if (xQueueSend(rx_frame_queue, &frame, 0) != pdTRUE) {
        uart_response_frame_t discarded;
        (void)xQueueReceive(rx_frame_queue, &discarded, 0);
        (void)xQueueSend(rx_frame_queue, &frame, 0);
    }
}

/* ======================== UART RX ?ж??? ======================== */

/* ======================== UART RX ??????? ======================== */

/**
 * @brief  UART RX ??????? (FreeRTOS)
 *
 * ?????? UART ??? FIFO ???????, д???λ?????.
 * ????????????????????????????????:
 *   - ????????? 0x6B (У?????) ??β
 *   - ????? 0x6B ?, ???????????????????????????????
 *
 * ???????????????ж???, ??? ESP-IDF ?? uart_read_bytes
 * ?????????????, ??????????????
 */
static void uart_rx_task(void *arg)
{
    (void)arg;
    uint8_t data;
    uint8_t resp_buf[MAX_RESP_LEN];
    uint16_t resp_idx = 0;
    uint16_t expected_len = 0;

    while (1) {
        /* ?????????: ??? 10ms ??? */
        int len = uart_read_bytes(HAL_UART_PORT, &data, 1, pdMS_TO_TICKS(10));
        if (len <= 0) {
            continue;
        }

        if (resp_idx >= MAX_RESP_LEN) {
            resp_idx = 0U;
            expected_len = 0U;
        }
        resp_buf[resp_idx++] = data;

        if (resp_idx == 2U) {
            expected_len = response_length_for_code(resp_buf[1]);
        }

        if (expected_len > 0U) {
            if (resp_idx == expected_len) {
                if (resp_buf[expected_len - 1U] == 0x6BU) {
                    queue_response(resp_buf, expected_len);
                }
                resp_idx = 0U;
                expected_len = 0U;
            }
        } else if (data == 0x6BU && resp_idx > 2U) {
            /* Compatibility path for unused variable-size replies. */
            queue_response(resp_buf, resp_idx);
            resp_idx = 0U;
        }
    }
}

/* ======================== HAL ???? API ??? ======================== */

HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *huart,
                                         uint8_t *pData, uint16_t Size)
{
    if (huart == NULL || pData == NULL || Size == 0) {
        return HAL_ERROR;
    }

    if (huart->initialized == 0) {
        if (!usart_init()) {
            return HAL_ERROR;
        }
    }

    int ret = uart_write_bytes((uart_port_t)huart->Instance,
                               (const char *)pData, Size);
    if (ret < 0) {
        return HAL_ERROR;
    }
    if (ret != Size) {
        return HAL_BUSY;
    }

    return HAL_OK;
}

HAL_StatusTypeDef HAL_UART_Receive(UART_HandleTypeDef *huart,
                                    uint8_t *pData, uint16_t Size,
                                    uint32_t Timeout)
{
    if (huart == NULL || pData == NULL || Size == 0) {
        return HAL_ERROR;
    }

    int ret = uart_read_bytes((uart_port_t)huart->Instance,
                               pData, Size,
                               pdMS_TO_TICKS(Timeout));
    if (ret < 0) {
        return HAL_ERROR;
    }

    return (ret == Size) ? HAL_OK : HAL_TIMEOUT;
}

/* ======================== ESP32 ??? API ??? ======================== */

bool usart_init(void)
{
    if (huart1.initialized) {
        return true;
    }

    if (rx_frame_queue == NULL) {
        rx_frame_queue = xQueueCreate(RX_FRAME_QUEUE_DEPTH,
                                      sizeof(uart_response_frame_t));
        if (rx_frame_queue == NULL) {
            return false;
        }
    }

    /* ???? UART ???? */
    uart_config_t uart_config = {
        .baud_rate  = HAL_UART_BAUDRATE,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    esp_err_t ret = uart_driver_install(
        HAL_UART_PORT,
        HAL_UART_RX_BUF_SIZE * 2,  /* RX ????????С */
        0,                          /* TX ????????С (0 = ??????) */
        0,                          /* ???о?? (?????) */
        NULL,                       /* ???д??????? */
        0                           /* ?ж?????? */
    );
    if (ret != ESP_OK) {
        return false;
    }

    ret = uart_param_config(HAL_UART_PORT, &uart_config);
    if (ret != ESP_OK) {
        uart_driver_delete(HAL_UART_PORT);
        return false;
    }

    ret = uart_set_pin(HAL_UART_PORT, HAL_UART_TX_GPIO, HAL_UART_RX_GPIO,
                        UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (ret != ESP_OK) {
        uart_driver_delete(HAL_UART_PORT);
        return false;
    }

    /* ???? RX ??????? (??? UART ????????) */
    static bool rx_task_created = false;
    if (!rx_task_created) {
        BaseType_t tsk_ret = xTaskCreatePinnedToCore(
            uart_rx_task,
            "uart_rx",
            3072,
            NULL,
            5,
            NULL,
            tskNO_AFFINITY
        );
        if (tsk_ret != pdPASS) {
            uart_driver_delete(HAL_UART_PORT);
            return false;
        }
        rx_task_created = true;
    }

    /* ????????? */
    huart1.initialized = 1;

    return true;
}

const uint8_t *uart_poll_response(uint16_t *out_len)
{
    if (out_len == NULL) return NULL;
    *out_len = 0;

    if (rx_frame_queue == NULL) {
        return NULL;
    }

    uart_response_frame_t frame;
    if (xQueueReceive(rx_frame_queue, &frame, 0) != pdTRUE) {
        return NULL;
    }

    *out_len = frame.len;
    memcpy(poll_resp, frame.data, frame.len);

    return poll_resp;
}
