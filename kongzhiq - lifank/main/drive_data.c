/**
 * @file    drive_data.c
 * @brief   车速与阿克曼转角的线程安全共享通道。
 *
 * @details
 * 数据来源：人驾模式/自动回正任务计算出的当前车速和阿克曼转角。
 * 数据去向：ESP-NOW 发送任务读取快照，并下发给车辆执行端。
 *
 * 控制任务和无线任务运行在不同的 FreeRTOS 上下文中，因此不能直接共享两个
 * 独立的 float。这里用同一把互斥锁一次性更新/读取两个量，保证接收方不会把
 * “上一周期车速”和“本周期转角”拼成一帧；同时记录更新时间，链路发送端可在
 * 数据过期时主动发送安全零值，而不是继续沿用失真的旧指令。
 */

#include "drive_data.h"

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

/** 最新驾驶数据。由 DriveData_Update() 写入，只允许在互斥锁保护下访问。 */
static float s_drive_data[DRIVE_DATA_COUNT] = {0.0f, 0.0f};
/** 驾驶数据所有权锁；由首次初始化创建，供控制任务与无线任务共同使用。 */
static SemaphoreHandle_t s_drive_data_mutex = NULL;
/** 最近一次成功写入的系统节拍，供 DriveData_GetFresh() 判断数据是否过期。 */
static TickType_t s_last_update_tick = 0;
/** 区分“尚未收到首帧”与“首帧内容恰好为零”，避免把默认零值误判为有效数据。 */
static bool s_has_data = false;

bool DriveData_Init(void)
{
    if (s_drive_data_mutex == NULL) {
        s_drive_data_mutex = xSemaphoreCreateMutex();
    }
    return s_drive_data_mutex != NULL;
}

void DriveData_Update(float signed_speed_kmh, float ackermann_deg)
{
    if (s_drive_data_mutex == NULL && !DriveData_Init()) {
        return;
    }

    /* 两个输入来自同一次控制周期，必须在同一临界区内成组发布。5 ms 超时用于
       限制控制路径阻塞时间；竞争严重时宁可丢弃本次样本，也不能拖慢控制周期。 */
    if (xSemaphoreTake(s_drive_data_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
        s_drive_data[DRIVE_DATA_SPEED] = signed_speed_kmh;
        s_drive_data[DRIVE_DATA_ACKERMANN] = ackermann_deg;
        s_last_update_tick = xTaskGetTickCount();
        s_has_data = true;
        xSemaphoreGive(s_drive_data_mutex);
    }
}

void DriveData_Get(float out_data[DRIVE_DATA_COUNT])
{
    if (out_data == NULL) {
        return;
    }

    /* 先写安全默认值。后续若初始化或加锁失败，调用方仍会得到确定的停车指令。 */
    out_data[DRIVE_DATA_SPEED] = 0.0f;
    out_data[DRIVE_DATA_ACKERMANN] = 0.0f;

    if (s_drive_data_mutex == NULL && !DriveData_Init()) {
        return;
    }

    if (xSemaphoreTake(s_drive_data_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
        out_data[DRIVE_DATA_SPEED] = s_drive_data[DRIVE_DATA_SPEED];
        out_data[DRIVE_DATA_ACKERMANN] = s_drive_data[DRIVE_DATA_ACKERMANN];
        xSemaphoreGive(s_drive_data_mutex);
    }
}

bool DriveData_GetFresh(float out_data[DRIVE_DATA_COUNT], uint32_t max_age_ms)
{
    if (out_data == NULL) return false;

    out_data[DRIVE_DATA_SPEED] = 0.0f;
    out_data[DRIVE_DATA_ACKERMANN] = 0.0f;

    if (s_drive_data_mutex == NULL && !DriveData_Init()) return false;

    bool fresh = false;
    if (xSemaphoreTake(s_drive_data_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
        /* FreeRTOS 无符号节拍相减可自然处理计数器回绕，因此不改用绝对时间比较。 */
        TickType_t age = xTaskGetTickCount() - s_last_update_tick;
        fresh = s_has_data && age <= pdMS_TO_TICKS(max_age_ms);
        if (fresh) {
            out_data[DRIVE_DATA_SPEED] = s_drive_data[DRIVE_DATA_SPEED];
            out_data[DRIVE_DATA_ACKERMANN] = s_drive_data[DRIVE_DATA_ACKERMANN];
        }
        xSemaphoreGive(s_drive_data_mutex);
    }
    return fresh;
}
