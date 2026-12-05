/**
 * @file    espnow_controller.h
 * @brief   控制端 ESP-NOW 后台链路服务接口。
 *
 * Init 创建并维护无线任务；调用方只读取连接状态，不直接接触 Wi-Fi 回调数据，
 * 驾驶数据则通过 drive_data 模块异步送入本服务。
 */

#ifndef ESPNOW_CONTROLLER_H
#define ESPNOW_CONTROLLER_H

#include <stdbool.h>

/** 启动 Wi-Fi/ESP-NOW 协议栈及周期发送任务；重复调用不会重复创建任务。 */
bool ControllerEspNow_Init(void);

/** 仅在车辆握手完成且保活未超时时返回 true，供显示和安全逻辑使用。 */
bool ControllerEspNow_IsConnected(void);

#endif /* ESPNOW_CONTROLLER_H */
