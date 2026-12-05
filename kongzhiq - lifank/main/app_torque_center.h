/**
 * @file    app_torque_center.h
 * @brief   自动回中控制接口
 *
 * 提供 TorqueCenter_Start / TorqueCenter_Stop 两个接口
 * Start 使用速度模式限电流控制驱动电机回中
 * 回中完成后自动调用 Stop 停止电机
 */

#ifndef __APP_TORQUE_CENTER_H
#define __APP_TORQUE_CENTER_H

#include <stdbool.h>

/* 启动自动回中（阻塞，回中完成后自动停止） */
void TorqueCenter_Start(void);

/* 手动停止回中 */
void TorqueCenter_Stop(void);

#endif /* __APP_TORQUE_CENTER_H */
