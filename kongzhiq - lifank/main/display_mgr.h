/**
 * @file    display_mgr.h
 * @brief   应用状态到 OLED 的统一非阻塞提交接口。
 *
 * 调用者只提交业务数据，不直接操作 OLED；显示管理器在后台任务中完成格式化与刷新。
 * 该边界可防止显示总线耗时进入电机控制、通信回调等实时路径。
 */

#ifndef __DISPLAY_MGR_H
#define __DISPLAY_MGR_H

#include <stdbool.h>
#include <stdint.h>

void DispMgr_Init(void);
void DispMgr_Boot(void);
void DispMgr_Homing(void);
void DispMgr_HomingDone(bool success);
void DispMgr_SelfCheck(const char *status);
void DispMgr_DriveMode(float motor_angle,
                       float ackermann_angle,
                       float speed,
                       const char *gear_text);
void DispMgr_OverRange(void);
void DispMgr_Done(void);
void DispMgr_SmartDrive(float motor_angle,
                        float actual_ackermann,
                        float target_ackermann,
                        float signed_speed,
                        const char *gear_text,
                        const char *execution_text);
void DispMgr_SmartMessage(const char *message);
void DispMgr_LinkStatus(const char *code);
void DispMgr_ControlStatus(bool esp8266_online,
                           bool smart_mode,
                           uint16_t steering_range_degrees);

#endif /* __DISPLAY_MGR_H */
