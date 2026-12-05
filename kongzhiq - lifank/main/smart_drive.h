/**
 * @file    smart_drive.h
 * @brief   ESP32-S3 辅助驾驶控制权与运行模式入口。
 *
 * 外部人驾循环只通过本接口查询控制权并让渡执行，不直接修改状态机上下文，避免
 * 人驾任务与通信任务分别维护两份“当前控制者”状态。
 */

#ifndef SMART_DRIVE_H
#define SMART_DRIVE_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

bool SmartDrive_Init(void);
bool SmartDrive_IsActive(void);
bool SmartDrive_OriginSetPending(void);
bool SmartDrive_ServiceOriginSet(void);
/** 本地超程恢复运动期间禁止/取消远端原点设置，防止两个控制源同时驱动电机。 */
void SmartDrive_SetOriginSetInhibited(bool inhibited);

/** 辅助驾驶取得控制权后由人驾主循环调用；函数返回即表示控制权已释放。 */
void SmartDrive_Run(void);

#ifdef __cplusplus
}
#endif

#endif /* SMART_DRIVE_H */
