/**
 * @file    app_modes.h
 * @brief   自检、超程恢复与人工驾驶模式接口。
 */

#ifndef __APP_MODES_H
#define __APP_MODES_H

#include <stdbool.h>

/** 自检流程：-720° -> +720° -> 0° -> 卸力矩，每一步都按位置反馈确认。 */
bool SelfCheck_Execute(void);

/** 超程恢复：低速向中心释放 -> 绝对位置回到同侧 ±650° -> 卸力矩。 */
bool OverRange_Recovery(void);

/** 常驻人驾循环：采踏板、读角度、发布显示/无线数据并执行超程保护。 */
void HumanDrive_Run(void);

#endif /* __APP_MODES_H */
