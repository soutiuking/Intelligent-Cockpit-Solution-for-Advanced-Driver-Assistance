/**
 * @file    pedal.h
 * @brief   踏板采样、软件换挡与车速模型接口。
 *
 * 硬件连接：油门 -> GPIO5/ADC1_CH4，刹车 -> GPIO6/ADC1_CH5，换挡按键 ->
 * GPIO38（低有效，内部上拉）。外部模块应通过 Pedal_GetSnapshot() 读取一致快照，
 * 不直接访问 ADC 或模块内部状态。
 */

#ifndef __PEDAL_H
#define __PEDAL_H

#include <stdbool.h>
#include <stdint.h>

#include "Config/system_config.h"

typedef enum {
    PEDAL_GEAR_DRIVE = 0,
    PEDAL_GEAR_NEUTRAL,
    PEDAL_GEAR_REVERSE,
} PedalGear_t;

typedef struct {
    float throttle_raw;       /**< ADC 归一化油门，范围 0～1，尚未滤波。 */
    float brake_raw;          /**< ADC 归一化刹车，范围 0～1，尚未滤波。 */
    float throttle_filtered;  /**< 低通后的油门深度，供车速模型/接管检测。 */
    float brake_filtered;     /**< 低通后的刹车深度，供制动和换挡联锁。 */
    float current_speed;      /**< 积分所得带符号 km/h：前进为正、倒车为负。 */
    PedalGear_t gear;         /**< 去抖按键产生的当前 D/N/R 挡位。 */
} PedalState_t;

bool Pedal_Init(void);
void Pedal_Update(void);

PedalState_t Pedal_GetSnapshot(void);
const char *Pedal_GetGearText(void);

void Pedal_ResetSpeed(void);

/**
 * 智驾退出时把当前已执行速度/挡位无扰交给人工踏板模型。
 * 下一次 Pedal_Update() 会从该速度继续按油门加速或按刹车减速，而不是从旧的人驾
 * 缓存速度重新开始。
 */
void Pedal_AdoptDriveState(float signed_speed_kmh, PedalGear_t gear);

#endif /* __PEDAL_H */
