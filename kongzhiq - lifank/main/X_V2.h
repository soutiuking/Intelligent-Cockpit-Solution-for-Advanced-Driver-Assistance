/**
 * @file    X_V2.h
 * @brief   X_V2 电机厂家命令组帧接口。
 *
 * addr 为电机总线地址；dir/sign 为厂家协议方向位；速度/位置浮点输入由实现层转换为
 * 0.1 单位整数。函数返回值只表示帧是否完整提交 UART，不等同于电机已经执行成功，
 * 需要确认执行的上层必须继续等待 motor_service 解析的应答。
 */

#ifndef X_V2_H
#define X_V2_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    S_CPOS  = 15, /**< 实时位置参数，响应转换为机械角。 */
    S_OFLAG = 20, /**< 回零/保护标志，响应转换为 motor_homing_status_t。 */
} SysParams_t;

bool X_V2_En_Control(uint8_t addr, bool state, bool snF);
bool X_V2_Torque_Control(uint8_t addr, uint8_t sign, uint16_t t_ramp, uint16_t torque, bool snF);
bool X_V2_Vel_Control(uint8_t addr, uint8_t dir, uint16_t acc, float vel, bool snF);
bool X_V2_Vel_LC_Control(uint8_t addr, uint8_t dir, uint16_t acc, float vel, bool snF, uint16_t maxCur);
bool X_V2_Bypass_Pos_LV_Control(uint8_t addr, uint8_t dir, float vel, float pos, uint8_t raf, bool snF);
bool X_V2_Bypass_Pos_LV_LC_Control(uint8_t addr, uint8_t dir, float vel, float pos, uint8_t raf, bool snF, uint16_t maxCur);
bool X_V2_Origin_Trigger_Return(uint8_t addr, uint8_t o_mode, bool snF);
bool X_V2_Origin_Interrupt(uint8_t addr);
bool X_V2_Store_SingleTurn_Origin(uint8_t addr);
bool X_V2_Zero_Current_Position(uint8_t addr);
bool X_V2_Read_Sys_Params(uint8_t addr, SysParams_t s);

#endif /* X_V2_H */
