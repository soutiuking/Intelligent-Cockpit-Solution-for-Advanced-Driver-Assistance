/**
 * @file    X_V2.c
 * @brief   本项目实际使用的 X_V2 电机厂家协议最小适配层。
 *
 * 上层传入带单位的地址、方向、速度、位置、电流等参数；本层按厂家字节序缩放并组装
 * 固定命令帧，随后交给 usart 的兼容发送接口。这里只保留当前业务引用的命令，减少
 * 未验证接口进入安全关键代码的机会；应答解析统一由 motor_service/usart 完成。
 */

#include "X_V2.h"
#include "usart.h"

#define X_V2_FRAME_END  0x6B

static uint16_t scale_abs_10_u16(float value)
{
    /* 厂家协议用无符号整数表达绝对值，分辨率为 0.1；方向由独立 dir/sign 字节承载。 */
    float scaled = value * 10.0f;
    if (scaled < 0.0f) {
        scaled = -scaled;
    }
    return (uint16_t)scaled;
}

static uint32_t scale_abs_10_u32(float value)
{
    float scaled = value * 10.0f;
    if (scaled < 0.0f) {
        scaled = -scaled;
    }
    return (uint32_t)scaled;
}

static bool x_v2_send(uint8_t *cmd, uint16_t len)
{
    /* cmd 来源为各组帧函数的栈数组；底层在返回前将全部字节提交 UART 驱动，
       因此这里不保存指针。HAL_OK 才表示完整帧已进入发送路径。 */
    return HAL_UART_Transmit_DMA(&huart1, cmd, len) == HAL_OK;
}

bool X_V2_En_Control(uint8_t addr, bool state, bool snF)
{
    uint8_t cmd[6] = {
        addr,
        0xF3,
        0xAB,
        (uint8_t)state,
        (uint8_t)snF,
        X_V2_FRAME_END,
    };

    return x_v2_send(cmd, sizeof(cmd));
}

bool X_V2_Torque_Control(uint8_t addr, uint8_t sign, uint16_t t_ramp, uint16_t torque, bool snF)
{
    uint8_t cmd[9] = {
        addr,
        0xF5,
        sign,
        (uint8_t)(t_ramp >> 8),
        (uint8_t)t_ramp,
        (uint8_t)(torque >> 8),
        (uint8_t)torque,
        (uint8_t)snF,
        X_V2_FRAME_END,
    };

    return x_v2_send(cmd, sizeof(cmd));
}

bool X_V2_Vel_Control(uint8_t addr, uint8_t dir, uint16_t acc, float vel, bool snF)
{
    uint16_t v = scale_abs_10_u16(vel);
    uint8_t cmd[9] = {
        addr,
        0xF6,
        dir,
        (uint8_t)(acc >> 8),
        (uint8_t)acc,
        (uint8_t)(v >> 8),
        (uint8_t)v,
        (uint8_t)snF,
        X_V2_FRAME_END,
    };

    return x_v2_send(cmd, sizeof(cmd));
}

bool X_V2_Vel_LC_Control(uint8_t addr, uint8_t dir, uint16_t acc, float vel, bool snF, uint16_t maxCur)
{
    uint16_t v = scale_abs_10_u16(vel);
    /* 多字节量按厂家规定的大端顺序拆分；maxCur 放在速度字段之后，用于硬件限流，
       是辅助驾驶/自动回正的最后一道执行器电流边界。 */
    uint8_t cmd[11] = {
        addr,
        0xC6,
        dir,
        (uint8_t)(acc >> 8),
        (uint8_t)acc,
        (uint8_t)(v >> 8),
        (uint8_t)v,
        (uint8_t)snF,
        (uint8_t)(maxCur >> 8),
        (uint8_t)maxCur,
        X_V2_FRAME_END,
    };

    return x_v2_send(cmd, sizeof(cmd));
}

bool X_V2_Bypass_Pos_LV_Control(uint8_t addr, uint8_t dir, float vel, float pos, uint8_t raf, bool snF)
{
    uint16_t v = scale_abs_10_u16(vel);
    uint32_t p = scale_abs_10_u32(pos);
    uint8_t cmd[12] = {
        addr,
        0xFB,
        dir,
        (uint8_t)(v >> 8),
        (uint8_t)v,
        (uint8_t)(p >> 24),
        (uint8_t)(p >> 16),
        (uint8_t)(p >> 8),
        (uint8_t)p,
        raf,
        (uint8_t)snF,
        X_V2_FRAME_END,
    };

    return x_v2_send(cmd, sizeof(cmd));
}

bool X_V2_Bypass_Pos_LV_LC_Control(uint8_t addr, uint8_t dir, float vel, float pos, uint8_t raf, bool snF, uint16_t maxCur)
{
    /* 0xCB 是 0xFB 直通限速位置模式的限电流版：在末尾增加最大电流(mA)字段，
       用于给自检等位置运动施加 2000mA 的力矩上限，避免换大方向盘后堵转电流过大。 */
    uint16_t v = scale_abs_10_u16(vel);
    uint32_t p_val = scale_abs_10_u32(pos);
    uint8_t cmd[14] = {
        addr,
        0xCB,
        dir,
        (uint8_t)(v >> 8),
        (uint8_t)v,
        (uint8_t)(p_val >> 24),
        (uint8_t)(p_val >> 16),
        (uint8_t)(p_val >> 8),
        (uint8_t)p_val,
        raf,
        (uint8_t)snF,
        (uint8_t)(maxCur >> 8),
        (uint8_t)maxCur,
        X_V2_FRAME_END,
    };

    return x_v2_send(cmd, sizeof(cmd));
}

bool X_V2_Origin_Trigger_Return(uint8_t addr, uint8_t o_mode, bool snF)
{
    uint8_t cmd[5] = {
        addr,
        0x9A,
        o_mode,
        (uint8_t)snF,
        X_V2_FRAME_END,
    };

    return x_v2_send(cmd, sizeof(cmd));
}

bool X_V2_Origin_Interrupt(uint8_t addr)
{
    uint8_t cmd[4] = {
        addr,
        0x9C,
        0x48,
        X_V2_FRAME_END,
    };

    return x_v2_send(cmd, sizeof(cmd));
}

bool X_V2_Store_SingleTurn_Origin(uint8_t addr)
{
    uint8_t cmd[5] = {
        addr,
        0x93,
        0x88,
        0x01, /* 写入电机非易失存储器，断电后机械原点仍然有效。 */
        X_V2_FRAME_END,
    };

    return x_v2_send(cmd, sizeof(cmd));
}

bool X_V2_Zero_Current_Position(uint8_t addr)
{
    uint8_t cmd[4] = {
        addr,
        0x0A,
        0x6D,
        X_V2_FRAME_END,
    };

    return x_v2_send(cmd, sizeof(cmd));
}

bool X_V2_Read_Sys_Params(uint8_t addr, SysParams_t s)
{
    /* s 来自电机服务层，只允许读取本项目已验证的实时位置和回零状态；未知枚举直接
       返回 false，不能下发可能与厂家其他命令冲突的未定义码。 */
    uint8_t cmd[3] = {0};
    uint8_t i = 0;

    cmd[i++] = addr;

    switch (s) {
    case S_CPOS:
        cmd[i++] = 0x36;
        break;
    case S_OFLAG:
        cmd[i++] = 0x3B;
        break;
    default:
        return false;
    }

    cmd[i++] = X_V2_FRAME_END;
    return x_v2_send(cmd, i);
}
