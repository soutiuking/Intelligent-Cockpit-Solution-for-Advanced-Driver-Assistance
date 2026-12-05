#ifndef ANGLE_CTRL_H
#define ANGLE_CTRL_H

#include <stdbool.h>
#include "driver/uart.h"

/* 意图协议仍然使用“度”表示阿克曼目标角。 */
#define ANGLE_MAX                 45.0f
#define MOTOR_ANGLE_LIMIT        720.0f

/* 与主力反馈方向盘相同的 ZDT_X42S UART 接线。 */
#define MOTOR_UART_PORT           UART_NUM_1
#define MOTOR_UART_TX_GPIO        11
#define MOTOR_UART_RX_GPIO        10
#define MOTOR_UART_BAUDRATE       115200

/* 与主控制器当前电机一致：仅反转 0x36 反馈坐标。 */
#define MOTOR_ANGLE_SIGN_INVERT       1

/* 外部控制器的机械安装方向与主控制器相反，反转位置/速度命令 dir 位。 */
#define MOTOR_COMMAND_DIRECTION_INVERT 1

typedef enum {
    ANGLE_CTRL_ERROR_NONE = 0,
    ANGLE_CTRL_ERROR_UART_INIT,
    ANGLE_CTRL_ERROR_NO_MOTOR,
    ANGLE_CTRL_ERROR_NOT_READY,
    ANGLE_CTRL_ERROR_PROTECTED,
    ANGLE_CTRL_ERROR_HOME_TX,
    ANGLE_CTRL_ERROR_HOME_REJECTED,
    ANGLE_CTRL_ERROR_HOME_FAILED,
    ANGLE_CTRL_ERROR_HOME_TIMEOUT,
    ANGLE_CTRL_ERROR_ZERO_SYNC,
    ANGLE_CTRL_ERROR_ENABLE,
    ANGLE_CTRL_ERROR_CHECK_LEFT,
    ANGLE_CTRL_ERROR_CHECK_RIGHT,
    ANGLE_CTRL_ERROR_CHECK_HOME,
    ANGLE_CTRL_ERROR_CHECK_ZERO,
    ANGLE_CTRL_ERROR_ANGLE_RX,
    ANGLE_CTRL_ERROR_UART_TX,
    ANGLE_CTRL_ERROR_STOPPED,
} angle_ctrl_error_t;

/* 初始化电机链路、回到已保存的机械原点并清零运行坐标。
 * 初始化失败时保持电机输出关闭。 */
bool  angle_ctrl_init(void);

/* 执行一次力反馈和位置反馈控制周期。
 * vehicle_speed 只用于缩放回中电流，与主方向盘控制器保持一致。 */
void  angle_ctrl_service(float vehicle_speed);

/* 返回最近一次校验通过的电机角度，并映射到 -45~45 度。 */
float angle_ctrl_read(void);

bool  angle_ctrl_ready(void);
angle_ctrl_error_t angle_ctrl_error(void);
const char *angle_ctrl_error_text(void);
void  angle_ctrl_stop(void);

#endif
