#ifndef SPEED_CTRL_H
#define SPEED_CTRL_H

#include <stdbool.h>
#include <stdint.h>

/* 意图帧中的带符号目标速度；两个速度按钮覆盖完整的 -50~50 仿真范围。 */
#define SPEED_MAX          50.0f
#define SPEED_MIN         -50.0f
#define SPEED_UP_RATE      50.0f
#define SPEED_DOWN_RATE    30.0f

/* 外部力反馈方向盘面板，所有开关均为低电平有效。 */
#define PIN_EMERGENCY       0  /* 急停 */
#define PIN_SPEED_UP       35  /* 加速 */
#define PIN_SPEED_DOWN     36  /* 减速 */
#define PIN_REQUEST        37  /* 请求接管 */
#define PIN_RELEASE        38  /* 释放控制权 */

void  speed_ctrl_init(void);
float speed_ctrl_update(float dt_sec);
float speed_ctrl_get(void);
void  speed_ctrl_set(float speed);
void  speed_ctrl_stop(void);
void  speed_ctrl_read_inputs(uint8_t *speed_up, uint8_t *speed_down,
                             uint8_t *emergency);
bool  speed_ctrl_take_request_event(void);
bool  speed_ctrl_take_release_event(void);
bool  speed_ctrl_emergency_pressed(void);

#endif
