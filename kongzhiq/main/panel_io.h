#ifndef PANEL_IO_H
#define PANEL_IO_H

#include <stdbool.h>
#include <stdint.h>

/* 共阴极 LED，高电平点亮。 */
#define PANEL_LED_SYSTEM 16 /* 系统/电机就绪 */
#define PANEL_LED_LINK   17 /* ESP8266 网络链路 */
#define PANEL_LED_ASSIST 18 /* 智能驾驶状态 */
#define PANEL_LED_FAULT   8  /* 故障或急停 */

void panel_io_init(void);
void panel_io_update(bool wifi_connected, uint8_t remote_state,
                     bool status_fresh, bool remote_enabled,
                     bool motor_ready, bool emergency);

#endif
