# 外部力反馈方向盘意图控制器：电机、按键、LED、OLED 与 UDP 协议均属于本模块。
idf_component_register(SRCS "main.c" "oled.c" "intent_protocol.c" "speed_ctrl.c" "angle_ctrl.c" "panel_io.c"
                    INCLUDE_DIRS ".")
