idf_component_register(SRCS "smart_drive.c" "smart_drive_torque.c" "vehicle_protocol.c" "esp8266_uart.c" "drive_data.c" "display_mgr.c" "app_common.c" "app_modes.c" "app_torque_center.c" "espnow_controller.c" "espnow_protocol.c" "mac_report.c" "main.c" "oled.c" "pedal.c"
                          "X_V2.c" "usart.c" "motor_service.c"
                    INCLUDE_DIRS "."
                    WHOLE_ARCHIVE)
