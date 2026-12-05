# 系统架构与源码入口

## 主力反馈方向盘：`kongzhiq - lifank/`

ESP32-S3 管理方向盘电机、踏板、换挡、显示与本地按键，同时连接 ESP8266 和小车执行端。电机协议、回零、自检及反馈校验由本地处理。

| 源码入口 | 职责 |
| --- | --- |
| `main/main.c` | 初始化与启动安全门 |
| `main/Config/system_config.h` | 硬件、通信和控制参数 |
| `main/motor_service.c`、`main/X_V2.c`、`main/usart.c` | 电机事务、组帧与 UART 收发 |
| `main/app_modes.c`、`main/app_torque_center.c` | 运行模式与回中控制 |
| `main/smart_drive.c`、`main/smart_drive_torque.c` | 控制权状态机与智能驾驶力反馈 |
| `main/esp8266_uart.c` | ESP8266 串口链路 |
| `main/espnow_controller.c`、`main/espnow_protocol.c` | 小车无线通信 |
| `main/pedal.c`、`main/display_mgr.c` | 踏板、挡位与 OLED |

控制状态、机械零点操作和 GPIO 详见 [主方向盘 README](../kongzhiq%20-%20lifank/main/README.md)。

## 小车执行端：`zhixingqi/`

ESP32-S3 通过 ESP-NOW 接收主方向盘命令并控制车辆执行机构。入口为 `main/main.c`，无线协议为 `main/espnow_protocol.*`。对端设备 STA MAC 应与实际硬件一致，可使用 `get-mac/` 读取。

## 外部意图控制器：`kongzhiq/`

该工程与主力反馈方向盘分开烧录。它采集外部方向盘意图及按键，向 ESP8266 发送控制意图。主要入口为 `main/main.c`，参数集中在 `main/controller_config.h`，角度、速度和协议分别见 `angle_ctrl.*`、`speed_ctrl.*`、`intent_protocol.*`。

## ESP8266 控制端

`ESP8266_智能驾驶控制端/ESP8266/ESP8266.ino` 提供网页、遥测接口及接管操作，接收外部控制器 UDP 意图，并经 UART 与主方向盘交换协议帧。

ESP8266 不直接控制方向盘电机。接管完成、退出、急停、超时等状态最终由 ESP32-S3 主方向盘执行本地裁决。

## 摄像头与网络

`ESP32CAM_视频端/ESP32CAM/ESP32CAM.ino` 为标准摄像头工程，`ESP32CAM_OV5640_Optimized/` 保留 OV5640 优化版本，应按实物选择。

推荐连接摄像头热点：摄像头 `192.168.8.1`，ESP8266 `192.168.8.250`。兼容 ESP8266 热点：控制端 `192.168.4.1`，摄像头 `192.168.4.250`。完整步骤见 [烧录与组网说明](../Arduino烧录与组网说明.md)。

## Android / Windows 客户端

`smart-drive-client/composeApp/src/` 采用 Kotlin Multiplatform：

- `commonMain/`：共用界面、控制状态、设备 API 与 MJPEG 接收。
- `jvmCommonMain/`：共用 JVM 行车日志存储。
- `androidMain/`：Android Activity、网络和存储适配。
- `desktopMain/`：Windows 入口、网络和存储适配。
- `commonTest/`、`desktopTest/`：已有控制来源、日志和视频接收测试。

客户端显示设备状态并提交请求，不承担主方向盘本地控制闭环。日志位置、回放与画质说明见 [客户端 README](../smart-drive-client/README.md)。
