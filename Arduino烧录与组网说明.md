# ESP8266 + ESP32-CAM Arduino 烧录与组网说明

## 1. 已采用的结构

```text
手机 / 电脑
  └─ Wi-Fi：ESP32-CAM-VIDEO（推荐）
       ├─ ESP32-CAM 192.168.8.1：总控页 + MJPEG 视频流
       └─ ESP8266   192.168.8.250：被嵌入的控制网页 + ESP32-S3 串口协议
```

打开 `http://192.168.8.1/` 即可在同一页面查看画面和操作被内嵌的 ESP8266 控制台。视频由 ESP32-CAM 直接发给手机，ESP8266 只处理控制页和串口协议。

两块板还保留兼容链路：ESP8266 AP 为 `192.168.4.1`，ESP32-CAM 在该热点中为 `192.168.4.250`。因此仍可连接 `ESP8266-SMART-DRIVE` 热点，但该模式的视频帧要经过 ESP8266 AP 的无线转发，不建议作为正式运行入口。互联设备使用 `.250` 静态地址，以避开热点默认 DHCP 地址池。

## 2. Arduino IDE 环境

在 Arduino IDE 2.x 的“首选项 → 其他开发板管理器网址”中加入：

```text
https://arduino.esp8266.com/stable/package_esp8266com_index.json
https://espressif.github.io/arduino-esp32/package_esp32_index.json
```

然后在“开发板管理器”安装：

- `esp8266 by ESP8266 Community`
- `esp32 by Espressif Systems`（建议使用当前稳定的 3.x 版本）

两个工程都只使用开发板包自带库，无需安装第三方 Arduino 库。

## 3. 烧录 ESP8266

1. Arduino IDE 打开 `ESP8266_智能驾驶控制端/ESP8266/ESP8266.ino`。
2. 若硬件是常见 NodeMCU ESP-12E，选择 `NodeMCU 1.0 (ESP-12E Module)`；若是 Wemos D1 mini，选择对应的 `LOLIN(WEMOS) D1 R2 & mini`。
3. Flash Size 选择与实物一致的配置（常见为 4 MB），Upload Speed 可先用 `115200`。
4. 烧录时暂时断开 ESP8266 GPIO1/TX、GPIO3/RX 与 ESP32-S3 的连接，避免对方占用下载串口。
5. 选择串口并上传。烧录完重新接线：ESP8266 TX(GPIO1) → ESP32-S3 RX，ESP8266 RX(GPIO3) ← ESP32-S3 TX，并共地；双方必须是 3.3 V 串口电平。

烧录完成后 ESP8266 兼容热点参数：

- SSID：`ESP8266-SMART-DRIVE`
- 密码：`12345678`
- 控制页：`http://192.168.4.1/`
- Wi-Fi 信道：6

## 4. 烧录 AI Thinker ESP32-CAM

### USB-TTL 接线

| ESP32-CAM | USB-TTL | 说明 |
|---|---|---|
| 5V | 5V 稳定电源 | 建议 5 V / 1 A 以上，勿用板上 3.3V 脚给摄像头供电 |
| GND | GND | 必须共地 |
| U0R / GPIO3 | TX | USB-TTL 的 TX 接开发板 RX |
| U0T / GPIO1 | RX | USB-TTL 的 RX 接开发板 TX |
| GPIO0 | GND | 仅下载时短接，运行时断开 |

USB-TTL 的串口逻辑电平必须是 **3.3 V**；上表中的 5 V 只用于 ESP32-CAM 的 `5V` 电源输入。

### Arduino IDE 设置

1. 打开 `ESP32CAM_视频端/ESP32CAM/ESP32CAM.ino`。
2. Board 选择 `AI Thinker ESP32-CAM`。
3. PSRAM 选择 `Enabled`；Upload Speed 先用 `115200`；Partition Scheme 用默认配置即可。
4. GPIO0 接 GND，给 ESP32-CAM 重新上电或按复位键，再点击上传。
5. 上传结束后断开 GPIO0 与 GND，再次复位。
6. 串口监视器设为 `115200`，正常时会打印摄像头热点总控页 `http://192.168.8.1/`；连上 ESP8266 后还会打印兼容地址 `192.168.4.250`。

烧录完成后摄像头推荐热点参数：

- SSID：`ESP32-CAM-VIDEO`
- 密码：`12345678`
- 总控页：`http://192.168.8.1/`
- Wi-Fi 信道：6

## 5. 启动顺序与验证

1. 两块板可以任意顺序上电；它们会在固定信道 6 互联，失败后每 30 秒重试一次。
2. 手机连接 `ESP32-CAM-VIDEO`，若系统提示“无互联网”，选择仍然保持连接。
3. 访问 `http://192.168.8.1/status`；手机和 ESP8266 都接入后，`apClients` 通常至少为 `2`。
4. 打开 `http://192.168.8.1/`，上方应出现画面，下方应自动载入 ESP8266 控制台。
5. 兼容入口测试：改连 `ESP8266-SMART-DRIVE`，明确输入 `http://192.168.4.1/`，页面顶部也应出现视频。

## 6. 常见问题

- 总控页有画面但下方没有控制台：等待 10 秒后刷新 `http://192.168.8.1/`，并检查 `status` 中 `apClients`；确认两个工程中的 `ESP32-CAM-VIDEO` 名称和密码一致。
- 原 ESP8266 页面控制正常但没有画面：分别测试 `http://192.168.4.250/status` 和 `http://192.168.4.250:81/stream`；确认两个工程中的 `ESP8266-SMART-DRIVE` 名称和密码一致。
- 手机能看到热点但网页打不开：关闭移动数据或为该热点选择“仍然连接”，关闭浏览器的“始终使用 HTTPS”，再明确输入 `http://192.168.4.1/`。
- 电脑扫描不到热点：ESP8266 只支持 2.4 GHz；将无线网卡首选频段改为“自动/2.4 GHz”，删除同名旧网络后重新扫描。如果手机端热点也时有时无，优先检查 ESP8266 的 5 V/3.3 V 供电和 USB 线。
- 摄像头反复重启或出现棕断电提示：优先更换短而粗的供电线并使用 5 V / 1 A 以上电源。
- 上传 ESP32-CAM 一直显示 `Connecting...`：确认 GPIO0 已接地后再复位，且 TX/RX 已交叉连接。
- 画面倒置或镜像：在 ESP32-CAM 工程中把 `set_vflip` 或 `set_hmirror` 的第二个参数改为 `1`。
- 延迟或掉帧明显：当前默认使用偏流畅的 CIF 400×296、JPEG 质量 16；不要把摄像头贴近大电流电机或电机驱动器天线区域，并确保手机、ESP8266、ESP32-CAM 距离较近。

## 7. 修改前备份

修改前的 ESP8266 工程 ZIP 备份仅保留在原开发电脑，不纳入 GitHub 源码仓库：

`ESP8266_智能驾驶控制端/备份/ESP8266_修改前_20260726_原始工程.zip`

SHA-256：`B734A6BA6CD9273FD6C9FD8DF65FFF15B58C785A941B613BC8BBA96B359DA3C8`
