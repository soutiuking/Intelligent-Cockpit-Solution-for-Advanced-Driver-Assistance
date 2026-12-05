# 智能驾驶原生客户端

同一套 Kotlin Compose Multiplatform 源码同时生成：

- Android 可安装 APK；
- Windows 自带 Java 运行时的便携版程序。

界面沿用 ESP8266 网页的深蓝驾驶舱设计，视频改为原生 MJPEG 接收。网络读取、JPEG 解码、车辆遥测和按钮操作互相独立；视频解码跟不上时只保留最新帧，不积压旧画面。

## 功能

- ESP32-CAM 实时画面，显示接收 FPS、渲染 FPS、码率、解码时间和丢弃旧帧数；
- 流畅 `320×240 / JPEG 18`、均衡 `400×296 / JPEG 16`、清晰 `640×480 / JPEG 12` 三档切换；
- 速度表、方向盘、踏板、挡位、设备连接、当前模式和事件；
- 自动磁盘环形行车日志：同步记录原始 JPEG 画面、10 Hz 油门/刹车、实际/目标速度、
  挡位、人工/智能驾驶模式、阿克曼角和物理方向盘转角；默认保留并导出最近 20 分钟，
  软件内可在 1～60 分钟间调整；
- 日志提供省空间 1 fps、均衡 2 fps、较清晰 5 fps 三档，导出 ZIP 内含离线
  `viewer.html`、逐帧 JPEG、`telemetry.csv` 和 `frame_index.csv`；
- 导出完成后可点击“在软件中打开记录”，Android 和 Windows 均可直接在客户端内按时间轴
  回放画面，同步查看速度、油门、刹车、驾驶模式和方向盘角度，无需手动解压或打开浏览器；
- 接管、驾驶员确认、辅助驾驶接受/拒绝、停止控制、恢复人驾、机械零点和急停；
- Android、Windows 客户端均可在 ESP8266 端选择“固定示例程序”或“外部电位器控制器”；
  当前外部硬件为力反馈方向盘意图控制器，客户端显示其在线状态、UDP 端点、热点、当前操作
  步骤及最近一次回人驾原因；
- 一个方向盘范围切换按钮可在正常 1440°（±720°）与演示 720°（±360°）之间切换；
  客户端显示的是 ESP32-S3 应答/状态回报，只有人驾停车、N 挡并回中时允许切换；
- 固定模拟智能驾驶与 14 项通信诊断；
- ESP32-CAM 热点和 ESP8266 热点两种拓扑一键切换。
- 启动及网络切换后自动探测两种热点地址；连接 ESP8266 热点时会自动改用 `192.168.4.250:81/stream`。
- 顶部“选择 Wi-Fi”会打开 Android/Windows 系统网络面板；选择热点并返回软件后自动刷新，也可随时点击“刷新连接”强制重建全部连接。
- Android 返回软件时会将客户端通信明确绑定到当前 Wi-Fi，避免无互联网热点被移动网络抢占。
- 视频连续 5 秒没有数据会自动重连并显示实际地址，不再无限停留在“正在连接”。
- MJPEG 使用真正的流式响应读取，收到 HTTP 响应头后立即解析第一帧，不再等待永不结束的视频响应体。
- 切换画质前会暂时释放 MJPEG 连接，摄像头忙时自动重试，切换完成后自动恢复画面；接口缺失或 PSRAM 不可用时会显示明确原因。
- Android 启动图标、Windows EXE 和窗口图标均使用项目 `assets/cat-app-icon.png` 中的猫咪照片。

## 推荐连接方式

1. 手机或电脑连接 `ESP32-CAM-VIDEO`，密码 `12345678`。
2. 打开客户端，选择顶部的“摄像头热点”。
3. 客户端直接访问摄像头 `192.168.8.1` 和控制端 `192.168.8.250`。

兼容模式可连接 `ESP8266-SMART-DRIVE`（密码 `12345678`），然后选择“8266 热点”。对应摄像头为 `192.168.4.250`，控制端为 `192.168.4.1`。兼容模式的视频需要经过 ESP8266 AP 转发，不建议作为正式运行入口。

ESP32-CAM 当前 MJPEG 服务建议只保留一个观看端。使用软件前，请关闭浏览器中正在播放画面的网页标签页（仅最小化浏览器不会释放视频连接），再在软件中点击“重连画面”。

## 安全说明

- 固件所有控制路由都会返回 `{"ok":true}`，即使真实动作被安全状态拒绝。客户端不会把这个响应当成动作完成，而会重新读取 `/state` 的模式和事件。
- 急停始终优先，可中断客户端正在等待的普通 HTTP 操作。
- 设置机械零点要求人驾、方向盘端在线、车辆状态已知、速度为 0、N 挡和二次确认，随后仍需按 ESP32-S3 GPIO37。
- “开始示例”会真实下发 D/R/N 挡、速度和转角，不是单纯 UI 动画。
- 切换控制来源由 ESP8266 执行；切换时固件先释放当前智能驾驶。选择外部来源后，只有外部控制器在线并完成原有双端确认，客户端才允许发起接管。
- 外部控制器在智能驾驶状态下 GPIO35/36 同时按下会立即把目标速度归零；持续 3 秒后发送释放请求。GPIO38 直接释放控制权，GPIO0 发送急停意图。
- 客户端不能替代 ESP32-S3 的最终安全裁决。真实车辆使用前必须先在断开执行器的安全台架验证。
- 人驾/智驾的速度和转角过渡只在 ESP32-S3 方向盘端执行；ESP8266 与本客户端仅发送、
  监管或记录，不承担过渡算法，避免网络中断改变本地安全行为。

## 行车日志导出位置

- Windows：`文档/SmartDriveLogs/SmartDriveLog_<时间戳>.zip`；
- Android：应用专属外部文档目录 `Documents/SmartDriveLogs`，无需申请公共存储权限；
- 未导出的环形缓存写在临时/缓存目录，超过设置时长会逐帧删除，应用下次启动会建立新缓存；
- JPEG 已由摄像头压缩，软件通过降低记录帧率控制主要存储占用，ZIP 再压缩 CSV、索引和播放器。

## 项目结构

```text
composeApp/src/commonMain     共用 UI、状态机、HTTP API、MJPEG 接收
composeApp/src/androidMain    Android Activity、JPEG 解码和网络引擎
composeApp/src/desktopMain    Windows 入口、JPEG 解码和网络引擎
scripts/build-all.bat         同时生成 APK 和 Windows 便携包
scripts/run-windows.bat       从源码运行 Windows 客户端
artifacts/                    最终安装包与 SHA-256
```

## 本项目使用的本地工具

构建使用以下本地工具，不要求安装 Flutter 或 Visual Studio。`.tooling/` 和下载包不纳入 Git；其他电脑克隆后需要自行准备：

- JDK 17：电脑已有的 Microsoft OpenJDK；
- Gradle 8.10.2：可放在仓库根目录 `.tooling/gradle`，也可由已提交的 Wrapper 下载；
- Android SDK：仓库根目录 `.tooling/android-sdk`；
- Android Platform 35、Build Tools 35.0.0 和 Platform Tools 37.0.0。

编译 APK 本身不依赖 Platform Tools；安装后可通过 USB 执行 `adb install` 或查看 `logcat`。

## 从源码构建

在 PowerShell 中运行：

```powershell
# 在仓库根目录执行
Set-Location smart-drive-client
.\scripts\build-all.bat
```

输出：

```text
artifacts/SmartDriveClient-android-debug.apk
artifacts/SmartDriveClient-windows-portable.zip
artifacts/SHA256SUMS.txt
```

Windows ZIP 解压后运行 `SmartDriveClient/SmartDriveClient.exe`，不需要另外安装 Java。Android APK 是可直接侧载的测试签名版本；在手机中允许当前文件管理器“安装未知应用”后即可安装。

整个 `artifacts/` 目录仅保存本地构建结果，不上传到源码仓库；从 GitHub 克隆后需自行构建安装包。

## 运行调试版 Windows 客户端

```powershell
.\scripts\run-windows.bat
```

如果 Windows Defender 防火墙询问网络权限，只需要允许“专用网络”。没有商业代码签名的便携 EXE 首次运行可能出现 SmartScreen 提示。

## 固件要求

三档画质切换需要烧录本仓库更新后的 `ESP32CAM_视频端/ESP32CAM/ESP32CAM.ino`。旧摄像头固件仍可显示视频，但画质按钮会报告接口不存在。ESP8266 应烧录 `ESP8266_智能驾驶控制端/ESP8266/ESP8266.ino`。
