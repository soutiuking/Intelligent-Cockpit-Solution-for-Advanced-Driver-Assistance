# 力反馈方向盘与控制权接管原型系统

**Intelligent Cockpit Solution for Advanced Driver Assistance**

[霁泽入微 · 工作室门户](https://soutiuking.github.io/) · [GitHub 仓库](https://github.com/soutiuking/Intelligent-Cockpit-Solution-for-Advanced-Driver-Assistance) · [MIT 开源协议](LICENSE)

基于 ESP32-S3、ESP8266、ESP32-CAM 和 Kotlin Compose 的智能驾驶交互原型，覆盖力反馈方向盘、踏板与换挡、小车执行、驾驶控制权接管、实时视频和行车日志回放。

本仓库公开现有工程的完整应用源码、资源、配置基线、构建脚本及文档。项目原创内容采用 **MIT 协议**，允许使用、修改、再发布和商业使用，按协议保留版权及许可声明。第三方组件保留原有许可证，见 [第三方说明](THIRD_PARTY_NOTICES.md)。

## 已实现功能

- 方向盘电机通信、回零、自检、回中及力反馈控制。
- 踏板输入、N/R/D 换挡和 ESP-NOW 小车控制。
- 人驾 / 智驾控制权协商、本地确认、主动释放、急停与通信超时处理。
- 外部方向盘意图控制器与 ESP8266 网页控制台。
- ESP32-CAM MJPEG 视频与画质档位切换。
- Android / Windows 原生客户端：车辆遥测、控制交互、环形行车日志与回放。

## 系统结构

```text
Android / Windows 客户端或浏览器
  ├─ Wi-Fi → ESP32-CAM：视频流与热点入口
  └─ Wi-Fi → ESP8266：网页、状态与接管请求
                ├─ UDP ← 外部意图控制器（kongzhiq）
                └─ UART ↔ 主力反馈方向盘（kongzhiq - lifank）
                              ├─ 电机、OLED、踏板与按键
                              └─ ESP-NOW ↔ 小车执行端（zhixingqi）
```

ESP32-S3 主方向盘承担本地电机控制与最终状态裁决。模块分工见 [系统架构](docs/ARCHITECTURE.md)。

## 源码目录

| 路径 | 内容 |
| --- | --- |
| `kongzhiq - lifank/` | 主力反馈方向盘 ESP-IDF 工程 |
| `zhixingqi/` | 阿克曼小车执行端 ESP-IDF 工程 |
| `kongzhiq/` | 外部智能驾驶意图控制器 ESP-IDF 工程 |
| `get-mac/` | ESP-NOW STA MAC 地址读取工程 |
| `ESP8266_智能驾驶控制端/ESP8266/` | ESP8266 Arduino 工程 |
| `ESP32CAM_视频端/` | 标准 OV2640 与 OV5640 优化版 Arduino 工程 |
| `smart-drive-client/` | Android / Windows 共用 Kotlin 客户端与测试 |
| `docs/` | 架构、构建与源码管理说明 |
| `scripts/`、`.githooks/` | 源码仓库检查工具和 Git 钩子 |
| `LICENSE`、`LICENSES/` | 项目及随附第三方组件的许可证 |

## 开始使用

1. 阅读 [构建与运行指南](docs/BUILD.md)，准备 ESP-IDF、Arduino 或客户端构建环境。
2. 按工程分别构建；主力反馈方向盘为 `kongzhiq - lifank/`，外部控制器为 `kongzhiq/`。
3. 根据实物接线和设备 STA MAC 修改对应配置，烧录并完成台架验证。
4. 推荐将手机或电脑连接摄像头热点 `ESP32-CAM-VIDEO`，打开 `http://192.168.8.1/`，或使用客户端。

这是硬件交互原型；本次仓库整理未重新烧录或进行硬件验证。功能与接线细节以源码、模块说明及实物为准。

## 文档导航

| 文档 | 用途 |
| --- | --- |
| [构建与运行](docs/BUILD.md) | 环境、构建命令、输出位置与运行入口 |
| [系统架构](docs/ARCHITECTURE.md) | 模块与通信链路 |
| [源码管理与首次推送](docs/源码管理.md) | 仓库初始化状态、检查和手动上传 |
| [主方向盘说明](kongzhiq%20-%20lifank/main/README.md) | 电机、状态机、机械零点与 GPIO |
| [Arduino 烧录与组网](Arduino烧录与组网说明.md) | ESP8266 / 摄像头烧录及网络 |
| [客户端说明](smart-drive-client/README.md) | Android / Windows 功能、构建及日志 |
| [控制帧协议](ESP8266-ESP32S3控制帧协议设计.md) | ESP8266 ↔ ESP32-S3 协议 |
| [调试笔记](ESP32-S3电位器方向盘与阿克曼小车调试笔记.md) | 接线与调试记录 |
| [答辩准备](嵌赛答辩准备_智能驾驶力反馈方向控制系统.md) | 项目阐述与答辩资料 |
| [演示与问答](复赛现场演示与答辩问答重点.md) | 现场演示和问题记录 |

调试与答辩资料保留了开发时记录，部分段落描述历史版本；当前行为以源码及模块 README 为准。

## 源码管理

仓库只提交源码、资源和必要的构建配置。`build/`、`artifacts/`、SDK、JDK、下载包、编译缓存和本机配置保存在开发者电脑。

`gradle-wrapper.jar` 是用于启动 Gradle 的第三方构建引导工具，是仓库唯一保留的 JAR，便于其他人从源码构建。APK、固件和 Windows 便携程序均不进入源码仓库。

```powershell
git config core.hooksPath .githooks
python scripts/check-source-tree.py
```

贡献方式见 [CONTRIBUTING.md](CONTRIBUTING.md)。问题反馈请使用仓库 Issues；工作室信息见 [霁泽入微门户](https://soutiuking.github.io/)。
