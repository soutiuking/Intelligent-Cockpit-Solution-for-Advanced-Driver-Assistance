# 构建与运行指南

仓库包含完整的应用源码和构建脚本；编译器、SDK、JDK 和第三方依赖需在本机准备。构建产物不会提交 Git。

## ESP32-S3：ESP-IDF 工程

工程目录为 `kongzhiq - lifank/`、`zhixingqi/`、`kongzhiq/` 和 `get-mac/`。当前配置基线来自 ESP-IDF 5.5.4、目标 ESP32-S3，配置中的 Flash 大小为 2 MB，烧录前需核对实物。

在已经激活 ESP-IDF 5.5.4 的终端中，从仓库根目录执行：

```powershell
Set-Location 'kongzhiq - lifank'
idf.py set-target esp32s3
idf.py build
# 按实际串口替换 COM7；确需烧录时再执行
idf.py -p COM7 flash monitor
```

其他三个工程进入各自目录后使用相同命令。`sdkconfig.defaults` 保留导出的配置基线，`sdkconfig` 和 `build/` 由 ESP-IDF 在本地生成。菜单配置更改可用 `idf.py save-defconfig` 导出，再检查差异后提交。

先阅读对应 README 和配置头文件，设置本地 GPIO、车辆参数与对端 STA MAC。MAC 读取工具使用方式见 [get-mac/README.md](../get-mac/README.md)。

## ESP8266 与 ESP32-CAM：Arduino 工程

在 Arduino IDE 中安装对应的 ESP8266 / ESP32 开发板包，打开以下工程之一：

- `ESP8266_智能驾驶控制端/ESP8266/ESP8266.ino`
- `ESP32CAM_视频端/ESP32CAM/ESP32CAM.ino`：AI Thinker ESP32-CAM / OV2640。
- `ESP32CAM_视频端/ESP32CAM_OV5640_Optimized/ESP32CAM_OV5640_Optimized.ino`：按 OV5640 实物选用。

板型、电平、PSRAM、下载接线与组网见 [Arduino 烧录与组网说明](../Arduino烧录与组网说明.md)。开发板包未在本仓库中锁定到经过重新验证的确切版本，请记录你实际编译和验证的版本。

## Android / Windows 客户端

客户端构建脚本以 Windows 为运行环境，使用 JDK 17、Gradle 8.10.2、Android SDK Platform 35 和 Build Tools 35.0.0。

1. 安装带 `jpackage` 的 JDK 17，并设置 `JAVA_HOME`。
2. 将 Android SDK 准备在仓库根目录 `.tooling/android-sdk/`，安装 `platforms;android-35` 和 `build-tools;35.0.0`。现有打包脚本使用这个目录。
3. 若已手动安装 Gradle 8.10.2，可放在 `.tooling/gradle/gradle-8.10.2/`；否则脚本使用已提交的 Gradle Wrapper 下载指定版本。
4. 首次构建需要网络下载 Gradle、插件及 Maven 依赖。

从仓库根目录执行：

```powershell
Set-Location smart-drive-client
.\scripts\build-all.bat
```

脚本在本地生成 `local.properties` 并构建 APK 和 Windows 便携程序，主要输出为：

```text
smart-drive-client/artifacts/SmartDriveClient-android-debug.apk
smart-drive-client/artifacts/SmartDriveClient-windows-portable.zip
smart-drive-client/artifacts/SHA256SUMS.txt
```

运行 Windows 调试客户端：

```powershell
# 在 smart-drive-client 目录中
.\scripts\run-windows.bat
```

在上述环境准备完成后，使用现有测试：

```powershell
.\gradlew.bat :composeApp:desktopTest
```

其他功能和日志位置见 [客户端 README](../smart-drive-client/README.md)。

## 仓库检查

从仓库根目录执行：

```powershell
python scripts/check-source-tree.py
python scripts/check-source-tree.py --history HEAD
```

第一条检查 Git 暂存区，第二条检查待发布历史。脚本拒绝构建产物、缓存、机器配置、密钥和大于 10 MiB 的单个文件，保留必要的 Gradle Wrapper 例外。

本次整理仅核对源码文件完整性、仓库内容和文档链接，不代表所有模块已在新目录重编译或通过硬件验证。
