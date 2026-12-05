# 第三方组件说明

本项目原创源码、项目文档和原创资源按根目录 `LICENSE` 中的 MIT 协议发布。第三方组件及其衍生内容继续遵循各自的版权和许可声明；项目 MIT 协议不改变这些组件的授权。

## 仓库内随附的组件

### Gradle Wrapper

- 文件：`smart-drive-client/gradle/wrapper/gradle-wrapper.jar`
- 上游：[Gradle](https://github.com/gradle/gradle)
- 许可证：Apache License 2.0。
- 完整协议：[LICENSES/Apache-2.0.txt](LICENSES/Apache-2.0.txt)，从随附 JAR 的 `META-INF/LICENSE` 原样提取；JAR 内原始声明保持不变。
- 用途：下载并启动由 `gradle-wrapper.properties` 指定的 Gradle，属于构建引导工具。

## 在开发者本机获取的依赖

ESP-IDF、Arduino ESP32 / ESP8266 开发板包、JDK、Android SDK，以及 Gradle 解析的 Kotlin、Compose、AndroidX、Ktor、Coroutines 等依赖均未随本仓库分发。实际版本以工程脚本、配置和开发环境为准；其许可证以对应上游发布内容为准。

客户端直接依赖的版本可在 `smart-drive-client/build.gradle.kts` 和 `smart-drive-client/composeApp/build.gradle.kts` 查看。构建出的安装包及其传递依赖不包含在本源码仓库内。

后续引入第三方源码、字体、图片或库时，请同时保留上游声明，并在此补充来源、文件路径与许可信息。
