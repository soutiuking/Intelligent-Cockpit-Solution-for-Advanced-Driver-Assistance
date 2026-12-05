# ESP32-S3 LoadProhibited 崩溃排查学习笔记

## 一、问题现象

ESP32-S3 控制器项目，握手成功后 OLED 显示 "okok1/okok2"，随即系统崩溃重启，无限循环。

### 串口日志

```
I (3635) sender: Entering handshake phase
I (4175) sender: Handshake OK → CONNECTED
I (5665) sender: CONNECTED → RUNNING
Guru Meditation Error: Core  0 panic'ed (LoadProhibited). Exception was unhandled.

Core  0 register dump:
PC      : 0x42015af1
A2      : 0x0700f24c
A7      : 0x0700f24c
EXCVADDR: 0x0700f2b0
```

---

## 二、如何通过日志判断问题

### 2.1 先看异常类型

| 异常类型 | 含义 |
|---------|------|
| **LoadProhibited** | CPU 试图从**非法地址读取**数据 |
| **StoreProhibited** | CPU 试图向**非法地址写入**数据 |
| **InstrFetchProhibited** | CPU 试图从**非法地址取指令**（函数指针损坏） |

本案例是 `LoadProhibited`，说明某条指令试图读取地址 `0x0700f2b0`。

### 2.2 分析 EXCVADDR（崩溃地址）

```
EXCVADDR: 0x0700f2b0
```

ESP32-S3 内存映射：

| 地址范围 | 用途 |
|---------|------|
| `0x3C000000 ~ 0x3DFFFFFF` | DROM（Flash 只读数据，字库/常量） |
| `0x3FC80000 ~ 0x3FDFFFFF` | SRAM（全局变量/堆/栈） |
| `0x40370000 ~ 0x4037FFFF` | IRAM（代码） |
| `0x0700xxxx` | **无映射，非法地址** |

`0x0700f2b0` 不属于任何有效区域 → 说明**某个指针被破坏**，存了一个垃圾地址。

### 2.3 分析寄存器值（关键！）

```
A2 = 0x0700f24c    ← 函数第一个参数
A7 = 0x0700f24c    ← 同上（被调用函数保留了调用者的参数）
EXCVADDR = 0x0700f2b0
```

关键计算：`0x0700f2b0 - 0x0700f24c = 0x64 = 100`

这意味着：函数收到了一个指针参数（A2），然后在读取该指针偏移 100 字节处的内容时崩溃了。**这个指针本身就是一个非法地址**。

### 2.4 结合代码分析时间线

```
5665ms → "CONNECTED → RUNNING"     ← 这条 ESP_LOGI 成功执行
                                  ← 紧接着崩溃（同一个循环周期）
```

**时间线推理**：
- CONNECTED 阶段（显示 okok）：正常
- RUNNING 阶段**首次执行**：崩溃
- RUNNING 阶段独有的代码：`angle_ctrl_read()`、`speed_ctrl_update()`、`send_data()`、`display_running()`

但 ESP_LOGI 在 RUNNING 状态检查的 if 语句内，输出 "CONNECTED → RUNNING" 后，**下一步是 `vTaskDelay(10)`**，然后才进入 RUNNING 的数据发送分支。所以崩溃发生在 **10ms 后的第一次数据发送**。

---

## 三、为什么会出现这个问题

### 3.1 根本原因：OLED_GRAM 数组越界写入

```c
uint8_t OLED_GRAM[128][4];  // 全局数组，128列 × 4页
```

`display_running()` 中绘制温度符号（°）：

```c
uint8_t x_pos = strlen(buf) * 8;  // "Angle: -23.5" = 12字符 → x_pos = 96
OLED_DrawPoint(x_pos + 3, 1, 1);  // 96+3 = 99，OK
```

但如果角度值更大（如 `-45.0` 格式为 14 字符），`x_pos = 112`，`x_pos + 3 = 115`，仍然 < 128，没问题。

**真正的问题**：`OLED_DrawPoint` 原始代码**完全没有边界检查**：

```c
// 原始代码（有 bug）
void OLED_DrawPoint(uint8_t x, uint8_t y, uint8_t t)
{
    uint8_t i = y / 8;
    uint8_t m = y % 8;
    uint8_t n = 1 << m;
    if(t) {
        OLED_GRAM[x][i] |= n;   // ← 如果 x >= 128，越界写入！
    } else {
        OLED_GRAM[x][i] &= ~n;
    }
}
```

### 3.2 越界写入如何导致崩溃

内存布局（推测）：

```
地址递增方向 →

┌──────────────────┬─────────────┬───────────────┬──────────────┐
│  OLED_GRAM       │  g_rx_flag  │  g_rx_type    │  其他全局变量  │
│  [128][4]=512B   │  (1B)       │  (1B)         │  ...         │
└──────────────────┴─────────────┴───────────────┴──────────────┘
  起始地址: 0x3FC8xxxx            被越界写入破坏
```

当 `x >= 128` 时，`OLED_GRAM[x][i]` 写入了**相邻的全局变量区域**，破坏了 ESP-NOW 回调使用的 volatile 变量或其他关键数据。下一次函数调用时，被破坏的指针值 `0x0700f24c` 被当作参数传入，读取其偏移 100 字节处（`0x0700f2b0`）时触发 LoadProhibited。

### 3.3 为什么只在 RUNNING 阶段崩溃

| 阶段 | 调用的函数 | 是否触发越界 |
|------|-----------|------------|
| HANDSHAKE | `display_two_lines("TX...", "Hand...")` | 不会，字符串短，x 值小 |
| CONNECTED | `display_two_lines("okok1", "okok2")` | 不会，字符串很短 |
| **RUNNING** | `display_running(angle, speed)` | **可能**，角度字符串较长 + 绘制 ° 符号 |

---

## 四、为什么这样修复

### 4.1 根本修复：在 OLED_DrawPoint 加边界检查

```c
void OLED_DrawPoint(uint8_t x, uint8_t y, uint8_t t)
{
    if (x >= 128 || y >= 32) return;  // ← 新增：128x32 边界保护
    uint8_t i = y / 8;
    uint8_t m = y % 8;
    uint8_t n = 1 << m;
    if(t) {
        OLED_GRAM[x][i] |= n;
    } else {
        OLED_GRAM[x][i] &= ~n;
    }
}
```

**为什么这样做**：
- `OLED_DrawPoint` 是最底层的像素操作函数，所有显示都经过它
- 在这里加边界检查，一次性保护所有调用者
- 性能影响极小（多一次比较指令，纳秒级）

### 4.2 辅助修复：OLED_ShowString 加宽度检查

```c
void OLED_ShowString(uint8_t x, uint8_t y, const char *chr, uint8_t size1, uint8_t mode)
{
    uint8_t char_width = (size1 == 8) ? 6 : (size1 / 2);
    while((*chr >= ' ') && (*chr <= '~')) {
        if (x + char_width > 128) break;  // ← 新增
        OLED_ShowChar(x, y, *chr, size1, mode);
        x += char_width;
        chr++;
    }
}
```

**为什么这样做**：
- 字符串可能比屏幕宽，需要截断
- 避免无意义的越界尝试

### 4.3 辅助修复：display_running 中 ° 符号绘制加保护

```c
uint8_t x_pos = strlen(buf) * 8;
if (x_pos + 4 < 128) {  // ← 新增：确保有空间绘制 4 像素宽的 ° 符号
    OLED_DrawPoint(x_pos + 1, 0, 1);
    // ...
}
```

**为什么这样做**：
- 即使 OLED_DrawPoint 有边界检查，提前判断可以避免无意义的函数调用
- 代码意图更清晰

---

## 五、如何避免这种情况发生

### 5.1 编码规范

| 规则 | 说明 |
|------|------|
| **访问数组前必须检查索引** | 特别是 `uint8_t` 类型的索引，无符号溢出不会报错 |
| **全局数组后添加保护字节** | `uint8_t OLED_GRAM[128][4 + 1]; // +1 防越界` |
| **snprintf 目标缓冲区留余量** | `char buf[32]` 而不是刚好够用的 `buf[22]` |
| **使用 `const` 标记只读数据** | 字库等 Flash 数据用 `const`，编译器会检查非法写入 |

### 5.2 调试技巧

#### 技巧 1：地址反查变量

```
EXCVADDR: 0x0700f2b0
A2:       0x0700f24c
```

- 用 `nm` 或 `idf.py size` 查看 ELF 符号表，看哪个变量在崩溃地址附近
- 命令：`xtensa-esp32s3-elf-nm build/project.elf | sort | grep 0x3FC8`

#### 技巧 2：Backtrace 解析

```
Backtrace: 0x42015aee:0x3fca6c90 0x4200b66f:0x3fca6cc0 ...
```

- 使用 ESP-IDF 工具解析：`idf.py monitor` 会自动解析
- 或手动：`xtensa-esp32s3-elf-addr2line -e build/project.elf 0x42015af1`

#### 技巧 3：内存保护（Memprot）

ESP32-S3 支持硬件内存保护，可以在越界时立即触发异常：

```c
// 在 menuconfig 中启用
CONFIG_ESP_SYSTEM_MEMPROT_FEATURE=y
```

#### 技巧 4：添加调试打印

```c
// 在可疑函数入口添加
ESP_LOGI(TAG, "display_running: angle=%.1f speed=%.1f", angle, speed);

// 在 OLED_DrawPoint 中临时添加
if (x >= 128 || y >= 32) {
    ESP_LOGE(TAG, "OLED_DrawPoint OOB: x=%d y=%d", x, y);
    return;
}
```

### 5.3 代码审查清单

- [ ] 所有数组访问是否有索引边界检查？
- [ ] `uint8_t` 索引是否会溢出（0-255 循环）？
- [ ] `snprintf` 缓冲区是否足够大？
- [ ] 函数指针是否可能为 NULL？
- [ ] 中断回调中的操作是否安全（不可阻塞、不可调用非 ISR-safe 函数）？
- [ ] 全局变量是否可能被多个上下文同时访问？

---

## 六、总结

```
日志分析思路：

异常类型 → 崩溃地址 → 寄存器值 → 时间线 → 代码定位
   ↓            ↓          ↓          ↓          ↓
LoadProhibited  0x0700...  A2=非法指针  RUNNING阶段  OLED_DrawPoint
```

**核心教训**：

1. **数组越界是嵌入式崩溃的第一杀手** — C 语言不检查数组边界，越界写入会静默破坏相邻变量
2. **日志是最好的调试工具** — 通过崩溃地址 + 寄存器值 + 时间线，可以精确定位问题
3. **防御性编程** — 底层函数必须做边界检查，不能假设调用者传入合法参数
4. **内存布局意识** — 全局变量紧挨着存放，一个越界可能破坏完全不相关的变量

---

## 七、ESP-NOW 通信超时问题排查

### 7.1 问题现象

修复 LoadProhibited 后，系统不再崩溃，但出现通信超时循环：

```
I (3625) sender: Entering handshake phase
I (4165) sender: Handshake OK → CONNECTED
I (5655) sender: CONNECTED → RUNNING
W (7155) sender: Timeout → HANDSHAKE    ← 1500ms后超时（CONN_TIMEOUT_MS=3000ms）
I (7635) sender: Handshake OK → CONNECTED
I (9135) sender: CONNECTED → RUNNING
W (11625) sender: Timeout → HANDSHAKE   ← 再次超时
```

### 7.2 超时机制分析

```
┌─────────────────────────────────────────────────────────────────┐
│                        发送端状态机                              │
├─────────────────────────────────────────────────────────────────┤
│ HANDSHAKE: 每500ms发HB_REQ，等待HB_RSP                          │
│     ↓ 收到HB_RSP                                                │
│ CONNECTED: 显示"okok1/okok2" 1.5秒，不发任何包                    │
│     ↓ 1.5秒后                                                   │
│ RUNNING: 每50ms发DATA包，等待keepalive                           │
│     ↓ 3秒没收到任何包 → Timeout → 回到HANDSHAKE                  │
└─────────────────────────────────────────────────────────────────┘

┌─────────────────────────────────────────────────────────────────┐
│                        接收端状态机                              │
├─────────────────────────────────────────────────────────────────┤
│ 等待HB_REQ: 收到后回复HB_RSP，标记已连接                         │
│     ↓                                                           │
│ 已连接: 每1秒发KEEPALIVE，检查数据超时                            │
│     ↓ 3秒没收到任何包 → Timeout → 停止电机，断开连接               │
└─────────────────────────────────────────────────────────────────┘
```

### 7.3 超时根因分析

**关键时间线：**

```
T=0ms:    发送端发HB_REQ → 接收端回复HB_RSP → 握手成功
T=0ms:    接收端 g_last_data_time = 0 (当前时间)
T=0ms:    发送端进入CONNECTED阶段（不发任何包）
T=1000ms: 接收端发KEEPALIVE（但发送端不处理，因为还在CONNECTED）
T=1500ms: 发送端进入RUNNING阶段
T=2000ms: 接收端检查超时：elapsed = 2000ms > NO_DATA_TIMEOUT(2000ms)
          → 接收端断开连接，停止发KEEPALIVE
T=3000ms: 发送端检查超时：elapsed = 3000ms > CONN_TIMEOUT_MS(3000ms)
          → 发送端回到HANDSHAKE
```

**根本原因：** 接收端在 CONNECTED 阶段没有收到任何包，`g_last_data_time` 不更新，导致提前超时断开。

### 7.4 修复方案

**方案 1：接收端超时时间 > 发送端超时时间**

```c
#define NO_DATA_TIMEOUT   3000  // 改为3000ms，≥ 发送端CONN_TIMEOUT_MS
```

**方案 2：任何有效包都重置超时计时器**

```c
static void on_data_recv(const esp_now_recv_info_t *info, const uint8_t *data, int len)
{
    // ... 处理HB_REQ/DATA/KEEPALIVE ...

    /* 关键修复：任何有效包都重置活动时间 */
    g_last_data_time = esp_timer_get_time();
}
```

**方案 3：接收端添加 OLED 调试显示**

```c
// 初始化时
OLED_Init();
display_two_lines("RX Waiting...", "for Handshake");

// 握手成功后
if (g_connected) {
    display_running(g_rx_speed, g_rx_angle);
}

// 超时断开后
display_two_lines("DISCONNECTED", "Timeout!");
```

### 7.5 调试工具：OLED 实时显示

在被控端添加 OLED 显示，可以实时观察：

| 状态 | OLED 第一行 | OLED 第二行 |
|------|-------------|-------------|
| 等待握手 | `RX Waiting...` | `for Handshake` |
| 已连接 | `Angle: -23.5` | `Speed: 150` |
| 超时断开 | `DISCONNECTED` | `Timeout!` |

### 7.6 串口调试日志

```c
// 超时时打印详细信息
ESP_LOGW(TAG, "Data timeout, motors stopped (elapsed=%lld ms)", elapsed_ms);
```

### 7.7 超时问题排查清单

- [ ] 接收端 `NO_DATA_TIMEOUT` 是否 ≥ 发送端 `CONN_TIMEOUT_MS`？
- [ ] `on_data_recv` 是否在所有分支都重置 `g_last_data_time`？
- [ ] 接收端是否正确发送 KEEPALIVE？（检查 `g_connected` 标志）
- [ ] 发送端是否正确接收 KEEPALIVE？（检查 `on_data_recv` 处理逻辑）
- [ ] 是否有 OLED 显示辅助调试？

---

## 八、整体调试思路总结

### 8.1 调试流程图

```
问题发生
    ↓
能否复现？ ─── 否 → 添加日志，等待复现
    ↓ 是
观察现象
    ↓
┌───────────────────────────────────────┐
│  现象类型                              │
├───────────────────────────────────────┤
│ 1. 系统崩溃重启 → 见第二~六章          │
│ 2. 通信超时循环 → 见第七章             │
│ 3. 功能异常    → 添加OLED/串口调试     │
└───────────────────────────────────────┘
    ↓
分析日志
    ↓
定位根因
    ↓
修复验证
```

### 8.2 常用调试手段

| 手段 | 适用场景 | 优点 | 缺点 |
|------|---------|------|------|
| **串口日志** | 所有问题 | 详细信息，可记录 | 需要电脑连接 |
| **OLED 显示** | 现场调试 | 无需电脑，实时可见 | 信息有限 |
| **LED 指示** | 状态指示 | 简单直观 | 只能表示布尔状态 |
| **GDB 调试** | 复杂 bug | 可断点、单步 | 配置复杂 |
| **Backtrace 解析** | 崩溃问题 | 精确定位崩溃位置 | 需要 ELF 文件 |

### 8.3 ESP32-S3 调试命令速查

```bash
# 编译并查看内存使用
idf.py build
idf.py size

# 监控串口（自动解析 Backtrace）
idf.py monitor

# 手动解析崩溃地址
xtensa-esp32s3-elf-addr2line -e build/project.elf 0x42015af1

# 查看符号表
xtensa-esp32s3-elf-nm build/project.elf | sort | grep 0x3FC8

# 启用内存保护（menuconfig）
CONFIG_ESP_SYSTEM_MEMPROT_FEATURE=y
```

### 8.4 调试经验总结

1. **先看日志，再看代码** — 日志能告诉你"发生了什么"，代码告诉你"为什么发生"
2. **时间线分析很重要** — 把日志时间戳列出来，看事件顺序
3. **边界条件最容易出错** — 数组越界、超时阈值、状态转换边界
4. **OLED 是嵌入式调试利器** — 无需电脑，现场就能看到状态
5. **防御性编程** — 底层函数加边界检查，避免"调用者传错参数"导致崩溃

---

## 附录：项目文件结构

```
kongzhiq/                    # 控制器（发送端）
├── main/
│   ├── main.c              # 主程序（状态机 + ADC + ESP-NOW）
│   ├── oled.c/h            # OLED 驱动
│   ├── oledfont.h          # 字库
│   ├── angle_ctrl.c/h      # 方向盘角度读取
│   ├── speed_ctrl.c/h      # 油门/刹车读取
│   └── espnow_protocol.c/h # 通信协议
└── ...

zhixingqi/                   # 被控端（接收端）
├── main/
│   ├── main.c              # 主程序（ESP-NOW + PWM + OLED）
│   ├── oled.c/h            # OLED 驱动（新增）
│   ├── oledfont.h          # 字库（新增）
│   └── espnow_protocol.c/h # 通信协议
└── ...
```
