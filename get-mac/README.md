# ESP-NOW MAC 地址读取程序

该工程通过串口重复输出芯片的 Wi-Fi STA MAC。当前控制器和小车均使用 STA 接口进行 ESP-NOW 通信，因此配置对端地址时必须使用这里输出的 STA MAC。

## 使用方法

1. 分别把该工程烧录到两块需要建立 ESP-NOW 通信的 ESP32-S3。
2. 使用 `115200 baud, 8N1` 打开串口监视器。
3. 记录每块板输出的 `Address`。
4. 将 A 板的地址填入 B 板的对端 MAC 配置，将 B 板的地址填入 A 板。
5. `C array` 一行可以直接复制进源码中的 `uint8_t peer_mac[6]`。

示例输出：

```text
[GET-MAC] ESP-NOW Wi-Fi STA MAC
[GET-MAC] Address : 34:85:18:12:34:56
[GET-MAC] C array : {0x34, 0x85, 0x18, 0x12, 0x34, 0x56}
```

程序每 2 秒输出一次，打开串口较晚也不会错过。不要使用 SoftAP MAC、蓝牙 MAC 或包装盒标签地址替代本程序输出的 STA MAC。
