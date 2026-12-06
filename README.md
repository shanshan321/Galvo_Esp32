# GalvoBridge ESP-IDF

ESP32-S3FH4R2 原生 ESP-IDF 固件。默认配置为 ESP-IDF v5.3.5、4 MB Flash、2 MB Quad PSRAM、240 MHz CPU 和 40 MHz SPI。

## 构建和烧录

在已加载 ESP-IDF v5.3.5 的终端执行：

```text
idf.py -B build-idf build
idf.py -B build-idf -p <BOOT_PORT> flash
```

首次构建会从组件仓库获取 `dependencies.lock` 指定的 TinyUSB 依赖。若组件管理器的默认缓存目录不可写，可将 `IDF_COMPONENT_CACHE_PATH` 指向有写权限的目录后再构建。

烧录端口和应用 CDC 端口可能不同。应用运行后占用原生 USB PHY。若应用 CDC 不能用于烧录，可按住 BOOT（GPIO0）复位进入 ROM 下载模式，再使用下载端口。诊断输出走 UART0（GPIO8 TX、GPIO9 RX，115200 8N1）。用 3.3 V USB 转串口模块接 GPIO8 → 模块 RX、GND → GND 就能收日志，模块 TX 可选接 GPIO9。坐标进入 USB CDC；CDC 的 921600 参数不限制 USB 线路速率。

如果 OpenOCD 提示 `esp_usb_jtag: device not found`，先结束调试会话。应用 CDC 和 USB Serial/JTAG 共用 USB PHY，应用运行时会重新枚举成 CDC 设备。用 BOOT + RESET 进入 ROM 下载模式，在 VS Code 选择重新枚举的下载端口，并使用 `ESP-IDF: Flash (UART)` 或上面的 `idf.py` 命令。Windows 上不要把应用 CDC 的端口号直接当作下载端口。

## 坐标协议和任务

[串口控制协议与常用指令示例](SERIAL_PROTOCOL.md)包含逐字节拆解、上位机组包和排查方法。

每帧为 `FF FF | N(2 字节) | X1 Y1 | … | XN YN`。点数和每个坐标轴为 16 位大端序，点数范围是 1～25,000。USB 解析通过 Core 0 的 TinyUSB 任务执行。已发布帧与正在播放帧各有独立缓冲，最新的完整帧会在下一个播放周期接管。断开或接收字节间隔达到 250 ms 时，清除半帧，最后一帧完整轨迹继续播放。

Core 1 的 DAC 输出任务由每 40 µs 的 GPTimer 事件唤醒。DAC 在每组 X/Y 写入后同时更新两路。首个有效帧到来之前，输出命令保持在 `0x8000 / 0x8000`。该协议保留原扫描行为，暂未接入闭环反馈。

## 激光串口命令

用应用 USB CDC（发送坐标的同一个 COM 口）以 HEX 模式发送完整命令，不加回车换行。激光命令可放在两帧坐标之间。GPIO3 为激光使能，高电平开启；GPIO0 仅用于进入 ROM 下载模式。

| 操作 | 发送字节 |
| --- | --- |
| 关 | `FF FF 00 00 4C 53 5A A5` |
| 开 | `FF FF 00 00 4C 53 A5 5A` |

`00 00` 是保留点数，之后是固定标记 `4C 53`、操作字节及其按位取反。开机默认关闭；SPI 报错或输出任务触发过载保护时强制关闭，恢复就绪后须重新发送开命令。没接 DAC 时，可断开激光负载，用万用表或逻辑分析仪观察 GPIO3 的电平。

## 验证

先断开激光负载。按原板要求确保 24 V 电源先于 USB 上电，或两路均上电后复位 ESP32。DAC 的硬件复位码为零，固件初始化完成后才写入中心。另测 24 V 晚到的情况，以确认板上实际行为。

用示波器同时观测 SCLK、SYNC、VOUTA 和 VOUTB。DAC 侧确认 SCLK 约 40 MHz，每个命令为 24 位，帧间 SYNC 至少保持 80 ns 高电平，并且第一帧期间 A 不变，第二帧两路一起开始变化。

先空载测至少 60 秒，检查无看门狗报警。中心或单点保持时，DAC 维持已锁存的电压，`held` 增加而 `writes` 可以是 0。再发一个多点轨迹（例如 `FF FF 00 04 7C 00 7C 00 84 00 7C 00 84 00 84 00 7C 00 84 00`），测实际逐点 SPI 提交的周期和漏拍。最后从应用 CDC 端口注入 200,000 B/s，每秒 25,000 个 8 字节单点帧，单独测接收压力：

```text
python -m pip install pyserial
python tools/usb_load.py COM9 --seconds 60
```

长轨迹的 HEX 文本可用以下工具发送。先关闭占用应用 CDC 端口的串口助手，工具会校验点数和帧长，再发送原始字节：

```text
python tools/send_xy_frame.py COM32 build/galvo-patterns/circle-test.hex.txt
```

发送后查看随后一组 UART0 日志，`frames` 应增加 1；多点帧会持续播放。

工具按批发送，测持续负载而不模拟逐点准时送达。UART0 每 5 秒输出 RX 吞吐、收帧和替换计数、漏拍、截止时间超限、SPI 错误、过载恢复次数（`recoveries`）、其中因 IDLE1 未调度而让出的次数（`idle_yields`）、多点扫描的周期最大值、周期偏差 P99，以及帧接收到首次提交的延迟 P50/P99/最大值。延迟分位只包含实际提交的帧，统计分箱末桶代表 1023 µs 及以上；最大值单独保留。软件提交时间戳在 SPI 调用完成后记录，线路上的确切时刻以示波器为准。

验收目标为 40 µs 标称周期、P99 绝对偏差不超过 2 µs、零漏拍。以连续稳定窗口评价 USB 满载。主机解析测试可用标准 C 编译器独立运行：

```text
cc -std=c11 -Wall -Wextra -Werror -Imain main/frame_parser.c tests/frame_parser_test.c -o frame_parser_test
./frame_parser_test
```

亮度控制支持默认 10 kHz 电源 PWM，新增 `LB` 命令，详见 [协议说明](SERIAL_PROTOCOL.md#全局亮度电源-pwm-试验)。普通两线激光模块的响应需实测。
