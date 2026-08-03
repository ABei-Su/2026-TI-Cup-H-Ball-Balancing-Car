# MSPM0G3507 逐飞无线串口性能测试工程

这是独立测试工程，不修改正方形循迹工程和自适应循迹工程。测试对象为：

```text
电脑 USB 无线模块  <~~~~ 2.4GHz ~~~~>  逐飞排针无线模块 -- UART0 -- 天猛星 MSPM0G3507
```

## 接线

| 逐飞排针无线模块 | 天猛星 MSPM0G3507 |
|---|---|
| VCC / 5V | 5V |
| GND | GND |
| TX | PA11 / UART0_RX |
| RX | PA10 / UART0_TX |
| RTS | 不接 |
| CMD | 正常测试时不接 |

TX/RX 必须交叉。无线模块的串口信号是 3.3V 电平，供电按逐飞模块标注使用 5V。

## 默认通信参数

```text
115200 baud, 8 data bits, 1 stop bit, no parity, no flow control
```

两端逐飞模块必须使用相同无线频率和相互匹配的收发地址。第一次测试先保持两份循迹固件相同的 `115200`，这样测得的结果最贴近当前小车实际使用状态。

## CCS Theia 导入与烧录

1. `File -> Import Project(s)`。
2. 选择本目录 `MSPM0G3507_WIRELESS_BENCH`。
3. Build Project。
4. 使用 J-Link/SWD 把 Debug 输出烧入空白天猛星。
5. 烧录完成后退出调试或点击 Resume，给板子复位上电。

本固件使用二进制协议，不会在普通串口助手里打印欢迎文字；这是正常现象。请使用配套电脑脚本测试。

## 电脑端测速

先关闭串口助手，避免 COM 口被占用，然后安装 pyserial：

```powershell
python -m pip install pyserial
```

假设 USB 无线模块是 COM8：

```powershell
python MSPM0G3507_WIRELESS_BENCH\pc_wireless_bench.py --port COM8 --baud 115200 --count 100 --size 128
```

输出包含：

- `RTT`：往返延迟的最小值、平均值、P95和最大值。
- `PING loss`：控制小包丢失率。
- `UPLOAD stop/wait`：逐包确认模式的有效上传速度。
- `UPLOAD stream`：连续单向上传的吞吐、丢帧、CRC错误和MCU接收溢出。
- `DOWNLOAD stream`：连续单向下传的有效速度和数据正确率。

115200 8N1 的理论串口有效字节上限是约 `11.52 kB/s`。透明无线实测达到理论值的 70%～90% 已经很好；对双车100Hz状态包而言，稳定性和P95延迟比最大吞吐更重要。

## 后续测试 460800

只有先通过115200测试后再进行：

1. 用逐飞上位机把 USB端和排针端都配置为460800。
2. 在 `wireless_bench.syscfg` 把 `targetBaudRate` 改为460800。
3. 重新 Build 和烧录。
4. 电脑脚本改用 `--baud 460800`。

不要只修改其中一端，否则通信会完全失效。
