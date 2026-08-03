# MSPM0G3507 自适应赛道与载重循迹小车

> 本目录是从已验证 V8.5 正方形工程复制出的独立自适应工程。先阅读
> `ADAPTIVE_CONTROL_GUIDE.md`。原稳定工程位于
> `MSPM0G3507_8CH_LINE_FOLLOWER`，没有被本工程覆盖。

> 2026-07-22 同侧接线版：灰度模块已改为左侧 OUT=PA15、AD0/AD1/AD2=PA14/PA16/PA17，电机驱动已改为右侧 PB2/PB3/PB12/PB13/PB15/PB16/PB23。完整新接线表见 PIN_LAYOUT_ONE_SIDE.md。旧接线与新固件不可混用。

## 1. 工程用途

这是一个全新的 MSPM0G3507 NoRTOS 工程，面向立创·天猛星开发板、WHEELTEC D153C 双路驱动、两台 GT50 编码电机和八路数字灰度模块。工程不修改旧四路例程。上电默认处于 `SENSOR_TEST + STOPPED`：STBY 低、两路 PWM 为 0，不会自动行驶。

控制结构为：八路灰度加权误差与正方形逆时针状态机 → 左右 Q8 counts/tick 目标 → 左右独立速度 PI → signed PWM → D153C。当前赛道配置针对 100 cm × 100 cm、18 mm 黑线、四个左直角弯；ICM42688 提供可选的校准角速度阻尼，不替代编码器速度闭环。

## 2. 硬件接线表

| 功能 | MSPM0G3507 | 外部连接 |
|---|---|---|
| 左 PWM | PB2 / TIMA1 CC0 | PWMA |
| 右 PWM | PB3 / TIMA1 CC1 | PWMB |
| 左方向 1 | PB12 | AIN1，右侧排针 |
| 左方向 2 | PB13 | AIN2，右侧排针 |
| 驱动使能 | PB15 | STBY，高有效，右侧排针 |
| 右方向 1 | PB16 | BIN1，右侧排针 |
| 右方向 2 | PB23 | BIN2，右侧排针 |
| 左编码器 A/B | PA25 / PA26 | E1A / E1B |
| 右编码器 A/B | PB20 / PB24 | E2A / E2B |
| 灰度模拟输出 | PA15 / ADC1.0 | OUT，左侧排针 |
| 灰度地址 | PA14 / PA16 / PA17 | AD0 / AD1 / AD2，左侧排针 |
| 调试串口 TX/RX | PA10 / PA11 | USB-TTL RXD / TXD |
| ICM42688 I2C | PA0 SDA、PA1 SCL | 100 kHz，自动检测 0x68/0x69 |
| ICM42688 电源 | 3.3V、GND | 本工程不使用 INT |
| 转弯蜂鸣器 | PA2 / 排针 A02（61） | I/O，高电平触发，直角弯期间鸣响 |
| 转弯红灯 | PA23 / 排针 A23（62） | IN，高电平触发，直角弯期间点亮 |

所有信号必须共地。GPIO 只能接 3.3 V 兼容逻辑；灰度模块使用 5 V 供电时必须确认其输出为 Open-Drain/3.3 V 兼容模式。USB-TTL 只接 TX、RX、GND，不接其 5 V。

## 3. 软件目录结构

```text
main.c                         顶层初始化和主循环
app/                           串口命令与非实时任务
config/robot_config.h          所有可调参数和功能开关
config/robot_types.h           公共模式、故障、状态类型
drivers/                       电机、编码器、灰度、UART、ICM42688 驱动
control/                       速度 PI、循迹状态机、运动控制
system/                        5 ms 控制循环、中断、故障锁存
common/                        定点辅助和 UART 环形缓冲
line_follower.syscfg           SysConfig 源配置
generated/                     CLI 构建时的 SysConfig 生成物（CCS 中排除）
build/                         CLI 构建输出（CCS 中排除）
Makefile                       可复现 Clean/生成/编译/链接
```

## 4. SysConfig 外设配置

- 系统时钟：32 MHz 默认时钟树。
- `TIMA1`：PB2 CC0、PB3 CC1，共享 3200 计数周期，PWM 约 10 kHz，初值 0。
- `TIMG0`：5 ms 周期中断，即 200 Hz 控制循环。
- GPIOA/GPIOB：四个编码器输入，上升沿中断，A/B 两相 x2 解码。
- 灰度八路：数字输入并开启内部上拉。
- UART0：PA10/PA11，115200、8N1、无内部 Loopback，RX FIFO 中断。
- I2C0：PA0/PA1，100 kHz；ICM42688 仅使用 ICM42688。
- 转弯提示：PA2 蜂鸣器、PA23 红灯；两路默认低电平，只在直角弯状态同步输出高电平。
- 调试接口：PA19 SWDIO、PA20 SWCLK，J-Link。

本 SDK 2.02.00.05 使用兼容的 SysConfig 1.21.1。不要用 1.28 直接重写本文件；该组合会错误解释旧版 GPIO 分组元数据。

## 5. 传感器数据定义

灰度模块实测电气逻辑为低电平黑线、高电平白底。驱动层归一化后始终是 `1=黑线，0=白底`。

- `raw_black_mask`：物理顺序，bit0～bit7 对应 S1～S8，便于接线测试。
- `filtered_black_mask`：统一后的车体从左到右顺序，bit0 为车体最左，bit7 为车体最右，供算法使用。
- 加权值从左到右为 `-3500,-2500,-1500,-500,+500,+1500,+2500,+3500`。
- 最近 3 帧逐位多数投票；活跃数大于等于 6 暂判定为宽黑线/十字路口。

## 6. S1 左右方向配置

当前按 `LINE_SENSOR_S1_IS_RIGHT=0`，即 S1 在车体左侧、S8 在右侧。若实车相反，只改这个宏，不改权重、正负号或数组下标。串口 `sensor` 的 `S1..S8` 始终按物理编号输出。

## 7. 电机方向配置

`LEFT_MOTOR_REVERSED=1`、`RIGHT_MOTOR_REVERSED=1` 来自此前可正常前进的实车逻辑。正 signed PWM 在所有上层模块中始终表示车轮前进，反转只在 `motor_driver.c` 处理。

PWM 为 0 时两方向脚均低，采用滑行停止；故障和 `stop` 会额外拉低 STBY。

## 8. 编码器方向配置

当前实车配置为 `LEFT_ENCODER_REVERSED=0`、`RIGHT_ENCODER_REVERSED=1`。架空车轮后，向车体前进方向手转左轮和右轮，`TOTAL` 都应增加；否则只改对应宏。

## 9. 控制周期

TIMG0 硬件定时器每 5 ms 触发一次。ISR 不打印、不阻塞发送、不延时、不读 ICM42688、不分配内存。主循环按 100 Hz 读取 ICM42688、处理 UART 行命令和 20 Hz 调试输出；UART 发送使用中断缓冲。

## 10. counts/tick 速度单位

速度使用 Q8 counts/tick：`256` 表示每个 5 ms 周期平均 1 个 x2 编码器计数。编码器最近 4 个周期滑动平均后转换为同一单位。已知参考计数为约 586.794 count/输出轴圈，但轮胎直径未确认，所以本版没有虚构 mm/s 或 m/s。

## 11. 串口参数

UART0：115200 baud、8 数据位、1 停止位、无校验。RX 中断只把字节写入 128 字节环形缓冲；命令在主循环按行解析。

## 12. 串口命令

| 命令 | 作用 |
|---|---|
| `help` | 显示命令列表 |
| `status` | 模式、运行、故障、灰度、目标、速度、PWM、累计计数 |
| `sensor` | 停车并切到传感器模式，输出一次 S1～S8 |
| `mode sensor|motor|speed|line` | 安全停车、清状态后切模式 |
| `motor L R` | 保存左右 signed PWM；限制到 ±1200；需 `mode motor` 和 `run` |
| `speed L R` | 保存左右 Q8 counts/tick 目标；需 `mode speed` 和 `run` |
| `run` | 无故障且非 sensor 模式时启动 |
| `stop` | 目标清零、PI 复位、PWM 归零、STBY 拉低 |
| `clearfault` | 停车并清故障；之后仍需重新 `run` |
| `i2cscan` | 自动检测 ICM42688 地址 0x68/0x69 并核对 WHO_AM_I |
| `imu` | 输出 ICM42688 加速度、角速度、温度和采样序号 |
| `gyrocal` | 停车并静止采样约 2 秒，确认本车安装状态下的角速度零偏 |
| `gyro on|off` | 启用或关闭循迹角速度阻尼 |
| `gyrogain N` | 设置阻尼除数 50～2000，数值越小作用越强 |
| `laps N` | 停车并设置目标圈数，N 为 1～5；每完成四个左直角弯计一圈 |
| `linespeed N` | 停车并设置直线速度档位2～5；初测用3，竞赛建议4，弯道自动减速 |

例：`speed 256 256` 表示左右目标均为 1 count/5 ms。

## 13. 编译方法

CCS Theia：`File → Import Project(s)`，选择本目录，确认 SDK 2.2.0.05、SysConfig 1.21.x 和 TI Arm Clang 5.1.1 LTS，然后右键工程 `Clean Project`、`Build Project`。`.cproject` 已排除 `build/` 与 `generated/`，CCS 使用自己的 SysConfig 生成目录，避免重复定义。

工作区命令行复现：

```powershell
cd MSPM0G3507_8CH_LINE_FOLLOWER
& ..\ccs\ccs\utils\bin\gmake.exe clean
& ..\ccs\ccs\utils\bin\gmake.exe all
```

输出位于 `build/MSPM0G3507_8CH_LINE_FOLLOWER.out`。

## 14. 烧录方法

在 CCS Theia 选择工程和 `targetConfigs/MSPM0G3507.ccxml`，连接 J-Link：GND、SWDIO、SWCLK、VTref 3V3。编译后点 Debug/Load Program，将生成的 `.out` 下载。VTref 只做电平参考，不应与电池/USB形成不明供电回路。

## 15. 首次上电安全步骤

1. 关闭 12 V 电机电源，只验证编译、下载和串口。
2. 只验证八路灰度。
3. 车轮架空，分别验证左右电机开环方向。
4. 手动转动车轮，验证编码器正负。
5. 低速验证左右轮速度闭环。
6. 低速长直线循迹。
7. 缓弯。
8. 大弯。
9. 丢线恢复。
10. 直角弯。
11. 最后才能逐步提高速度。

首次接电前，用万用表确认 D153C Output_IO 的 5 V 引脚稳定在约 5.0 V，并确认灰度输出不会向 MCU GPIO 推入 5 V。

## 16. 传感器测试方法

断开 12 V 电机电源，执行 `sensor`。白底时对应位应为 0，黑线覆盖时应为 1。从 S1 到 S8 逐个遮挡，确认 `S1..S8` 位序。再确认模块安装方向，并据此设置 `LINE_SENSOR_S1_IS_RIGHT`。当前 50～60 mm 安装高度偏高，建议降到约 15～25 mm 后重新校准模块。

## 17. 左右电机方向测试方法

车轮架空，先 `mode motor`，设很小的命令（例如 `motor 250 0`），再 `run`，确认左轮向前；`stop` 后测试 `motor 0 250`。若方向错误，只改对应 `*_MOTOR_REVERSED`。确认 `motor 0 0` 和 `stop` 都不转。

## 18. 编码器正负测试方法

保持停车，手动向前转左轮并执行 `status`，左 `TOTAL` 应增加；右轮同理。反向手转应减少。若符号错误，只改对应 `*_ENCODER_REVERSED`，不要在 PI 或循迹层叠加负号。

## 19. 速度 PI 调参步骤

架空车轮，先确认编码器符号，再 `mode speed`。从 `speed 256 256` 这类低目标开始。先将 Ki 设 0 调 Kp，使响应快但不振荡，再逐步增加 Ki 消除静差。左右轮分别调整。检查 PWM 饱和、低速死区和目标为 0 时积分是否复位。确认可靠前不要开启编码器无响应故障宏。

## 20. 循迹 PD 调参步骤

保持低 `LINE_BASE_TARGET_Q8`。先把 Kd 降低，调 Kp 使长直线能回正；若蛇形就降低 Kp 或增大死区。再提高 Kd 抑制快速摆动。最后调整随误差降速、最大 correction 和最低弯速。每次只改一组参数并记录现象。

## 21. 急弯参数调整步骤

默认 `HARD_TURN_PRE_FORWARD_TICKS=0`，不会复制旧程序 0.87 s 前冲。先调急弯识别连续帧数和搜索目标，再按 5～20 个控制周期的小步增加可选前移。`HARD_TURN_TIMEOUT_TICKS=200` 和 `LOST_LINE_STOP_TICKS=200` 均为 1 s，超时锁存故障并停车，禁止无限旋转。

## 22. 当前尚未确认的硬件参数

- S1 实际在车体左侧还是右侧。
- 左、右编码器向前的正方向。
- 轮胎直径和左右轮中心距。
- 左右电机最低有效 PWM、静摩擦差异。
- 左右速度 PI 与循迹 PD 的实车参数。
- 直角弯前移和搜索时序。
- ICM42688 模块安装轴向和本车转向时 GZ 的正负方向。
- D153C Output_IO 的 5 V 实测值。

## 故障保护说明

已实际实现并锁存：丢线超时、急弯超时、控制循环重入；编码器无响应检测已有代码，但在方向与阈值实测前默认关闭。任何故障都会目标归零、PI 复位、PWM 清零并拉低 STBY，只能 `clearfault` 后再次 `run`。
