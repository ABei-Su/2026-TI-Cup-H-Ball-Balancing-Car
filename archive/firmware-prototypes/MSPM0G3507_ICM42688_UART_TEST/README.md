# MSPM0G3507 + ICM42688 独立 UART 测试工程

本工程用于在立创·天猛星 MSPM0G3507 开发板上单独验证 ICM42688。它是裸机工程，不使用 RTOS、动态内存、浮点格式化或任何小车控制模块。源文件全部位于本目录；构建时仅依赖本机 TI Arm Clang、MSPM0 SDK 和 SysConfig。

## 1. 已确认的设计结论

以下结论来自只读参考工程 `E:/ee/MSPM0G3507_H_TRACK_MG513X_ICM42688` 的实际代码和 SysConfig，而不是按经验猜测：

| 项目 | 结论 |
| --- | --- |
| ICM42688 接口 | 软件 I²C；SysConfig 先为 I2C0 生成 PA0/PA1，驱动随后禁用 I2C0并把两脚切换为开漏式 GPIO 位操作 |
| SDA | SysConfig `ICM42688_I2C` → GPIOA pin 0 → PA0 → PINCM1 |
| SCL | SysConfig `ICM42688_I2C` → GPIOA pin 1 → PA1 → PINCM2 |
| 地址 | 优先探测 0x69，再探测 0x68；由 SDO/AD0 电平决定 |
| WHO_AM_I | 寄存器 0x75，期望值 0x47 |
| 初始化 | 软件复位；±500 dps、±4 g、200 Hz ODR、40 Hz UI 低通；低噪声模式 |
| UART TX | SysConfig `DEBUG_UART` → UART0 TX → GPIOA pin 10 → PA10 → PINCM21 |
| UART RX | SysConfig `DEBUG_UART` → UART0 RX → GPIOA pin 11 → PA11 → PINCM22 |
| UART 参数 | 115200 baud、8 data bits、no parity、1 stop bit、无流控，3.3 V TTL |
| SWDIO | PA19，由 SysConfig `DEBUGSS` 配置 |
| SWCLK | PA20，由 SysConfig `DEBUGSS` 配置 |
| 供电 | 本测试接线限定为 3.3 V；参考软件不能证明具体模块板允许 5 V |

CS、SDO/AD0、INT1、INT2 是模块侧接线，不由本固件驱动。模块具体排针位置、天猛星排针编号及当前 XDS110 AUX UART 插座脚序均未能从参考软件确认，必须按实物丝印或对应型号官方资料核对，禁止猜测。

参考工程中，32 MHz 默认系统时钟、PA0/PA1、UART0 PA10/PA11、115200 8N1、I2C0 100 kHz 声明、TIMG0 和 PA19/PA20 DEBUGSS 来自 SysConfig；0x68/0x69、200 个校准样本及应用采样节拍来自 `robot_config.h`；WHO_AM_I、寄存器地址、量程、ODR、滤波值、等待时间和换算比例定义在原驱动中。参考工程真实的独立构建方式是 Makefile 调用 SysConfig、TI Arm Clang、SDK driverlib 和 SDK 启动文件，新工程沿用相同工具链模式但只编译单传感器文件。

## 2. 硬件清单

- 立创·天猛星 MSPM0G3507 开发板
- ICM42688 模块
- TI XDS110 USB Debug Probe
- 3.3 V TTL 串口连线
- SDA/SCL 外部上拉电阻（模块无板载上拉时各约 4.7 kΩ）
- USB 数据线和稳定的 3.3 V 供电

## 3. ICM42688 接线

| ICM42688 引脚 | 天猛星 MCU GPIO/电源 | 作用 | 是否必须 | 备注 |
| --- | --- | --- | --- | --- |
| VCC | 3.3 V | 模块供电 | 是 | 具体模块是否允许 5 V 待确认；本测试禁止接 5 V |
| GND | GND | 公共地 | 是 | 必须与 MCU、XDS110 共地 |
| SDA | PA0 / GPIOA pin 0 / PINCM1 | 软件 I²C 数据 | 是 | 开漏式驱动；无板载上拉时用约 4.7 kΩ 上拉至 3.3 V |
| SCL | PA1 / GPIOA pin 1 / PINCM2 | 软件 I²C 时钟 | 是 | 开漏式驱动；无板载上拉时用约 4.7 kΩ 上拉至 3.3 V |
| CS | 3.3 V 或按模块 I²C 模式要求 | 选择 I²C 模式 | 是 | I²C 使用时必须保持高电平；模块板具体处理待实物确认 |
| SDO/AD0 | GND 或 3.3 V | 选择 I²C 地址 | 是 | LOW=0x68，HIGH=0x69；固件按 0x69→0x68 自动探测 |
| INT1 | 不连接 | 中断输出 | 否 | 本测试工程轮询读取，不使用中断 |
| INT2 | 不连接 | 中断输出 | 否 | 本测试工程轮询读取，不使用中断 |

SDA/SCL 只能上拉至 3.3 V，不能上拉至 5 V。代码启用了 MCU 内部弱上拉，但它不能替代总线所需的可靠外部上拉。请确认模块是否已有板载上拉，避免重复上拉造成阻值过低。

## 4. XDS110 SWD 接线

| XDS110 | 天猛星 | 说明 |
| --- | --- | --- |
| VTref | 3.3 V | 目标电平参考，不是为负载供电 |
| GND | GND | 公共地 |
| SWDIO | SWDIO / PA19 | 调试数据 |
| SWCLK | SWCLK / PA20 | 调试时钟 |
| RESET | RESET/NRST | 当前调试配置需要时连接；具体排针编号待实物确认 |

不要用 XDS110 给任何电机供电；本工程本身也不包含电机。

## 5. XDS110 AUX UART 接线

| 天猛星 | XDS110 AUX UART | 说明 |
| --- | --- | --- |
| PA10 / UART0 TX | RX | TX/RX 交叉连接 |
| PA11 / UART0 RX | TX | TX/RX 交叉连接；只看输出时可暂不接 |
| GND | GND | 必须共地 |

电平必须是 3.3 V TTL，不可连接 RS-232 电平。XDS110 型号/转接板的 AUX UART 物理脚序未从软件得到确认，请依据当前 XDS110 型号丝印或官方引脚定义确认。

## 6. 软件结构与调度

- `main.c` 只完成 `SYSCFG_DL_init()`、应用初始化、前台处理和 `__WFI()`。
- TIMG0 每 1 ms 中断一次，ISR 只增加毫秒 tick。
- UART0 RX ISR 只把字节放入 128-byte 固定环形缓冲区。
- I²C 读取、命令解析和 UART 输出均在前台执行。
- ICM42688 每 50 ms 采样一次；传感器内部 ODR 是 200 Hz，但串口只输出 20 Hz。
- 所有 I²C 时钟等待、地址探测和恢复都有有限上限；连续失败 5 次后，每秒最多重新初始化一次。
- 不使用 `malloc/free`、递归、`printf/sprintf` 或浮点输出。

## 7. 构建环境和命令

本机验证环境：

| 组件 | 路径/版本 |
| --- | --- |
| CCS | `E:/ee/ccs/ccs`，CCS 21.0.0 |
| MSPM0 SDK | `E:/ee/ti/mspm0_sdk_2_02_00_05` |
| SysConfig | `E:/ee/ti/sysconfig/sysconfig_cli.bat`，1.21.1+3772 |
| TI Arm Clang | `E:/ee/ccs/ccs/tools/compiler/ti-cgt-armllvm_5.1.1.LTS` |
| gmake | `E:/ee/ccs/ccs/utils/bin/gmake.exe`，GNU Make 4.4.1 |

在 PowerShell 中执行：

```powershell
Set-Location MSPM0G3507_ICM42688_UART_TEST
& 'ccs\ccs\utils\bin\gmake.exe' clean
& 'ccs\ccs\utils\bin\gmake.exe' all
```

若安装路径不同，可覆盖 `MSPM0_SDK_INSTALL_DIR`、`TICLANG_ARMCOMPILER`、`SYSCONFIG_TOOL`。Makefile 只编译本工程源码、SysConfig 生成源码和 SDK 的标准启动文件，不引用参考小车工程。

## 8. CCS Theia 导入和 XDS110 烧录

1. 在 CCS Theia 选择 **File → Import Project(s) → CCS Projects**。
2. 搜索目录选择 `E:/ee/MSPM0G3507_ICM42688_UART_TEST`，导入同名工程。
3. 若 CCS 未自动选中目标，激活 `targetConfigs/MSPM0G3507_XDS110.ccxml`。
4. 确认 Device=`MSPM0G3507`、Connection=`Texas Instruments XDS110 USB Debug Probe`、Interface=`SWD`。
5. 先执行 Makefile 构建，再启动目标配置；Connect Target、Halt 后加载 `build/MSPM0G3507_ICM42688_UART_TEST.out`。
6. 完成写入和 verify 后 Reset，再 Run；不要选择 J-Link 或无关 LaunchPad/GEL 配置。

本机也安装了已验证的 TI OpenOCD：

```powershell
& '.tools\openocd_1.3.1.50\openocd_1.3.1.50\bin\openocd.exe' `
  -s '.tools\openocd_1.3.1.50\openocd_1.3.1.50\share\openocd\scripts' `
  -f board/ti_mspm0_launchpad.cfg `
  -c 'program E:/ee/MSPM0G3507_ICM42688_UART_TEST/build/MSPM0G3507_ICM42688_UART_TEST.out verify reset exit'
```

执行烧录前必须先确认 XDS110、VTref、供电、SWDIO、SWCLK 和 GND。连接失败时不要高速重复复位。2026-07-29 已通过 XDS110/SWD 成功写入本工程 `.out`，OpenOCD 完成逐字节校验并报告 `Verified OK`，随后复位运行。

## 9. 串口命令

命令不区分大小写，以 CR、LF 或 CRLF 结束：

| 命令 | 行为 |
| --- | --- |
| `PING` | 返回 `CMD,PONG` |
| `WHO` | 立即读 WHO_AM_I，并输出地址、实测值和期望值 |
| `READ` | 立即读取并输出一次完整样本 |
| `STREAM ON` | 开启 20 Hz 周期数据输出 |
| `STREAM OFF` | 停止周期输出，但继续采样并响应命令 |
| `STATUS` | 输出初始化、WHO_AM_I、计数、连续失败、流状态、周期和 RX 溢出数 |
| `CALIBRATE` | 静止状态下用 200 个样本校准陀螺仪零偏 |
| `HELP` | 输出全部命令 |

`CALIBRATE` 使用参考工程的 200 样本平均算法，耗时约 2 秒；这段时间命令响应会暂停，但没有电机安全风险。

## 10. 输出样例

启动：

```text
============================================================
MSPM0G3507 + ICM42688 UART TEST
Interface : SOFTWARE_I2C
UART      : 115200 8N1
Sample    : 20 Hz
============================================================
```

检测与初始化成功：

```text
[155 ms][INFO ][ICM42688] detected | who_am_i=0x47 address=0x68
[155 ms][INFO ][ICM42688] initialized | accel_range=+/-4g gyro_range=+/-500dps odr=200Hz ui_lpf=40Hz
```

周期样本：

```text
[1250 ms][DATA ][ICM42688] accel_raw=(123,-45,16320) gyro_raw=(8,-12,3) temp_raw=1150 accel_mg=(15,-5,1992) gyro_mdps=(122,-183,45) temp_c_x100=3368 ok=25 fail=0 consecutive=0 period_ms=50 state=READY
```

上例只是格式示例，不是本次硬件实测值。

## 11. 排查与验收

WHO_AM_I 失败时按顺序检查：3.3 V/GND、CS 是否为 I²C 模式、AD0 与预期地址、SDA/SCL 是否接反、是否有 3.3 V 上拉、焊点和共地。固件自动探测 0x69 和 0x68；读到其他 ID 时不要修改期望值掩盖问题。

静止且校准后的工程验收建议：加速度合量约 900–1100 mg，陀螺仪各轴接近 0 mdps且不持续漂移，温度与环境/自热状态相符。该范围是接线和功能筛查值，不代替数据手册精度规范。转动模块时对应轴角速度应显著变化；改变姿态时重力在三轴间的分量应随之改变。

芯片坐标轴正方向必须以当前 ICM42688 模块丝印/数据手册为准；模块相对天猛星板的安装朝向未从软件确认，禁止凭代码猜测。

无传感器测试：断开 ICM42688 后上电，确认启动横幅存在、每秒低频报错、`PING` 仍响应且不刷屏。连接传感器测试：依次发送 `PING`、`WHO`、`STATUS`、`READ`、`STREAM OFF`、`READ`、`STREAM ON`、`HELP`。长时间测试至少 5 分钟，检查成功计数持续增加、失败计数无异常增长、无复位/乱码/冻结、RX 无溢出、I²C 可恢复。

## 12. 已知限制

- XDS110 已完成烧录和 verify。无线串口 COM8 已验证 115200 8N1 双向通信、`PING`、`WHO`、`STATUS`、`READ` 和 20 Hz 流输出；XDS110 自带 COM9/COM10 未接入本次 UART 链路。
- 天猛星开发板排针编号、ICM42688 模块板的 5 V 能力/板载上拉、XDS110 AUX UART 物理脚序均待实物资料确认。
- 串口 TX 为前台阻塞发送；20 Hz 下已控制数据量，但极慢或断开的接收端不影响 UART 硬件移位。
- 校准约 2 秒内暂停命令解析；完成后恢复正常调度。
- 工程未使用 ICM42688 INT1/INT2，也不读取 FIFO。
