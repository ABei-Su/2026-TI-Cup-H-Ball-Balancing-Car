# MSPM0G3507 + ICM42688 独立测试工程报告

## 1. 新工程路径

`E:/ee/MSPM0G3507_ICM42688_UART_TEST`

## 2. 原工程保护

- 是否修改原工程：否
- 是否修改原工程 Git：否
- 创建前目标目录：不存在
- 原仓库创建前后 `git status --short` 一致；其已有 `.settings/org.eclipse.core.resources.prefs`、`AGENTS.md` 和一个未跟踪中文文档均为用户原有状态

## 3. 硬件接口

- ICM42688 接口方式：软件 I²C（SysConfig I2C0/PA0/PA1 引脚随后切 GPIO 位操作）
- SDA：`ICM42688_I2C` → GPIOA pin 0 → PA0 → PINCM1
- SCL：`ICM42688_I2C` → GPIOA pin 1 → PA1 → PINCM2
- I²C 地址：优先 0x69，随后 0x68
- WHO_AM_I：寄存器 0x75，期望 0x47
- UART TX：UART0 / PA10 / GPIOA pin 10 / PINCM21
- UART RX：UART0 / PA11 / GPIOA pin 11 / PINCM22
- 串口参数：115200 8N1、无流控、3.3 V TTL
- XDS110 接口：SWD；SWDIO=PA19，SWCLK=PA20
- 供电：本测试限定 3.3 V；具体模块 5 V 能力待确认，禁止猜测

参考工程真实构建由其 Makefile 调用 SysConfig、TI Arm Clang、MSPM0 SDK driverlib 和 SDK 启动文件完成；新工程沿用这一构建模式，但生成目录和源码集合完全独立。

## 4. 新工程文件

- `app/app.c`, `app/app.h`
- `drivers/icm42688.c`, `drivers/icm42688.h`
- `platform/uart_console.c`, `platform/uart_console.h`
- `platform/delay.c`, `platform/delay.h`
- `system/interrupt_handlers.c`
- `config/test_config.h`
- `main.c`
- `icm42688_uart_test.syscfg`
- `Makefile`, `README.md`, `.gitignore`
- `.project`, `.ccsproject`
- `targetConfigs/MSPM0G3507_XDS110.ccxml`

## 5. 从原工程复用的内容

- PA0/PA1 软件 I²C 开漏式位操作和总线恢复算法
- 0x69→0x68 地址探测顺序和 WHO_AM_I=0x47 校验
- 软件复位及寄存器配置顺序
- `GYRO_CONFIG0=0x47`、`ACCEL_CONFIG0=0x47`、`GYRO_ACCEL_CONFIG0=0x44`、`PWR_MGMT0=0x0F`
- ±500 dps、±4 g、200 Hz ODR、40 Hz UI 低通及整数换算比例
- 200 样本陀螺仪静止零偏平均算法
- UART0 PA10/PA11、115200 8N1 和 SWD PA19/PA20

## 6. 已解除的原工程依赖

未复制 `robot_config.h`，也未引入电机、驱动器、编码器、红外巡线、OLED、控制环、PID、速度控制、诊断日志或小车状态机。新配置只保留 ICM42688、UART、1 ms tick 和 DEBUGSS。

## 7. ICM42688 初始化流程

SysConfig → UART/1 ms tick → 启动横幅 → 软件 I²C 总线恢复 → WHO_AM_I → 软件复位 → 复位后 WHO_AM_I → bank 0 → 传感器关闭 → 陀螺仪/加速度/滤波配置 → 低噪声模式 → 有限等待 → 回读五个关键寄存器 → 20 Hz 前台采样。所有总线等待、探测、读取和恢复均有限；连续失败 5 次后每秒最多重初始化一次。

## 8. 串口命令

`PING`, `WHO`, `READ`, `STREAM ON`, `STREAM OFF`, `STATUS`, `CALIBRATE`, `HELP`。

## 9. 串口数据格式

输出原始加速度、原始陀螺仪、原始温度、mg、mdps、℃×100、成功/失败/连续失败计数、50 ms 周期和 READY 状态。未使用浮点格式化。

## 10. 编译结果

- 构建命令：`E:/ee/ccs/ccs/utils/bin/gmake.exe clean`，随后 `gmake.exe all`
- 编译器：TI Arm Clang 5.1.1.LTS
- SysConfig：1.21.1+3772；MSPM0 SDK 2.02.00.05
- 警告：0；链接警告：0
- 严格选项：`-Wall -Wextra -Werror`；只对 TI SDK 自带代码豁免 `unused-parameter` 和 `unused-but-set-variable`
- Flash：10032 bytes
- RAM：812 bytes
- OUT：`build/MSPM0G3507_ICM42688_UART_TEST.out`
- HEX：`build/MSPM0G3507_ICM42688_UART_TEST.hex`
- OUT SHA-256：`8E078AE890AA9ABC8B661C217537F31C7319F4DA17F0B7E51B5230289C8C57E5`
- HEX SHA-256：`E344F2C8967251D3EE63E818F4275FF8FB10F47893FE14164B362F5780562B6A`

## 11. XDS110 烧录结果

- 是否识别：是；XDS110 VID/PID=0451/BEF3，固件版本 3.0.0.43
- 是否连接：是；SWD DPIDR=0x6BA02477，识别 Cortex-M0+ r0p1
- 是否写入：是；OpenOCD 报告 `Programming Finished`
- 是否校验：是；快速校验和不一致后自动逐字节比较，最终报告 `Verified OK`
- 是否运行：是；已 reset/run；随后短暂 halt 读到 PC=0x00002104（位于 `DL_UART_transmitDataBlocking`），并立即 resume
- 烧录固件 SHA-256：`8E078AE890AA9ABC8B661C217537F31C7319F4DA17F0B7E51B5230289C8C57E5`

## 12. 实际串口输出

用户实际使用无线串口 COM8（VID_2E3C/PID_5740），不是 XDS110 的 COM9/COM10。COM8 以 115200 8N1 完成双向验证：`PING` 返回 `CMD,PONG`；`WHO` 返回 `address=0x68,who_am_i=0x47`；`STATUS` 返回 `initialized=1,ok=3972,fail=0,consecutive=0,rx_overflows=0`；`READ` 返回完整样本。最后已恢复 `STREAM ON` 并收到 `CMD,STREAM=ON,RATE=20HZ`。

保存的静止数据片段覆盖约 2.25 秒、46 个连续样本，时间戳严格每 50 ms 增加；成功计数从 2672 增至 2718，失败和连续失败始终为 0。典型加速度约 `(414,-554,720) mg`，合量约 1.00 g；静止陀螺仪约在 ±1.4 dps 内；温度约 27.3–27.6 ℃。

## 13. 实机测试结果

SWD 烧录、校验、CPU 运行、无线 UART 双向命令、WHO_AM_I、ICM42688 连续采样和数据换算均通过。尚未完成至少 5 分钟的正式长期稳定性记录。

## 14. 接线表

完整表见 `README.md` 第 3–5 节。核心连接为 ICM SDA→PA0、SCL→PA1、VCC→3.3 V、GND→GND、CS→高、AD0→GND/3.3 V；UART PA10→XDS110 RX、PA11←XDS110 TX并共地；SWDIO→PA19、SWCLK→PA20。

## 15. 未确认项目

- 天猛星开发板上述 MCU 信号对应的物理排针编号
- 当前 ICM42688 模块板是否含稳压/电平转换及板载 SDA/SCL 上拉
- 当前 XDS110 型号 AUX UART 的物理脚序和 RESET 连接需要
- 模块安装后的坐标轴朝向
- 真实 WHO_AM_I、传感器数据和长期稳定性

这些项目均标记为“待确认，禁止猜测”，不阻塞使用已确认 MCU GPIO 的代码构建。

## 16. 下一步建议

连接 XDS110 后先确认 VTref、GND、SWDIO、SWCLK，再只执行一次连接测试；成功后烧录并 verify。随后连接 3.3 V ICM42688 和 AUX UART，依次完成无传感器、带传感器、命令序列和至少 5 分钟稳定性测试。
