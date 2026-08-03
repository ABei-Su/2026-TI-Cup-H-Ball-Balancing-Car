# 构建报告

- 日期：2026-07-18
- SDK：MSPM0 SDK 2.02.00.05
- SysConfig：1.21.1+3772
- 编译器：TI Arm Clang 5.1.1 LTS
- 构建：`gmake clean` 后 `gmake all`
- SysConfig：成功，只有 TIMERA PWM 的低功耗寄存器保持提示；本工程不进入 STOP/STANDBY
- C 源文件：16 个（含 SysConfig 生成文件和 TI startup）
- 编译错误：0
- 编译警告：0
- 链接错误：0
- IMU：ICM42688，PA0/PA1、100 kHz、自动检测 0x68/0x69
- BNO08X：驱动、SysConfig 控制脚和构建引用均已删除
- 输出：`build/MSPM0G3507_8CH_LINE_FOLLOWER.out`
- MAP：`build/MSPM0G3507_8CH_LINE_FOLLOWER.map`

该结果是本机实际命令行构建，不代表已连接实车烧录或完成道路调参。
