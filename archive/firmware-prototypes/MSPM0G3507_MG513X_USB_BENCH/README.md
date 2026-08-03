# 天猛星 MSPM0G3507 + MG513X 第二车轨迹跟随工程

这是第二辆 32 cm × 24 cm 差速小车的独立 CCS 工程。它不使用灰度循迹传感器；第一车把实际线速度与角速度以 100 Hz 发出，第二车先建立历史队列，再重放第一车的曲率与速度序列，而不是只朝第一车当前位置追赶。

## 已实现

- MG513X 左右霍尔 AB 相编码器 x2 计数，即 A、B 两相上升沿
- 双路速度 PI 闭环
- JY61P 软件 I2C，PA0/PA1、内部上拉、约100 kHz、默认地址0x50
- JY61P Z轴角速度闭环与短期航向修正，I2C异常自动降级
- I2C超时检测、连续错误后9脉冲总线恢复
- 逐飞透明串口模块，115200、8N1
- 14 字节定长帧、CRC16、序号丢包检测
- 默认 1.50 s 历史轨迹延迟；第二车先静止填满历史队列，再重放第一车轨迹，避免预填充阶段实时转向造成路径提前
- 200 ms 断联停车、远端急停、异常大速度拒收
- 第二车轮径、轮距与第一车不同也能按同一曲率运动
- 上电安全停车，只有收到足够多的合法运行帧后才使能 STBY

已用本机 MSPM0 SDK 2.02.00.05 和 TI Arm Clang 5.1.1 完整生成 SysConfig 并链接通过。固件位于：

`build/standalone/MSPM0G3507_MG513X_FOLLOWER.out`

## 关键参数

先修改 `config/robot_config.h` 中下面几项：

- `FOLLOWER_ENCODER_COUNTS_PER_OUTPUT_REV`：当前暂定 1568，必须按实物测一圈
- `FOLLOWER_WHEEL_DIAMETER_MM`：当前 65 mm
- `FOLLOWER_TRACK_WIDTH_MM`：当前暂定 210 mm，必须量左右轮胎接地点中心距，不是车壳 24 cm 宽度
- `CAR_LINK_DEFAULT_DELAY_FRAMES`：当前 150，即 1.50 s
- 四个 `MOTOR_REVERSED` 与 `ENCODER_REVERSED`：悬空测试后修改

## 工程入口

- `main.c`：主入口
- `app/app.c`：初始化与后台循环
- `drivers/car_link.c`：无线帧接收、校验与延迟队列
- `drivers/encoder.c`：双 AB 相霍尔编码器
- `drivers/jy61p.c`：JY61P I2C寄存器读取、超时与总线恢复
- `control/yaw_controller.c`：角速度和短期航向闭环
- `drivers/motor_driver.c`：双路 TB6612 类驱动接口
- `system/control_loop.c`：200 Hz 跟随与失联保护
- `leader_integration`：需要放入第一车工程的发送端文件与接入说明

完整接线、上电顺序和首次调试见 `完整接线与调试.md`。

## CCS 导入

1. CCS Theia 选择 File → Import Project。
2. 选择本目录 `MSPM0G3507_MG513X_FOLLOWER`。
3. Build Project。
4. 使用 J-Link 或板载支持的 SWD 下载，不要使用 ST-Link。

也可以在本目录运行：

```powershell
mingw32-make -j4
```

## 跟随原理

第一车发送的是实际车体线速度 v 和角速度 ω。第二车按自己的轮距 W 计算：

```text
左轮线速度 = v - ωW/2
右轮线速度 = v + ωW/2
```

随后再按 MG513X 的编码器每圈计数和 65 mm 轮径换算为每 5 ms 的编码器目标。这样不会要求两辆车使用相同电机、减速比或轮距。

启动时两车必须同向放在同一条直线上，而且第一段直道应长于 1.50 s 的行程。第一车进入RUN后，第二车先静止约1.50 s填满历史队列，然后从第一帧RUN轨迹开始重放；初始中心间距应接近第一车1.50 s的行程，例如300 mm/s时约450 mm。

只有串口速度与本车编码器时，没有世界坐标参考，程序不能从任意初始位置保证两条世界坐标轨迹完全重合。纯时间延迟也无法主动修正绝对车距。长距离运行若轮径、编码器每圈计数或打滑不同，仍会逐渐产生误差；需要厘米级轨迹或车距时，应再增加第二车循迹传感器，或增加 UWB、激光、视觉等位置闭环。
