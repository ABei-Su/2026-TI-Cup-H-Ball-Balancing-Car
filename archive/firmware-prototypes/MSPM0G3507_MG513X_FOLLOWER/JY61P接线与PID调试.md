# 第二辆车 JY61P I2C接线与PID调试

本说明对应第二车JY61P硬件I2C版。第一车程序和两车14字节无线通信协议没有改变。

## 1. JY61P完整接线

| JY61P | 第二车天猛星MSPM0G3507 | 说明 |
|---|---|---|
| VCC | 3.3V | 推荐3.3V供电，不接12V |
| GND | GND | 必须与主控、驱动板和电池负极共地 |
| SDA | PA0 | 软件I2C，直接连接 |
| SCL | PA1 | 软件I2C，直接连接 |

程序采用与第一车ICM42688相同的GPIO模拟I2C开漏方式，并启用天猛星内部上拉，因此正常情况下VCC、GND、SDA、SCL四线直接连接即可。线路尽量短，远离MG513X电机线和PWM线。如果实车出现偶发I2C错误，再把4.7kΩ外部上拉作为抗干扰增强措施，而不是基本接线要求。

JY61P使用默认7位地址`0x50`，软件I2C约100kHz。不要把地址写成`0xA0`；`0xA0/0xA1`是把7位地址左移并加入读写位后的总线字节。

逐飞无线模块保持不变：模块TX接PA11，模块RX接PA10，115200、8N1。PA8和PA9现在不再用于JY61P，可以留空。

安装要求：JY61P刚性固定、板面水平、Z轴垂直向上。让小车左转时，程序看到的Z轴角速度应为正；如果为负，把`config/robot_config.h`中的`JY61P_GYRO_Z_REVERSED`改为1。

## 2. I2C读取与保护

程序每10ms读取一次：

- `GZ 0x39`：Z轴角速度；
- `Yaw 0x3F`：航向角；
- 每个寄存器为16位，低字节在前。

每次读取都有超时检查。连续3次失败时，程序释放SDA并向SCL输出最多9个恢复脉冲，再产生STOP并重新初始化I2C0。连续150ms没有新数据时，JY61P航向修正自动退出，但编码器速度闭环和无线失联停车继续工作。

## 3. 控制结构

控制周期为5ms：

1. 第一车历史线速度和角速度生成第二车左右轮基础目标；
2. JY61P实测Z轴角速度与目标角速度比较；
3. 短时间Yaw误差提供低增益航向修正；
4. 修正量转换成左右轮差速；
5. MG513X编码器速度PI负责各轮最终速度；
6. 速度环包含目标斜坡、静摩擦前馈、速度前馈和积分限幅。

JY61P是六轴姿态传感器，Yaw动态存在积分累计误差，因此程序只把Yaw用于短期低增益修正，不能把它当作绝对位置传感器。

## 4. 第一次上电

1. 烧录第二车I2C版固件，暂时不接12V电机电源。
2. 给主控和JY61P供3.3V，静置3秒。
3. 用CCS观察`s_status.imu_fresh`，正常应为1。
4. 缓慢向左转动车体，`s_status.measured_yaw_rate_mrad_s`应为正。
5. 架空车轮后再接限流12V电源，确认两轮向前且左右编码器测量值为正。
6. 落地先用100至150mm/s测试直线，再测试低速弯道。

## 5. 必须先校准的机械量

先修正`config/robot_config.h`：

- `FOLLOWER_ENCODER_COUNTS_PER_OUTPUT_REV`：输出轴准确一圈的x2计数，当前1568只是初值；
- `FOLLOWER_WHEEL_DIAMETER_MM`：负载后的有效轮径，当前65mm；
- `FOLLOWER_TRACK_WIDTH_MM`：左右轮接地点中心距，当前210mm只是估计。

机械量错误时，PID只能暂时掩盖误差。

## 6. 调参顺序

先调左右轮速度，再调JY61P航向，一次只改一个参数。

- 低速不动或断续：对应`PWM_STATIC_FEEDFORWARD`增加15至25；
- 全速度段偏慢：对应`PWM_PER_COUNT`增加2至4；
- 起步或匀速振荡：对应`SPEED_KP`降低8至12；
- 响应慢且不振荡：对应`SPEED_KP`增加6至10；
- 稳态仍有小误差：最后把`SPEED_KI`从2改为3；
- 直线跟随时放大第一车的小幅摆动：先增大`CAR_LINK_ANGULAR_DEADBAND_MRAD_S`，每次增加40，最大先不要超过400；
- 转弯不足：确认轮距和陀螺仪正负后，`YAW_RATE_KP_Q10`每次增加40；
- 转弯摆动：`YAW_RATE_KP_Q10`每次降低40；
- 出弯残留角度：`YAW_HEADING_KP_Q10`每次增加40；
- 长弯蛇形：`YAW_HEADING_KP_Q10`每次降低40。

## 7. 固件

第二车I2C版：

`MSPM0G3507_MG513X_FOLLOWER\build\standalone\MSPM0G3507_MG513X_FOLLOWER.out`

第一车领航版保持不变：

`MSPM0G3507_ADAPTIVE_LINE_FOLLOWER_LEADER\build\standalone\MSPM0G3507_ADAPTIVE_LINE_FOLLOWER_LEADER.out`
