# 第二车USB无线串口调试

第二车固件每100ms通过PA10/UART0_TX回传一行ASCII遥测，串口参数为115200、8N1。将电脑的无线USB端与第二车无线模块配对后，可以使用普通串口助手直接查看，也可以使用`tools/follower_usb_tuner.py`模拟第一车发送安全测试帧。

## 只观察，不让电机运行

```powershell
python tools/follower_usb_tuner.py --port COM8 --duration 20
```

把`COM8`换成设备管理器里看到的端口。脚本会持续发送STOP帧并打印第二车遥测。

## 架空车轮低速前进测试

```powershell
python tools/follower_usb_tuner.py --port COM8 --run --linear 80 --duration 5
```

第二车先缓存约1.5秒，然后以80mm/s目标低速启动。脚本结束或按Ctrl+C时会连续发送急停帧。第一次测试必须架空车轮。

## 遥测字段

- `RUN`：第二车运动控制是否运行；
- `LINK`：是否持续收到合法帧；
- `BUF`：是否正在填充1.5秒历史队列；
- `DF=左右`：左右编码器方向故障，任一位为1都会锁定停车，重新上电才清除；
- `FR`：合法帧总数；
- `CRC`：CRC错误数；
- `Q`：轨迹队列帧数；
- `RXV/RXW`：无线收到的原始线速度和角速度；
- `CMDV/CMDW`：过滤后的线速度和角速度；
- `LT/RT`：左右轮目标，Q8编码器计数/5ms；
- `LM/RM`：左右轮实测，Q8编码器计数/5ms；
- `LP/RP`：左右轮实际PWM；
- `YT/YM/YC`：目标角速度、JY61P实测角速度和航向修正；
- `IMU`：JY61P数据是否正在参与控制。

判断方向：`RXV>0`时应该物理前进，`LT/RT`应为正，稳定后`LM/RM`也应为正。如果车轮物理后退，说明电机方向仍需翻转；如果车轮前进但`LM`或`RM`为负，程序会触发对应`DF`并停车，应修改对应编码器方向宏。
