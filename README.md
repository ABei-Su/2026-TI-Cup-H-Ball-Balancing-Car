![Ball Balancing · TI CUP 2026   /   H](.github/overview.svg)

# 2026 TI 杯 H 题 · 车载平衡滚球运动控制系统

MSPM0G3507 控制小车循迹、分段行驶和停车，MaixCAM2 负责识别钢球。底盘每 5 ms 更新一次控制量。

**[底盘工程](firmware/mspm0g3507-chassis-final/)　 · 　[视觉运行代码](vision/maixcam2-steel-ball/runtime/)　 · 　[开源范围](docs/REPOSITORY_SCOPE.md)**

> 这是针对实车硬件标定的竞赛工程。烧录前请核对引脚、电机方向、编码器极性、供电和急停条件，并在架空车轮的情况下完成首次测试。

## 仓库内容

```text
firmware/
  mspm0g3507-chassis-final/       最新底盘固件与 CCS/SysConfig 工程

vision/
  maixcam2-steel-ball/            钢球检测、运行控制及训练/转换脚本
  maixcam2-target/                早期目标检测与部署实验代码

archive/
  firmware-prototypes/            本年度底盘控制演进与硬件测试工程

docs/
  REPOSITORY_SCOPE.md             开源范围和排除项

THIRD_PARTY_NOTICES.md            第三方依赖说明
LICENSE                           MIT License
```

## 硬件概览

- 底盘主控：TI MSPM0G3507
- 巡线传感器：YB-MUX04 八路红外模块，UART1，115200 bit/s
- 电机与驱动：MG513X 编码电机 ×2，D153C 双路直流电机驱动板
- 姿态传感器：ICM42688
- 人机接口：按键、SSD1306 OLED、USB-TTL 遥测
- 视觉端：MaixCAM2
- 滚球执行端：F407C + GM6020（队友控制器源码未包含在本仓库）

## 底盘任务

- `KEY1`：单圈循迹并在 A 点停车
- `KEY2`：AB 段稳定运行与定点停车
- `KEY3`：稳定整圈，通过 A 点后继续运行至指定位置
- 赛道路段：`AB`、`BC`、`CD`、`DA`

底盘固件采用 5 ms 控制周期，包含红外位置控制、编码器速度闭环、IMU 航向辅助、赛道分段、终点检测、丢线保护、软启动、PWM 饱和诊断和串口遥测。

## 构建 MSPM0G3507 固件

工程目录：

```text
firmware/mspm0g3507-chassis-final
```

推荐工具：

- TI MSPM0 SDK 2.02.00.05
- TI ARM Clang 5.1.1 LTS
- TI SysConfig
- Code Composer Studio，或 CCS 附带的 GNU Make

用 CCS 导入[最终版工程](firmware/mspm0g3507-chassis-final/.project)。命令行构建时，从仓库根目录进入下方目录，按本机安装位置修改工具路径。

```powershell
Set-Location .\firmware\mspm0g3507-chassis-final
gmake clean
gmake -j8 all `
  MSPM0_SDK_INSTALL_DIR="C:/ti/mspm0_sdk_2_02_00_05" `
  TICLANG_ARMCOMPILER="C:/ti/ccs/tools/compiler/ti-cgt-armllvm_5.1.1.LTS" `
  SYSCONFIG_TOOL="C:/ti/sysconfig/sysconfig_cli.bat"
```

## 使用 MaixCAM2 代码

最终钢球运行代码位于：

```text
vision/maixcam2-steel-ball/runtime
```

训练、数据准备、模型评估和转换脚本位于：

```text
vision/maixcam2-steel-ball/tools
vision/maixcam2-steel-ball/configs
```

训练数据和模型权重未纳入 Git 仓库。运行时需根据对应 README 放置自行训练的模型文件，并重新核对模型文件名、ROI、像素零点和串口参数。

## 开源范围

本仓库只包含作者原创源码、配置和必要说明。数据集、视频、照片、训练权重、编译产物、厂商 SDK、开发板资料、第三方示例工程及内部调试文件均被排除。详细说明见 [docs/REPOSITORY_SCOPE.md](docs/REPOSITORY_SCOPE.md)。

## License

本仓库原创代码采用 [MIT License](LICENSE)。外部 SDK、工具、模型和库仍遵循各自许可证，详见 [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md)。
