# 第三方依赖说明

仓库未打包以下第三方 SDK、工具、预训练权重或厂商示例。使用者需要自行下载，并遵守各自的许可证和使用条款。

## TI 嵌入式工具链

- TI MSPM0 SDK
- TI Code Composer Studio
- TI ARM Clang
- TI SysConfig

MSPM0G3507 工程的生成代码和链接配置由 SysConfig/SDK 在本地构建时产生，不作为本仓库原创内容重新授权。

## MaixCAM2 与机器视觉

- MaixPy / MaixCAM2 运行环境
- Ultralytics YOLO
- PyTorch、OpenCV、NumPy 等 Python 依赖
- YOLO 预训练权重和转换工具链

训练数据、外部图片、视频、模型权重及 NPU 转换产物均未包含。工具脚本中出现的外部项目或数据来源名称仅用于说明其依赖关系，不表示这些外部内容采用本仓库的 MIT License。

## 硬件资料

开发板、传感器、电机驱动和摄像头的原理图、数据手册、厂商 SDK 与参考例程归其权利人所有，本仓库未重新分发这些资料。
