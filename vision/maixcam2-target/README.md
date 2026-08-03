# MaixCAM2 电赛同心圆靶识别

目标是给 2025 电赛 E 题的两轴云台提供低延迟靶心坐标。系统采用两级结构：

1. `YOLO11n` 只负责快速找到红色同心圆靶，抵抗复杂背景、倾斜和尺度变化。
2. 在检测框内用红色像素的椭圆/圆环几何拟合精修靶心，输出相对画面中心的像素误差。

这样比直接拿检测框中心控制云台更准，也比让大模型直接回归靶心更容易在 MaixCAM2 上跑到高帧率。

## 目录

- `tools/generate_synthetic.py`：生成带透视、模糊、曝光和干扰物的合成数据。
- `tools/train.py`：训练单类别 YOLO11n。
- `tools/export_onnx.py`：导出 MaixCAM2 使用的固定 `320x256` ONNX。
- `tools/pc_demo.py`：PC 图片、视频、摄像头验证及延迟统计。
- `tools/auto_label_real.py`：用基线模型预标注 MaixCAM2 实拍图片，人工复核后微调。
- `deploy_maixcam2/main.py`：MaixCAM2 端检测、靶心精修、显示与串口输出。
- `deploy_maixcam2/capture_real.py`：在 MaixCAM2 上定时采集实景图片。
- `deploy_maixcam2/classical_target_test.py`：无需模型即可立即验证红色同心圆和靶心定位。
- `deploy_maixcam2/target_yolo11_320x256.mud`：AXModel 转换完成后使用的模型描述文件模板。
- `configs/target.yaml`：YOLO 数据集配置。

## 一键生成基线数据并训练

```powershell
cd maixcam2_target
python tools\generate_synthetic.py --train 1800 --val 300 --seed 2025
python tools\train.py --epochs 60 --batch 32 --device 0
python tools\export_onnx.py --weights runs\target_yolo11n\weights\best.pt
python tools\prepare_maixcam2_onnx.py
```

合成数据只能建立基线。正式比赛前必须加入 MaixCAM2 实拍图片，尤其是不同距离、俯仰角、光照、运动模糊、背景和靶纸局部遮挡。推荐至少 500 张实拍训练图、100 张验证图，并另取 64 张不重复实拍图做 AX620E INT8 校准。

## 实拍数据采集原则

- 距离覆盖实际最远与最近距离，每个距离都拍正视、左右倾斜、上下倾斜。
- 约 20% 图片不出现靶子，抑制红色物品和白纸误检。
- 连续视频不要每帧都取，建议每 5～10 帧取一张，减少重复样本。
- YOLO 标注框住最外侧红圈，不要框整张 A4 纸，类别固定为 `target`。
- 训练集、验证集按“不同视频片段”划分，不能把同一段连续帧随机拆开。

先用 MaixVision 运行 `capture_real.py`，一边移动相机和靶纸一边采集，然后把 `/root/target_capture` 下载到电脑。可用下面命令做预标注：

```powershell
python tools\auto_label_real.py D:\target_capture --split train
```

预标注一定要人工复核。准备好独立验证片段后，用 `--split val` 导入，再运行下面命令进行真实数据微调：

```powershell
python tools\train.py --model artifacts\target_yolo11n_320x256_best.pt --data configs\target_hybrid.yaml --name target_yolo11n_real --epochs 30 --batch 32
```

## MaixCAM2 部署

在 AXModel 尚未转换前，可以先在 MaixVision 直接运行 `deploy_maixcam2/classical_target_test.py`。画面出现黄色十字和 `dx/dy` 就表示找到了靶心；同时观察左上角的真实端到端 FPS。它适合联调和采集，不作为复杂赛场背景下的最终识别器。

1. 按 Sipeed 的 MaixCAM2 转换文档，将导出的 ONNX 转成 AX620E 的 `NPU2` 和 `NPU1` 两个 `.axmodel`。
2. 将两个模型和 `.mud` 放进 `/root/models/target_yolo11_320x256/`。
3. 在 MaixVision 打开 `deploy_maixcam2/main.py`，修改顶部模型路径后运行。
4. 串口默认使用 UART4：A21(TX)、A22(RX)，115200、8N1；MaixCAM2 与 MSPM0 必须共地，电平为 3.3V。

串口每帧输出一个 12 字节二进制包：

```text
AA 55 | flags | seq | dx(int16 LE) | dy(int16 LE) | score(uint16) | checksum | 0D
```

- `flags bit0=1`：本帧找到目标。
- `dx,dy`：精修靶心相对画面中心的像素误差，右/下为正。
- `score`：YOLO 置信度乘 1000。
- `checksum`：从 `flags` 到 `score` 两字节的逐字节和，取低 8 位。

## 为什么不直接用纯 YOLO 框中心

检测框会受标注、透视和 NMS 抖动影响。即使框只偏 3～5 像素，映射到远处也可能超过题目允许的光斑误差。部署代码会优先拟合 ROI 内多个红色椭圆的共同中心；几何条件不足时才退回 YOLO 框中心，并通过轻量指数滤波抑制抖动。
