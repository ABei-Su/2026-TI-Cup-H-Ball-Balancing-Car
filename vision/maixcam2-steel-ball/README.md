# MaixCAM2 约 1 cm 钢球预训练识别包

> 2026-07-23 更新：当前默认权重已升级为 V3，部署阈值为 0.20。网络仍为 YOLO11n、输入仍为 320×256，因此没有增加 MaixCAM2 推理计算量。最新公平对比与文件说明请先阅读 `V3_RESULTS.md`；下文保留第一版记录供对照。

这是赛题公布前的预备版本，目标是让 MaixCAM2 在 320×256 输入下快速检测反光钢球，并向主控输出钢球中心偏差、像素直径、置信度和画面内数量。

## 当前完成状态

- 已从 Wikimedia Commons 的轴承钢球图片中整理可追溯来源，记录在 `datasets/web_sources/sources.json`。
- 已生成 3000 张训练图和 600 张验证图，混合真实钢球裁片、程序化反光钢球、激光点、运动模糊、曝光变化和硬负样本（垫圈、硬币、螺钉头、LED、圆孔）。
- 已训练 YOLO11n 单类别模型，最佳权重是 `artifacts/steel_ball_yolo11n_best.pt`。
- 已导出 MaixCAM2 转换所需的固定 320×256 ONNX 和 Pulsar2 配置。
- 已写好 MaixCAM2 实时检测、主目标跟踪、显示框和 UART 发包程序。

重要限制：现在没有比赛实物、场地、光源和 MaixCAM2 实拍数据，因此这只是“抢跑预训练权重”，不能把合成验证指标当成比赛准确率。赛题确认钢球后，应立刻用实物采集 50～200 张图进行微调。

## 已测结果

最佳轮次 52，在合成/混合验证集上：Precision 0.967、Recall 0.959、mAP50 0.990、mAP50-95 0.881。

按模型输入图中的球直径统计，置信度 0.25、IoU 0.5 时：

| 球直径 | 召回率 |
| --- | ---: |
| 小于 8 px | 72.8% |
| 8～16 px | 95.6% |
| 大于等于 16 px | 99.6% |

90 张纯负样本中有 5 张出现误框。外部 Wikimedia 图片以及用户商品页截图也做了测试，结果图在 `tests/predictions`。金属垫圈、螺母等密集圆形反光物仍有误检风险；实物确定后必须补充这种负样本。

## 文件说明

```text
artifacts/
  steel_ball_yolo11n_best.pt       电脑测试/继续训练
  steel_ball_yolo11n_320x256.onnx  通用 ONNX
deploy_maixcam2/
  main.py                           MaixCAM2 程序
  steel_ball_yolo11_320x256.mud     模型描述文件
convert_maixcam2/
  export.onnx                       Pulsar2 输入
  datasets/train.tar                INT8 校准数据
  config/*.json                     NPU/VNPU 配置
  build_in_pulsar2.sh               一键转换脚本
tools/
  pc_demo.py                        电脑摄像头/图片/视频测试
  train.py                          训练
  export_onnx.py                    ONNX 导出
  prepare_maixcam2_onnx.py          MaixCAM2 输出层整理
```

## 先在电脑上测试

在项目根目录运行：

```powershell
python tools/pc_demo.py --source 0
python tools/pc_demo.py --source "你的图片.jpg" --save result.jpg
python tools/pc_demo.py --source "你的视频.mp4" --save result.mp4
```

默认阈值 0.20。远处漏检可试 `--conf 0.15`，误检多则提高到 `0.25`。先保证目标在模型输入中直径大于约 8 像素；小于 8 像素时，仅靠当前 320 输入可靠性仍会明显下降。

## 生成 MaixCAM2 的 AXModel

MaixCAM2 不能直接运行 `.pt` 或普通 `.onnx`。官方流程需要 Pulsar2 Docker，目标硬件为 AX620E。进入 `convert_maixcam2` 目录后运行：

```bash
docker run -it --net host --rm -v "$PWD":/data -w /data pulsar2:6.0
bash build_in_pulsar2.sh
```

转换成功后，`convert_maixcam2/out` 应包含：

```text
steel_ball_yolo11_320x256_npu2.axmodel
steel_ball_yolo11_320x256_npu1.axmodel
steel_ball_yolo11_320x256.mud
```

V3 已使用官方 Pulsar2 6.0 为 AX620E 完成 NPU2 与 NPU1 两种 `.axmodel` 转换，文件位于 `ready_for_maixcam2/steel_ball_yolo11_320x256/`。正式比赛前，仍建议用 MaixCAM2 实拍代表性画面重新制作 INT8 校准集，以进一步降低量化域差异。

## 放入 MaixCAM2

在 MaixVision 中连接设备，把上面三个模型文件放到：

```text
/root/models/steel_ball_yolo11_320x256/
```

然后运行 `deploy_maixcam2/main.py`。画面中绿色框表示普通检测，黄色框表示当前发送给主控的主目标，红色十字为平滑后的控制中心。

## UART 接线和数据包

- MaixCAM2 A21（TX）接主控 RX。
- MaixCAM2 A22（RX）接主控 TX。
- 两块板必须共地。
- 串口参数 115200、8N1。

每帧 15 字节：

```text
AA 55 | flags seq count | dx(int16 LE) dy(int16 LE)
      | diameter(uint16 LE) score(uint16 LE) | checksum 0D
```

- `flags bit0=1` 表示发现目标。
- `dx/dy` 是目标中心相对画面中心的像素偏差。
- `diameter` 是检测框宽高平均值。
- `score` 是置信度乘 1000。
- `checksum` 是从 flags 到 score 所有字节之和的低 8 位。

## 赛题公布后的正确升级顺序

1. 先确认球材质、直径、数量、背景、距离范围以及是否允许球互相遮挡。
2. 用 MaixCAM2 原镜头采集近/中/远、顺光/逆光、运动模糊和无球负样本。
3. 标注实际要控制的对象；如果只追一个球，要先定义多球时的选择规则。
4. 在当前 `best.pt` 上微调，重新导出并用真实图片做 INT8 校准。
5. 最后联调 UART、云台/小车控制环，不要用检测框左上角控制，要用程序发送的平滑中心 `dx/dy`。

## 图片授权

下载脚本仅使用 Wikimedia Commons API 返回的可追溯文件，并把作者、授权协议和原始页面写入 `datasets/web_sources/sources.json`。正式公开或提交数据集前应再次核对各文件授权要求。
