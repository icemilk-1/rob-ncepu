# 模型与权重清单（SHA256）

本文件为权重/模型**清单与引用**，实际权重按脚本引用路径存放于 `research/rescue_vision/weights/` 等位置（保持相对引用不破坏）。

## 已迁入权重

| 文件 | 大小 | SHA256 | 用途/状态 |
|---|---|---|---|
| `research/rescue_vision/weights/yolov8n.pt` | 6.25 MB | `F59B3D833E2FF32E194B5BB8E08D211DC7C5BDF144B90D2C8412C47CCFC83B36` | COCO sports-ball 基线；离线 F1@IoU0.5=0.530 |
| `research/rescue_vision/weights/yolov8n_hslvision.pt` | 5.95 MB | `38BAA208B5F3A02CC8008E0B34A67FFDB55CD57A046228F589D7B106057F4BA7` | HSLVision 微调；离线 F1@IoU0.5=0.895；**仅离线验收，真机未验证** |
| `research/rescue_vision/weights/yolov8n_hslvision.torchscript` | 11.8 MB | `2BAE2C1B03F249D6C4417707959AD403A4F3DE7B94C99A7074C294CAC3117182` | TorchScript 导出（部署候选） |
| `research/rescue_vision/training/hslvision_yolov8n/weights/best.pt` | 5.95 MB | `38BAA208B5F3A02CC8008E0B34A67FFDB55CD57A046228F589D7B106057F4BA7` | 训练最优，与部署微调权重一致 |
| `research/rescue_vision/weights/yolov8n_ball_h_capture_20261127.pt` | 5.94 MB | `3A7EBFFB3A94104D6D9083EA23C1FC9B24DC91C97F4124DE1684539BC9BFED10` | 两类 `[soccer_ball, finish_h]`；capture-split 划分 |
| `research/rescue_vision/weights/yolov8n_ball_h_capture_20261127.onnx` | 11.7 MB | `0F6DE305B445E9CB2218561B25215DB85095663FEAE24EACDEDD4658D475C88F` | 同上导出；ONNX-PT 一致性已验证 |
| `research/rescue_vision/weights/yolov8n_ball_h_public1k_20261127.pt` | 5.94 MB | `E94583190144A66696D48459392D4A7B0CA344ADE734AE69354533AAF8AC95E7` | 两类模型在 capture 基础上扩训练（public 1k 划分）；部署候选 |
| `research/rescue_vision/weights/yolov8n_ball_h_public1k_20261127.onnx` | 11.7 MB | `8595B024079DFC46637B7889353526CC2E3F33E723426077DDC39094B90ACC14` | 同上导出；**仅离线，未上机** |

## 球 + H 两类模型（2026-11-27 训练，2026-11-29 迁入）

原临时路径 `tmp/lite2_vision_20261127/training_capture_split/candidate/weights/best.{pt,onnx}` 与
`tmp/lite2_vision_1k_20261127/training/public_1k/weights/best.{pt,onnx}` 已移入上表，哈希与 11-27 会话报告一致。

- 类别：`[soccer_ball, finish_h]`（`finish_h` 对应机载运行时的 H 终点标签；需要后端映射成 `h`）。
- 数据：capture-split 88/24/53 帧；public 1k 1610/131/178 帧（球实例 1356/79/136，H 240/48/19）。来源：HSLVision 实拍 1020 + torso21 实拍 270 + 公共合成图 320；**H 标签全部来自合成合成图，不是现场地面标记**。
- 导出：`format=onnx, imgsz=640, device=cpu, opset=12, simplify=False, dynamic=False`；单输出 `output0`，形状 `(1, 6, 8400)`（4 框 + 2 类，无内置 NMS）。
- ONNX↔PT 一致性：53 帧、40 个检测、IoU 0.97、最大置信度差 7.2e-4。
- 测试指标（conf 0.5、IoU 0.5）：
  - capture：soccer_ball P 1.000 / R 0.686；finish_h P 1.000 / R 0.842
  - public 1k：soccer_ball P 0.891 / R 0.779；finish_h P 0.882 / R 0.789
  - public 1k 验证集 @ conf 0.1：finish_h P 1.000 / R 1.000
- 运行：本机 OpenCV 4.10 `cv2.dnn.readNetFromONNX` 可加载，CPU 单次前向约 104 ms；Xavier 的 OpenCV 4.1.1 / onnxruntime 是否可用**未验证**。
- 后端：`run_rescue_vision.py` 在 `~weights` 以 `.onnx` 结尾时自动使用 `OnnxSoccerDetector`（letterbox + YOLOv8 头解码 + 逐类 NMS，`finish_h` → `label:"h"`），不需要 Torch/Ultralytics。对 12 张带标注合成图的本地验证：两类匹配 IoU 0.92–0.98。
- 证据等级：OFFLINE-ONLY。真实 H 地面标记与 D435i 废墟域均未验证；上机 NEEDS-HW。

## 官方仿真场景（物理几何）

| 文件 | 大小 | SHA256 | 校验 |
|---|---|---|---|
| `F:/airace_projects/simulation/resources/training-package-v8/robotics-bench-go2-competition-training-resources/scene/mujoco/competition-course.mjb` | 62.58 MB | `2DD875D238040D9A8616869CB2E30D00ABF131B48B89B011AF6DC10BD264089C` | 与官方 `SHA256SUMS` 条目一致；已随官方仿真迁出本仓库 |

机器人 MuJoCo 模型转换缓存：`F:/airace_projects/simulation/lite2_sim/mujoco/models/<digest>/lite2.xml`（厂商 Lite2 URDF + `assets/*.dae` 经 trimesh 转换，含边界误差校验清单；已随官方仿真迁出本仓库）。

## 未迁入（仅参考，保留于旧工作区）

| 文件 | SHA256 | 原因 |
|---|---|---|
| `F:\airace\yolo26n.pt`（5.29 MB） | `9B09CC8BF347F0FC8A5F7657480587F25DB09B34BF33B0652110FB03A8AD4FEF` | 代码中无任何引用，实验性未使用权重，不属于已验证管线 |

## 域转移已知失败（保留为证据，勿当作通用能力）

HSLVision 微调模型与 COCO 基线均漏检外部近距 CC0 足球照片（分别误判为 robot / toilet）。足球场模型不代表废墟场景；真机废墟域需另行标注与验证。
