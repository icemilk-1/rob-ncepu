# 模型与权重清单（SHA256）

本文件为权重/模型**清单与引用**，实际权重按脚本引用路径存放于 `research/rescue_vision/weights/` 等位置（保持相对引用不破坏）。

## 已迁入权重

| 文件 | 大小 | SHA256 | 用途/状态 |
|---|---|---|---|
| `research/rescue_vision/weights/yolov8n.pt` | 6.25 MB | `F59B3D833E2FF32E194B5BB8E08D211DC7C5BDF144B90D2C8412C47CCFC83B36` | COCO sports-ball 基线；离线 F1@IoU0.5=0.530 |
| `research/rescue_vision/weights/yolov8n_hslvision.pt` | 5.95 MB | `38BAA208B5F3A02CC8008E0B34A67FFDB55CD57A046228F589D7B106057F4BA7` | HSLVision 微调；离线 F1@IoU0.5=0.895；**仅离线验收，真机未验证** |
| `research/rescue_vision/weights/yolov8n_hslvision.torchscript` | 11.8 MB | `2BAE2C1B03F249D6C4417707959AD403A4F3DE7B94C99A7074C294CAC3117182` | TorchScript 导出（部署候选） |
| `research/rescue_vision/training/hslvision_yolov8n/weights/best.pt` | 5.95 MB | `38BAA208B5F3A02CC8008E0B34A67FFDB55CD57A046228F589D7B106057F4BA7` | 训练最优，与部署微调权重一致 |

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
