# 终点标志 H 检测（独立 OpenCV 节点）

2026-11-29 定案。目标：在不依赖 Ultralytics/Torch/ONNX 的前提下，产出机载运行时已认识的 `label:"h"` 视觉事件，用于结束探索；足球检测与模型运行时另轨推进，互不阻塞。

**2026-11-29 调整（用户决定）**：主路径改为**单一 ONNX 后端**——同一个 `yolov8n_ball_h_*_20261127.onnx` 同时输出足球与 `finish_h`，`run_rescue_vision.py` 按 `.onnx` 后缀自动选择 `OnnxSoccerDetector`（OpenCV DNN，不需要 Torch/Ultralytics）。本文档描述的独立 OpenCV 节点保留为"不依赖模型运行时"的兜底，暂不部署，等 Xavier 实测推理速度后再决定去留。

## 背景与选型

- 机载视觉节点 `run_rescue_vision.py` 的检测层硬依赖 `ultralytics`（[soccer_vision.py](../../lite2_sim/controllers/sensor_capture/navigation_core/soccer_vision.py)），Xavier 为 torch 1.6 / ROS Melodic，无法安装 ultralytics 8.x；换 `.torchscript`/`.onnx`/`.engine` 都不解除该依赖。
- 现有 HSLVision 权重七类（`ball, goalpost, robot, l_intersection, penalty_mark, t_intersection, x_intersection`）不含 H，无法确认终点。
- H 是静止、形状先验极强的印刷字母，不需要通用检测器的泛化能力；因此采用**传统候选 + HOG/SVM**，只用 OpenCV。

备选与排除：裁判接口若下发终点事件，本节点降为备份（`onboard.finish_marker.enabled=false` 可关）；YOLOv8 加 H 类需同时解决训练域、标注量与推理后端，暂不做。

2026-11-29 复核补充：11-27 训练的两套 ONNX 模型（两类 `soccer_ball`、`finish_h`，opset 12 / 静态 / 640，ONNX 与 PT 一致性已验证）已从 `tmp/` 迁入 `research/rescue_vision/weights/`，并登记于 [model-manifest.md](model-manifest.md)。因此 H 有两个候选实现：ONNX 模型（若层一 ONNX 后端打通）与本节点（不依赖模型运行时）。两者都缺真实现场 H 帧验证，且模型的 H 标签来自合成合成图。

## 组成

| 文件 | 作用 |
| --- | --- |
| `lite2_sim/controllers/sensor_capture/navigation_core/h_marker.py` | 候选框、patch/描述子、SVM 打分、事件封装 |
| `lite2_sim/tools/vision/train_h_marker.py` | 现场帧训练与留出评估 |
| `lite2_sim/scripts/run_finish_marker.py` | ROS1 节点：RGB-D 对齐、图像时刻 TF、发布 `/rescue/detections` |
| `lite2_sim/launch/finish_marker.launch` | 部署入口 |

复用（不复制）：`aligned_depth_frame`、`localize_detections`（soccer_vision）、`camera_transform_matrix`、`project_depth_pixel`（rescue）。

## 数据流与判决

1. 订阅彩色/对齐深度/CameraInfo，`LatestFrameQueue` 只保留最新帧；按 `~max_rate_hz`（默认 5 Hz）限速处理。
2. 候选：自适应阈值（双极性）+ 形态学 + 外轮廓，按面积、长宽比、填充率过滤，NMS 至 `~max_candidates`。
3. 打分：候选拉伸为 64×64 灰度（直方图均衡）→ HOG（1764 维，L2 归一）→ 线性 SVM；`confidence = sigmoid(score_sign * margin / scale)`，即 0.5 恰好是 SVM 边界，**不是标定概率**。
4. 事件：`lite2-target-detection-v1`，`label:"h"`，进 `detections`（`localize_detections` 只本地化 `detections`；`other_detections` 中的项不会得到 `localization_valid`，会被早停门控拦下）。`RescueTargetTracker` 只接收 ball 类标签，H 不会生成受害者目标。
5. 只发布含候选的帧；`~status` 每秒上报计数、推理 p95、`model_checksum`、阈值与频率。事件里的 `proposed_candidates` 用来区分"画面没有候选"和"候选被分类器拒绝"，便于现场调参。空候选不发布，避免污染记录器。
6. 终点判决仍由机载运行时负责：三帧/1 s + `image → localization → pose → goals → 区域/距离` 门控，本方案不改动。

## 训练与评估

数据格式（相对 `--frames` 根目录的路径）：

```json
{
  "frames": {"session-a/frame_0001.png": [[x1, y1, x2, y2]]},
  "sessions": {"session-a/frame_0001.png": "session-a"}
}
```

含 H 的帧必须登记；未登记的帧按无 H 处理。有 `sessions` 时按场次切分，否则按固定种子按帧切分（不推荐按帧随机切分）。

```powershell
python lite2_sim/tools/vision/train_h_marker.py --frames <帧目录> --labels <labels.json> --output <模型目录> --val-fraction 0.25
```

输出 `h_marker.svm.xml` 与 `h_marker.json`（含 `sha256`、`score_sign`、`score_scale` 与训练计数）。评估报告同时给出候选召回、分类 precision、误检/帧与端到端召回——**候选召回与分类召回必须分开看**，前者决定上限。

预检（不启动 ROS）：

```bash
python3 lite2_sim/scripts/run_finish_marker.py --preflight --model <模型目录>/h_marker.json
```

成功判据只是"导入齐全 + 合成图可推理"（`ok:true`），不代表模型识别能力。

## 数据规格（开工前提）

- ≥300 帧真实 H：视距 0.8 / 1.5 / 2.5 / 4 m；俯仰 0°/15°/30°；正面、逆光、阴影、地面反光、部分遮挡。
- 负样本 1:1：其他白色标记、纸片、logo、地砖缝、水洼、其他字母。
- 按采集场次切分，不按帧随机。

## 验收标准与当前等级

| 项 | 目标 | 当前 |
| --- | --- | --- |
| 离线候选召回 | ≥0.95 | 合成数据 1.00（仅证明管线，不外推） |
| 离线分类 precision | 误检 ≤0.02/帧 | 合成数据 1.00 / 0 误检 |
| 静止上机 | 状态有帧、事件格式正确、门控 reason 可见 | NEEDS-HW |
| 真实 H 识别 | 3 帧/1 s 确认、无误触发 | NEEDS-HW |

当前等级：**UNVERIFIED**（代码与离线合成测试通过，无现场帧、未上机）。不得据此声称"H 识别可用"。

## 与部署的关系

- 不改变运动链路：本节点只发视觉事件，不产生速度；`motion_output_enabled` 与 S0 门禁不变。
- 解释器：节点可用 Xavier 系统 `python3`（自带 Melodic 绑定与 OpenCV），不依赖 py3.10 视觉 venv；`h_marker.py` 保持 Python 3.6 兼容语法。`cv_bridge` 仍需与所用解释器版本匹配，这是既有前置条件。
- `run_finish_marker.py` 与 `finish_marker.launch` 需随部署包同步（CMake 已加安装规则），并在 catkin 重编译后生效。
- 现场验证顺序：预检 → 静止启动 → `~status` → `/rescue/detections` → 注入 `label:"h"` 事件确认停机与 `finish_marker_gated` 记录。

## 未决事项

- 组委会裁判接口是否直接下发"到达终点"事件（若下发，本节点为备份）。
- H 的物理规格（尺寸、材质、印刷面、是否每场位置随机）决定视距与候选参数。
- 现有 `onboard.finish_marker` 门控的现场负向测试仍列在验收前待办（见 `docs/subsystems/onboard/TEB_MIGRATION_20261125.md`）。

## 不做的事

- 不为 H 训练 YOLO，不在本轨道引入 torch/ultralytics/ONNX。
- 不改 `_observe_finish_marker` 的判决顺序与默认值。
- 不与球检测进程合并；两者各自独立启动与回滚。