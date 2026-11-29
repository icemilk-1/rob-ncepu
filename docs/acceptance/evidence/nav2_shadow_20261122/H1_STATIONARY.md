# H1 静止实验 + live 容器时间域核查（2026-11-22）

## H1：静止 21 s 连续采样（无容器、无运动）

- `localization.valid=True` **全程 30/30**；`reason=matched_at_cloud_stamp`；`map_correction_reason=original_graph_correction_and_mapper_active`；`pose_gate.mode=shadow`。
- `graph_activity_age_s` 范围 **0.0018–0.0869 s**，`graph_active=True` 全程，`age_s` 0.15–0.39 s。
- `/hdl_graph_slam/read_until` 实测 **21.5–21.8 Hz**，最大间隔 **0.143 s**（< 0.36 s 门限）。
- 结论：**H1 未复现**。静止时 `read_until` 持续发布，`graph_activity` 未超过门限；"静止 ⇒ 不再发布 ⇒ 定位无效"的因果不成立（至少本轮不成立）。

## 关键异常记录

1. `read_until` 的 `frame_id="/rslidar_points_self_filtered"`，**不是** `/rslidar_points` 或 `/filtered_points`；`stamp` 字段在 `rostopic echo` 中为空。需要确认 ingress/门禁是否对 frame_id/stamp 有隐式预期。
2. 00:16:45–48 的 `localization_invalid` 翻转发生在 **live Nav2 容器运行期间**（容器 4 CPU 限制 + SLAM/桥/雷达同机）。H1 的干净静止样本（无容器）完全健康 ⇒ 更可能是 **CPU/时序竞争** 导致 `graph_activity_age` 瞬时超过 0.36 s，而不是静止本身。
3. live 容器 `nav2.log`：**26 条** `Message Filter dropping ... earlier than all the data in the transform cache`、**365 条** `observation buffer has not been updated`（34–37 s）。实时代价地图的障碍层实际没有更新；在此时间域修复前，任何 costmap/动态层调参都不可解释。

## 根因（2b 确认，2026-11-22）

- ingress 的 `graph_activity` 白名单只认 `/rslidar_points` 与 `/filtered_points`；现场 `read_until` 的 `frame_id=/rslidar_points_self_filtered` → **活动时间戳从未更新** → `graph_active=False` → `transport.py:265-267` 判 `localization.valid=False` → 定位周期性翻转/锁死。
- `read_until` 本身 21.5–21.8 Hz 正常；**“静止停发”假设不成立**。翻转与该白名单不匹配一致（live 容器只是让时序更紧）。
- 冻结补丁：白名单加入 `/rslidar_points_self_filtered`；`graph_active` 从 `localization.valid` 摘出，改为慢诊断（2 s fresh 窗口、10 s warn、`graph_activity_stale/recovered` 事件）。部署后查 `/api/status` 的 `localization.graph_health`。
- 等级：根因静态确认（2b）；运行时验证待 FREEZE 部署后。

## 下一步

- 受控 CPU 对照：容器 `--cpus` 降到 1–2 或 `nice` 降低容器优先级，重复 15 s 采样 `graph_activity_age`；若翻转消失，确认是资源竞争。
- 修 TF/点云时间域（live_inputs 端到端年龄、TF 缓存窗口）后再谈 costmap/动态层。
- 动态层手动节点试跑（C3）尚未执行；在时间域问题未定位前只做观测，不接导航。
- N2/live Nav2 按协调板暂缓，等 FREEZE + graph_active/costmap 补丁。

证据：`h1_stationary.log`、`/dev/shm/airace-nav2-export/nav2.log`（113 KB）。