# Third-party notices

本文件列出仓库内含第三方代码的位置及其许可来源。**没有把上游许可证文件复制进来的条目，标记为 OPEN， redistribution 前必须补齐。**

## 当前随仓库发布的 vendored 代码

| 路径 | 上游 | 许可（声明来源） | 本地改动 |
| --- | --- | --- | --- |
| `ros1_ws/src/vendor/Lite3_SLAM/octomap_mapping/` | [OctoMap/octomap_mapping](https://github.com/OctoMap/octomap_mapping)（`octomap_server`） | BSD-3（上游声明）；**许可证文件未随包保留 → OPEN** | 本地补丁：地面相对占据 `ground_band.hpp`、散点滤除 `projected_speckle.hpp`、坡度 `ramp_profile.hpp`（含同名纯测） |
| `ros1_ws/src/vendor/cmu_exploration/` | CMU `local_planner` / `terrain_analysis` / `terrain_analysis_ext`（维护者 Ji Zhang, CMU）。**具体上游仓库地址本仓库未留痕 → OPEN** | 各包 `package.xml` 声明 `BSD`；**许可证文件未随包保留 → OPEN** | 仅保留上述 3 个包（18 个文件）；话题与坐标系按本仓库 remap |
| `host_ui/app/explore.py` 的观测点回退算法 | [hrnr/m-explore](https://github.com/hrnr/m-explore/tree/noetic-devel) `explore/include/explore/costmap_tools.h` 的 `nearestCell` BFS | BSD，完整声明文本见 [host_ui/THIRD_PARTY_NOTICES.md](host_ui/THIRD_PARTY_NOTICES.md) | 加了物理搜索上限、known-free 遍历与对角拐角检查 |

本仓库自研、不属于第三方的相邻代码：`ros1_ws/src/cmu_lite2_bridge/`（`cmu_lite2_bridge_node`，复用
`lite2_sim/hardware/navigation_height/height_projection.hpp`）、`lite2_sim/hardware/cmu/` 下的两个
launch、`lite2_sim/hardware/cmu_cmd_vel_adapter.py`。这些按根 [LICENSE](LICENSE) 与
`lite2_sim/package.xml` 的 `Proprietary` 声明处理。

## 已移除的 vendored 代码（2026-11-29 起）

`ros1_ws/src/vendor/Lite3_Navigation/`（含 `fast_gicp` 及其 Eigen/Sophus/nvbio/pybind11 子模块、
`hdl_global_localization`、`hdl_localization`、`ndt_omp`、`teb_local_planner`）与
`ros1_ws/src/vendor/m-explore/` 已从工作区删除，被 `cmu_exploration` + `cmu_lite2_bridge` 取代
（见 [CMU 导航轨](docs/subsystems/onboard/CMU_NAVIGATION_TRACK_20261129.md)）。
它们各自的许可证文本随目录一起删除；如果该轨道回滚，需重新取回上游许可证。
机载实际运行的 TEB 来自 apt 安装的 `teb_local_planner`（0.8.4），不属于本仓库分发范围。

## 依赖与外部资产

Python 依赖列在各自的 requirements 文件中，并保留上游包分发的许可声明；机载锁文件记录精确版本与
哈希，wheel 元数据携带包级许可信息。厂商 SDK、搜救模型权重（`research/rescue_vision/weights/`）
与数据集需要**逐个来源**做许可审查后才能再分发。
