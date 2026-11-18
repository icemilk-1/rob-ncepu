# Lite2 SCAN 实机软件部署进度

## 机载平台

SSH 实查设备为 NVIDIA Jetson Xavier NX Developer Kit，aarch64，Ubuntu 18.04.4，ROS Melodic，Python 3.6.9，L4T R32.4.2，CUDA 10.2。当前现场系统与任务描述的 Noetic 存在版本差异，本轮在现有 Melodic 平台构建独立工作空间。

## 当前部署

源码已上传到 `/home/ysc/airace_scan_real_20261117/src/planner`，包含 SCAN 五个规划包。catkin 构建采用 `nice -n 10 catkin_make -j1 -l1`，进程 PID 为 12850。最近一次检查仍处于依赖配置阶段，成功生成规划器可执行文件的证据尚待取得。构建日志在该工作空间的 `build.log`。

真实传感器适配节点 `scan_sensor_shadow` 已部署并启动，PID 16267，使用机载 ROS Python。节点订阅实际 LiDAR 和现有路径话题，在云帧时间查询机身/雷达 TF，向 `/scan_shadow/input/*` 发布通过输入检查的数据并输出 `/scan_shadow/sensor_status`。首次确认状态为 `tf_unavailable_at_cloud_stamp`，证据见 `sensor_shadow_deployment.json`。

规划器启动、三维门禁及赛段状态机的持续运行尚待完成。legacy/scan 切换与回退尚待集成。运动准入和 S0 实机测试均待完成。

上位机实时 `/api/config` 显示当前探索入口为 `sim_ported`。同期 `/api/status` 显示 hdl_graph_slam 定位有效且地图有效，先前定位缺失的采集快照已由现场运行状态更新。

本地证据包括 `platform_audit.json`、`ros_inventory.json` 和 `build_observation.json`。后续 `rostopic info /odom` 检查发生 SSH 命令读取超时，尚未生成定位专项审计结果，需重查该命令和 ROS master 状态。
