# Lite2 ROS1 与共享导航包

- 机载入口与 ROS1 话题见 [ONBOARD_ROS1.md](ONBOARD_ROS1.md)。
- `hardware/` 包含真机桥接、传感器接入和部署工具，`onboard/` 包含机载运行时，`launch/` 包含 ROS 启动配置。
- `controllers/sensor_capture/navigation_core/` 提供上位机和机载端使用的共享导航实现；其中 MuJoCo 相关文件（`exploration_adapters.py`、`sim_frontier_port.py`）是 Host 侧适配，不是仿真器，不能按仿真代码移出。
- MuJoCo 官方场地、仿真入口和运行产物见 [F:/airace_projects/simulation](F:/airace_projects/simulation/README.md)，本包不含仿真入口。
