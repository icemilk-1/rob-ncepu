# ROS node graph

```mermaid
flowchart TD
  lidar[cloud_node /rslidar_points] --> slam[FAST_VGICP / hdl_graph_slam]
  slam --> odom[/odom and TF]
  slam --> octomap[octomap_server /projected_map]
  odom --> ingress[p6_onboard_ros_ingress]
  octomap --> ingress
  state[airace_vendor_bridge state / execution] --> ingress
  ingress --> ipc[Local Unix socket]
  ipc --> nav[OnboardNode shared navigation / SafetyCore]
  nav --> candidate[Diagnostic String candidate]
  ui[Existing UI task terminal] <--> nav
  host[Existing Host SSH publisher] --> bridge[airace_vendor_bridge]
  bridge --> sdk[Vendor SDK UDP]
```

当前影子 candidate 与 SDK 速度话题没有连接。/airace/cmd_vel 的实际发布者是现有 Host SSH stream，订阅者为厂商桥。人员跟踪进程发布 /cmd_vel，P0采样中其订阅者为空。新的机载生产控制权切换尚待实现与验收。
