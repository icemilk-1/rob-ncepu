# Control authority audit

P0采样证据位于 navigation_benchmark/results/p6_onboard/baseline。

原25Hz计算循环在Windows Host，SSH stream发布 /airace/cmd_vel，机载 airace_vendor_bridge 发送SDK UDP。新 OnboardNode 的25Hz循环在Xavier，ROS ingress仅发布String影子候选。当前没有向新控制器授予SDK权限。

执行桥 guarded_velocity 检查使能、模式确认、状态与命令反馈、深度、姿态、遥控接管及命令超时。急停锁存及恢复继续沿用原链路。P0实际部署 lite2_live.py 未导入工作区新增 obstacle_guard，必须补齐真实独立障碍门禁后才能通过运动准入。

影子停止确认仅表示候选归零，sdk_stop_confirmed=false。SDK实际零速执行确认与控制权原子交接尚待验收。

回退包包含 working_sources.zip、installed_windows.zip、robot_runtime.tgz、slam_runtime_binaries.tgz 和配置/ROS图快照。源码未提交改动已按实际文件备份。新服务部署于独立目录。
