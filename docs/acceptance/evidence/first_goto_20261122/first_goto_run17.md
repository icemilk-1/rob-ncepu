# 首次真机 GOTO 验收（2018-01-29 00:00:57）

- 目标地址：`http://127.0.0.1:8720`
- 距离：2 m
- 结果：**11 通过 / 4 失败**
- 分级：自主 GOTO 运动 **NEEDS-HW**；障碍停车 DEFERRED（操作员 2026-11-21 决定关闭障碍门禁，探索前部署 obstacle_sensor_node + 标定）

| 检查项 | 结果 | 说明 |
| --- | --- | --- |
| 链路连接 | PASS | kind=onboard detail=机载 ROS 数据 |
| 状态帧增长 | PASS | 4193 -> 4235 |
| 状态帧龄 ≤1.0s | PASS | age=0.017 s |
| 深度心跳 ≤0.5s | PASS | depth_age=0.086 s |
| 定位有效 | PASS | reason=matched_at_cloud_stamp |
| 急停未锁存 | PASS | estop=False |
| 电量满足首动下限 | PASS | 98.0% ≥ 25% |
| first_motion profile 生效 | PASS | {"enabled": true, "max_forward_m_s": 3.0, "max_yaw_rad_s": 3.0, "max_goto_distance_m": 3.0, "min_battery_percent": 25.0, "max_travel_m": 2.5, "active": true} |
| 验收距离不超过机侧上限 | PASS | distance=2 m cap=3 m |
| 取得操控权 | PASS | 已取得操控权 |
| 起立请求 | PASS | 正在起立… |
| 起立确认 basic=6 | FAIL | basic=1 |
| 使能请求 | FAIL | 机载使能被拒绝：onboard_acquire_not_ready |
| 使能确认 | FAIL | {"armed": false, "mode_confirmed": false, "reason": "onboard_control_unavailable", "depth_age_s": 0.08, "depth_fresh": true, "pending": null, "last_error": ""} |
| 运动验收中断 | FAIL | RuntimeError: arm not confirmed |
