# 首次真机 GOTO 验收（2018-01-29 00:13:53）

- 目标地址：`http://127.0.0.1:8720`
- 距离：1 m
- 结果：**14 通过 / 1 失败**
- 分级：自主 GOTO 运动 **NEEDS-HW**；障碍停车 DEFERRED（操作员 2026-11-21 决定关闭障碍门禁，探索前部署 obstacle_sensor_node + 标定）

| 检查项 | 结果 | 说明 |
| --- | --- | --- |
| 链路连接 | PASS | kind=onboard detail=机载 ROS 数据 |
| 状态帧增长 | PASS | 6600 -> 6631 |
| 状态帧龄 ≤1.0s | PASS | age=0.033 s |
| 深度心跳 ≤0.5s | PASS | depth_age=0.035 s |
| 定位有效 | PASS | reason=matched_at_cloud_stamp |
| 急停未锁存 | PASS | estop=False |
| 电量满足首动下限 | PASS | 87.0% ≥ 25% |
| first_motion profile 生效 | PASS | {"enabled": true, "max_forward_m_s": 1.0, "max_yaw_rad_s": 0.5, "max_goto_distance_m": 2.0, "min_battery_percent": 25.0, "max_travel_m": 2.5, "active": true} |
| 验收距离不超过机侧上限 | PASS | distance=1 m cap=2 m |
| 取得操控权 | PASS | 已取得操控权 |
| 清理前一任务 | PASS | 任务已取消，已请求零速 |
| 使能请求 | PASS | 机载控制租约已存在 |
| 使能确认 | PASS | {"armed": true, "mode_confirmed": true, "reason": "enabled", "depth_age_s": 0.074, "depth_fresh": true, "pending": null, "last_error": ""} |
| 主 GOTO 任务受理 | PASS | 已规划 3 个路径点 |
| 主 GOTO 到点 succeeded | FAIL | state=failed result=blocked |
