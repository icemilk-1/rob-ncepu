# TF timing report

25秒被动采样结果位于 baseline/timing_before.json，未发布运动指令。

250个LiDAR帧中249个不同采集时间成功匹配 odom←rslidar、odom←base_link、map←base_link。LiDAR接收帧龄p95约26.6ms，odom约149.7ms，latest odom TF年龄诊断p95约222.7ms。此轮未复现1.2秒落后。初始future extrapolation通过有界等待原采集时间TF解决，没有替代为latest TF。

厂商 map2odom_publisher.py 对缓存校正反复使用Time.now()，采样25秒期间原始 /hdl_graph_slam/odom2pub 无更新。新入口独立检查原始校正来源，缺失则localization_invalid。P1完整有效定位尚未通过，成功历史TF查询不能单独证明地图校正时效。

机载墙钟处于2018年，Windows为2026年。ROS时间和同机CLOCK_MONOTONIC分别使用，不直接相减。系统时钟、传感器授时、原始校正发布及负载下连续时效仍待修复和长时验证。
