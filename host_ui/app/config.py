"""上位机配置：默认值、校验与持久化。

配置分四层：链路（link）、安全限幅（limits/safety）、地图（map）、导航（nav）。
所有运行期可调参数都经过 :func:`normalize` 收敛到安全范围，防止界面填错值
直接把机器狗速度上限放大。
"""
from __future__ import annotations

import copy
import json
import sys
import tempfile
import math
from pathlib import Path
from typing import Any


DEFAULTS: dict[str, Any] = {
    "schema_version": 1,
    "link": {
        "kind": "mock",
        "options": {},
        "reconnect": {
            "enabled": True,
            "min_delay_s": 1.0,
            "max_delay_s": 10.0,
        },
    },
    "limits": {
        # 硬件/安全层硬限幅，界面滑块不能超过它（2026-11-22 操作员决定：0–3 统一）
        "max_forward_m_s": 3.00,
        "max_reverse_m_s": 3.00,
        "max_yaw_rad_s": 3.00,
        "max_accel_m_s2": 3.00,
        "max_yaw_accel_rad_s2": 3.00,
        # 默认手动点动速度（可调范围 0–3，默认按现场 1 m/s 起）
        "teleop_linear_m_s": 1.00,
        "teleop_angular_rad_s": 1.00,
    },
    "safety": {
        "command_timeout_s": 0.35,   # 浏览器心跳超时 -> 零速
        "state_timeout_s": 1.50,     # 状态反馈超时 -> 零速
        "ready_basic": 6,            # basic==6 视为站立/力控可运动
        "joystick_threshold": 0.03,  # 厂商遥控摇杆接管阈值
        "takeover_hold_s": 0.50,     # 摇杆回中后继续屏蔽的保持时间
        "estop_reset_hold_s": 1.20,  # 界面长按复位时间（仅 UI 参考）
        "low_battery_percent": 20.0, # 低电量告警阈值
        "nav_operator_timeout_s": 2.50,  # 无操作者心跳时导航/探索自动取消（前端 1 s 心跳 + 1.5 s 容差）
        "vendor_estop_on_estop": True,
        "require_operator": True,    # 是否强制"操作权"独占
    },
    "posture": {
        "timeout_s": 20.0,           # 站/趴切换确认超时（包含首次起立准备时间）
        "settle_margin_s": 1.0,      # 姿态切换期间额外禁运动时间
    },
    "nav": {
        "enabled": True,
        "max_speed_m_s": 1.00,
        "max_yaw_rad_s": 0.50,
        "tolerance_m": 0.30,
        "yaw_tolerance_deg": 15.0,
        "lookahead_m": 0.45,
        "adaptive_lookahead_enabled": False,
        "adaptive_lookahead_min_m": 0.20,
        "adaptive_lookahead_time_s": 0.8,
        "collision_horizon_s": 2.0,
        # Lite2 0.60 x 0.44 m body envelope: corner radius sqrt(0.30^2 + 0.22^2)
        # is 0.372 m. Use 0.45 m so the full body, not only path centreline,
        # clears walls with map/TF error margin.
        "inflate_m": 0.45,
        "allow_unknown": False,
        # 共享核心落点容差：目标格被障碍/未知/残影遮挡时允许移到半径内
        # 最近的已知空闲格（见 nav.plan_path）；allow_blocked 需显式开启。
        "goal_snap_radius_m": 0.0,
        "goal_snap_allow_blocked": False,
        # 机载自主导航唯一速度建议来源：ROS1 move_base + TEB 适配器出口。
        # 旧版 custom / motion_source 配置只为兼容读取，不再启用本地跟踪器。
        # TEB 模式的未知区口径（2026-11-25 计划第 3 条）：目标与规划只走
        # 已知自由格；custom 模式仍按 allow_unknown 的历史语义。
        # 注意：把本键设为 false 只放开运行时准入/选点；全局规划器仍是
        # lite2_sim/hardware/teb/global_planner_params.yaml 的
        # allow_unknown=false，两者必须一起改才能真走未知。
        "teb_requires_known_free": True,
    },
    "teb_motion": {
        # 机载 TEB 适配器（lite2_sim/hardware/teb_cmd_vel_adapter.py）出口。
        # 适配器只发建议，SafetyCore/租约/执行传输仍是唯一速度出口。
        "socket_path": "/dev/shm/airace-teb.sock",
        "stale_s": 0.3,
        "fresh_s": 0.2,
        "silence_reconnect_s": 0.0,
        "result_actionable_s": 0.0,
        # 目标启动宽限（0=自动 max(6.0, 连接宽限)）：外部规划器收目标后首帧可能延迟数秒。
        "goal_grace_s": 0.0,
        # 到点完成宽限（0=自动 min(2.0, max(1.0, 3×stale_s))）：TEB 到点正常停发
        # 速度后，动作 result 可能晚于终态 status 到达；宽限内回零等待结果，
        # 不判 teb_suggestion_stale；超过宽限仍无 result 才停车并暂停。
        "result_grace_s": 0.0,
        # 停滞诊断（只记录事件，不参与门禁）：TEB 持续给出非零建议但实测位移
        # 低于阈值达到该时长时，记录一次建议→安全裁决→桥下发→实测位姿链。
        "stagnation_s": 5.0,
        "stagnation_disp_m": 0.05,
        # 持续无位移的 fail-closed 停车阈值（0=只诊断不停车）。底盘持续不响应
        # 时停车并暂停任务，避免无限下发非零建议。
        "stagnation_stop_s": 15.0,
    },
    "first_motion": {
        # 首次真机运动 profile：只收紧、不放宽。enabled=false 时完全不生效。
        # 启用后 normalize() 把下列上限并入 limits/nav，现有钳制链
        # （SafetyCore → PointNavigator → 执行传输 → 桥）自动生效。
        "enabled": False,
        "max_forward_m_s": 0.10,
        "max_yaw_rad_s": 0.30,
        "max_goto_distance_m": 2.0,
        "min_battery_percent": 25.0,
        "max_travel_m": 2.5,
    },
    "explore": {
        "exploration_controller": "legacy",
        "shared_core_enabled": True,
        # 起点小气泡内的自膨胀半径（0 表示关闭；必须小于 nav.inflate_m）。
        "start_inflate_m": 0.0,
        "start_escape_autonomy": False,
        # 起点脱离区半径（0 = 自动取 max(0.5, 3 * start_inflate_m)）。
        "start_exit_m": 0.0,
        "risk_weight": 1.0,
        "goal_hold_s": 2.0,
        "switch_improvement": 0.25,
        # 前沿探索建图：只产生"下一个目标点"，速度仍由 nav + SafetyCore 下发
        "enabled": True,
        "min_frontier_cells": 8,        # 小于该规模的前沿簇忽略
        "min_goal_distance_m": 0.80,    # 避免选择车身附近前沿造成原地踏步
        "max_goal_distance_m": 15.0,    # 单次探索目标的最远直线距离
        "gain_weight": 0.5,             # 信息增益权重：score = dist - weight*sqrt(gain)
        "blacklist_radius_m": 0.30,     # 卡死/不可达目标的拉黑半径
        "max_backoff_m": 0.50,          # 前沿目标向机器人一侧回退（避开障碍膨胀区）的最大距离
        "max_consecutive_failures": 3,  # 连续失败多少次进入短暂重选冷却
        "blacklist_ttl_s": 30.0,         # 失败前沿冷却时间，到期后允许新地图证据重新评估
        "observation_wait_s": 3.0,      # 到达前沿后停车观测，避免原地重复选点
        "observation_timeout_s": 15.0,  # 等待时长诊断字段；不再据此终止探索
        # 不同 H 早停保护：完成至少 N 个探索目标前不承认 finish_region 到达
        # （0=关闭）。起点与终点共用 H 时，防止首个 tick 就把起点当成终点。
        "finish_region_min_goals": 1,
        "start_clearance_retry_s": 1.0,
        "start_clearance_max_attempts": 5,
    },
    "map": {
        "file": None,              # 启动时加载的地图路径；None 则按 demo 生成
        "demo": True,
        "align": {"x": 0.0, "y": 0.0, "yaw_deg": 0.0},
    },
    "web": {
        "host": "127.0.0.1",
        "port": 8710,
        "token": "",                 # 访问令牌；留空时仅允许回环地址且校验 Origin
        "allowed_origins": [],       # 额外允许的 Origin，如 http://192.168.1.101:8710
        "max_clients": 6,
        "max_message_bytes": 65536,
    },
    "record": {
        "enabled": False,
        "dir": "host_ui/sessions",
        "hz": 10.0,
    },
    "perception": {
        "map_topic": "/projected_map",
        "depth_topic": "/camera/depth/image_rect_raw",
        "lidar_topic": "/rslidar_points",
        "obstacle_topic": "/airace/obstacles",
        "depth_max_age_s": 0.5,
        "lidar_max_age_s": 0.36,
        "map_correction_max_age_s": 8.0,
        "obstacle_max_age_s": 0.5,
        "expected_depth_encodings": ["16UC1", "32FC1"],
        "expected_depth_frame": None,
    },
    "onboard": {
        "finish_marker": {
            "enabled": True,
            "labels": ["h", "finish", "finish_marker", "终点"],
            "min_confidence": 0.5,
            "min_frames": 3,
            "window_s": 1.0,
            # 不同 H 早停保护（2026-11-28 P0-c）：至少完成 min_goals 个探索
            # 目标后才认 H；无 finish_region 时还需离探索起点 >= min_distance_m；
            # 有 finish_region 时允许在 区域半径 + finish_region_margin_m 内确认。
            "min_goals": 1,
            "min_distance_m": 2.0,
            "finish_region_margin_m": 0.5,
            "require_image_valid": True,
            "require_localization": True,
        },
    },
    "competition_report": {
        # 赛事目标上报证据链（离线可测，默认关闭；接线见
        # docs/subsystems/onboard/COMPETITION_TARGET_REPORTING_20261130.md）。
        "enabled": False,
        # 本轮文件根目录（相对 data_root），每轮一个 <task_id>/ 子目录。
        "round_dir": "host_ui/rounds",
        # 外发上报是尽力而为：URL/鉴权/字段名全部在这里配，未定接口时留空即可，
        # 留空 = 完全不外发，只落盘本地证据。
        "reporter": {
            "url": "",
            "method": "POST",
            "headers": {},
            # 鉴权字段名与取值都不硬编码；token/username/password 优先读
            # *_env 指定的环境变量名，避免把密钥写进 config.json。
            "auth": {"scheme": "none", "header": "Authorization", "token_env": "",
                      "username_env": "", "password_env": ""},
            # 内部语义事件名 -> 官方事件名（未定接口时留空，原样透传）。
            "events": {"task_started": "", "target_detected": "", "task_finished": ""},
            # 内部字段名 -> 官方 payload 字段名（未定接口时留空，原样透传）。
            "field_map": {},
            "timeout_s": 3.0,
            "retries": 3,
            "retry_backoff_s": [0.5, 2.0],
            "queue_capacity": 64,
            # 目标是公网 IP 字面量时直接拦截，只允许局域网/回环/链路本地地址。
            "block_public_destinations": True,
        },
    },
}


def deep_merge(base: dict, override: dict) -> dict:
    """递归合并字典，override 优先；返回新字典。"""
    result = copy.deepcopy(base)
    for key, value in (override or {}).items():
        if isinstance(value, dict) and isinstance(result.get(key), dict):
            result[key] = deep_merge(result[key], value)
        else:
            result[key] = copy.deepcopy(value)
    return result


def _clamp(value: float, low: float, high: float) -> float:
    return low if value < low else high if value > high else value


def _number(value: Any, default: float) -> float:
    try:
        result = float(value)
    except (TypeError, ValueError):
        return default
    if not math.isfinite(result):
        return default
    return result


def normalize(config: dict) -> tuple[dict, list[str]]:
    """把配置收敛到安全范围，返回 (新配置, 警告列表)。"""
    data = deep_merge(DEFAULTS, config or {})
    warnings: list[str] = []

    limits = data["limits"]
    original = dict(limits)
    limits["max_forward_m_s"] = _clamp(
        _number(limits.get("max_forward_m_s"), 3.00), 0.0, 3.0)
    limits["max_reverse_m_s"] = _clamp(
        _number(limits.get("max_reverse_m_s"), 3.00), 0.0, 3.00)
    limits["max_yaw_rad_s"] = _clamp(
        _number(limits.get("max_yaw_rad_s"), 3.00), 0.0, 3.0)
    limits["max_accel_m_s2"] = _clamp(
        _number(limits.get("max_accel_m_s2"), 3.00), 0.05, 3.00)
    limits["max_yaw_accel_rad_s2"] = _clamp(
        _number(limits.get("max_yaw_accel_rad_s2"), 3.00), 0.10, 3.00)
    limits["teleop_linear_m_s"] = _clamp(
        _number(limits.get("teleop_linear_m_s"), 1.00), 0.0, limits["max_forward_m_s"])
    limits["teleop_angular_rad_s"] = _clamp(
        _number(limits.get("teleop_angular_rad_s"), 1.00), 0.0, limits["max_yaw_rad_s"])
    if limits != original:
        warnings.append("速度限幅已收敛到安全范围")

    safety = data["safety"]
    safety["command_timeout_s"] = _clamp(
        _number(safety.get("command_timeout_s"), 0.35), 0.10, 2.00)
    safety["state_timeout_s"] = _clamp(
        _number(safety.get("state_timeout_s"), 1.50), 0.15, 5.00)
    safety["ready_basic"] = int(_clamp(_number(safety.get("ready_basic"), 6), 0, 100))
    safety["joystick_threshold"] = _clamp(
        _number(safety.get("joystick_threshold"), 0.03), 0.01, 0.50)
    safety["takeover_hold_s"] = _clamp(
        _number(safety.get("takeover_hold_s"), 0.50), 0.0, 5.00)
    safety["estop_reset_hold_s"] = _clamp(
        _number(safety.get("estop_reset_hold_s"), 1.20), 0.30, 5.00)
    safety["low_battery_percent"] = _clamp(
        _number(safety.get("low_battery_percent"), 20.0), 0.0, 100.0)
    safety["nav_operator_timeout_s"] = _clamp(
        _number(safety.get("nav_operator_timeout_s"), 2.50), 0.30, 10.0)
    safety["require_operator"] = bool(safety.get("require_operator", True))

    posture = data["posture"]
    posture["timeout_s"] = _clamp(_number(posture.get("timeout_s"), 20.0), 2.0, 30.0)
    posture["settle_margin_s"] = _clamp(
        _number(posture.get("settle_margin_s"), 1.0), 0.0, 5.0)

    reconnect = data["link"].setdefault("reconnect", {})
    reconnect["enabled"] = bool(reconnect.get("enabled", True))
    reconnect["min_delay_s"] = _clamp(
        _number(reconnect.get("min_delay_s"), 1.0), 0.2, 30.0)
    reconnect["max_delay_s"] = _clamp(
        _number(reconnect.get("max_delay_s"), 10.0),
        reconnect["min_delay_s"], 120.0)

    nav = data["nav"]
    nav["max_speed_m_s"] = _clamp(
        _number(nav.get("max_speed_m_s"), 1.00), 0.0, limits["max_forward_m_s"])
    nav["max_yaw_rad_s"] = _clamp(
        _number(nav.get("max_yaw_rad_s"), 0.50), 0.0, limits["max_yaw_rad_s"])
    nav["tolerance_m"] = _clamp(_number(nav.get("tolerance_m"), 0.30), 0.05, 1.00)
    nav["yaw_tolerance_deg"] = _clamp(
        _number(nav.get("yaw_tolerance_deg"), 15.0), 2.0, 90.0)
    nav["lookahead_m"] = _clamp(_number(nav.get("lookahead_m"), 0.45), 0.15, 2.00)
    nav["adaptive_lookahead_enabled"] = nav.get("adaptive_lookahead_enabled", False) is True
    nav["adaptive_lookahead_min_m"] = _clamp(
        _number(nav.get("adaptive_lookahead_min_m"), 0.20), 0.15, nav["lookahead_m"])
    nav["adaptive_lookahead_time_s"] = _clamp(
        _number(nav.get("adaptive_lookahead_time_s"), 0.8), 0.0, 2.0)
    nav["collision_horizon_s"] = _clamp(
        _number(nav.get("collision_horizon_s"), 2.0), 0.5, 4.0)
    nav["inflate_m"] = _clamp(_number(nav.get("inflate_m"), 0.45), 0.0, 1.00)
    if nav["inflate_m"] < 0.372:
        # 机身 0.60×0.44 m 的外接半径 sqrt(0.30²+0.22²)=0.372 m；低于它时
        # 只有纵/横轴方向有余量。钳制不改值，只把风险写进告警。
        warnings.append(
            "nav.inflate_m=%.3f 低于 Lite2 机身外接半径 0.372 m，"
            "必须依赖 TEB footprint + 障碍门禁 + 低速验收，"
            "不得视为碰撞保护已覆盖" % nav["inflate_m"])
    nav["enabled"] = bool(nav.get("enabled", True))
    nav["allow_unknown"] = bool(nav.get("allow_unknown", False))
    nav["goal_snap_radius_m"] = _clamp(
        _number(nav.get("goal_snap_radius_m"), 0.0), 0.0, 1.00)
    nav["goal_snap_allow_blocked"] = nav.get("goal_snap_allow_blocked", False) is True
    if "motion_source" in nav:
        sys.stderr.write(
            "[config] nav.motion_source 已废弃并被忽略：TEB 是唯一自主导航后端\n")
    nav.pop("motion_source", None)
    nav["teb_requires_known_free"] = nav.get("teb_requires_known_free", True) is True

    for channel in ("teb_motion",):
        if not isinstance(data.get(channel), dict):
            data[channel] = dict(DEFAULTS[channel])
        motion = data[channel]
        if "enabled" in motion:
            sys.stderr.write(
                "[config] %s.enabled 已废弃并被忽略：TEB 出口随运动任务自动启用\n"
                % channel)
        motion.pop("enabled", None)
        motion["socket_path"] = str(motion.get("socket_path") or "/dev/shm/airace-teb.sock")
        _stale_raw = _number(motion.get("stale_s"), 0.3)
        motion["stale_s"] = _clamp(_stale_raw, 0.1, 2.0)
        if _stale_raw != motion["stale_s"]:
            # 静默钳制曾把部署值 3.0 悄悄改成 2.0（2026-11-23 现场）；钳制保留，
            # 但必须留痕。
            sys.stderr.write(
                "[config] %s.stale_s=%.3f 超出钳制区间 [0.1, 2.0]，"
                "已改为 %.3f\n" % (channel, _stale_raw, motion["stale_s"]))
        motion["fresh_s"] = _clamp(
            _number(motion.get("fresh_s"), 0.2), 0.05, motion["stale_s"])
        motion["silence_reconnect_s"] = _clamp(
            _number(motion.get("silence_reconnect_s"), 0.0), 0.0, 60.0)
        motion["result_actionable_s"] = _clamp(
            _number(motion.get("result_actionable_s"), 0.0), 0.0, 120.0)
        # 目标启动宽限：0 = 自动（PlannerSuggestion 内默认 max(6.0, grace_s)）。
        motion["goal_grace_s"] = _clamp(
            _number(motion.get("goal_grace_s"), 0.0), 0.0, 10.0)
        # 到点完成宽限：0 = 自动（PlannerSuggestion 内默认 min(2.0, max(1.0, 3×stale_s))）。
        motion["result_grace_s"] = _clamp(
            _number(motion.get("result_grace_s"), 0.0), 0.0, 10.0)
        motion["stagnation_s"] = _clamp(
            _number(motion.get("stagnation_s"), 5.0), 0.0, 60.0)
        motion["stagnation_disp_m"] = _clamp(
            _number(motion.get("stagnation_disp_m"), 0.05), 0.0, 1.0)
        motion["stagnation_stop_s"] = _clamp(
            _number(motion.get("stagnation_stop_s"), 15.0), 0.0, 120.0)

    explore = data["explore"]
    if explore.get("exploration_controller") not in ("legacy", "sim_ported"):
        explore["exploration_controller"] = "legacy"
    explore["shared_core_enabled"] = explore.get("shared_core_enabled", False) is True
    explore["start_escape_autonomy"] = bool(explore.get("start_escape_autonomy", False))
    explore["start_inflate_m"] = _clamp(
        _number(explore.get("start_inflate_m"), 0.0), 0.0, 1.0)
    explore["start_exit_m"] = _clamp(
        _number(explore.get("start_exit_m"), 0.0), 0.0, 2.0)
    for key, default, upper in (("risk_weight", 1.0, 20.0), ("goal_hold_s", 2.0, 30.0),
                                ("switch_improvement", 0.25, 10.0)):
        explore[key] = _clamp(_number(explore.get(key), default), 0.0, upper)
    explore["enabled"] = bool(explore.get("enabled", True))
    explore["min_frontier_cells"] = int(_clamp(
        _number(explore.get("min_frontier_cells"), 8), 1, 100))
    explore["min_goal_distance_m"] = _clamp(
        _number(explore.get("min_goal_distance_m"), 0.80), 0.30, 5.0)
    explore["max_goal_distance_m"] = _clamp(
        _number(explore.get("max_goal_distance_m"), 15.0), 0.5, 50.0)
    explore["gain_weight"] = _clamp(
        _number(explore.get("gain_weight"), 0.5), 0.0, 5.0)
    explore["blacklist_radius_m"] = _clamp(
        _number(explore.get("blacklist_radius_m"), 0.30), 0.05, 2.0)
    explore["max_backoff_m"] = _clamp(
        _number(explore.get("max_backoff_m"), 0.50), 0.0, 2.0)
    explore["max_consecutive_failures"] = int(_clamp(
        _number(explore.get("max_consecutive_failures"), 3), 1, 10))
    explore["blacklist_ttl_s"] = _clamp(
        _number(explore.get("blacklist_ttl_s"), 30.0), 5.0, 300.0)
    explore["observation_wait_s"] = _clamp(
        _number(explore.get("observation_wait_s"), 3.0), 0.1, 15.0)
    explore["observation_timeout_s"] = _clamp(
        _number(explore.get("observation_timeout_s"), 15.0),
        explore["observation_wait_s"], 120.0)
    explore["start_clearance_retry_s"] = _clamp(
        _number(explore.get("start_clearance_retry_s"), 1.0), 0.5, 10.0)
    explore["start_clearance_max_attempts"] = int(_clamp(
        _number(explore.get("start_clearance_max_attempts"), 5), 1, 20))
    # 不同 H 早停保护：0=关闭，钳制 0–50 个探索目标。
    explore["finish_region_min_goals"] = int(_clamp(
        _number(explore.get("finish_region_min_goals"), 1), 0, 50))

    first_motion = data["first_motion"]
    first_motion["enabled"] = bool(first_motion.get("enabled", False))
    first_motion["max_forward_m_s"] = _clamp(
        _number(first_motion.get("max_forward_m_s"), 0.10), 0.02, 3.00)
    first_motion["max_yaw_rad_s"] = _clamp(
        _number(first_motion.get("max_yaw_rad_s"), 0.30), 0.05, 3.00)
    first_motion["max_goto_distance_m"] = _clamp(
        _number(first_motion.get("max_goto_distance_m"), 2.0), 0.0, 5.0)
    first_motion["min_battery_percent"] = _clamp(
        _number(first_motion.get("min_battery_percent"), 25.0), 0.0, 100.0)
    first_motion["max_travel_m"] = _clamp(
        _number(first_motion.get("max_travel_m"), 2.5), 0.0, 10.0)
    if first_motion["enabled"]:
        # 只做 min()：任何路径（含界面 set_limits 与持久化回读）都无法把
        # 限幅抬回首动上限之上。
        tightened = []
        for section, key, cap in (
                ("limits", "max_forward_m_s", first_motion["max_forward_m_s"]),
                ("limits", "max_reverse_m_s", first_motion["max_forward_m_s"]),
                ("limits", "max_yaw_rad_s", first_motion["max_yaw_rad_s"]),
                ("limits", "teleop_linear_m_s", first_motion["max_forward_m_s"]),
                ("limits", "teleop_angular_rad_s", first_motion["max_yaw_rad_s"]),
                ("nav", "max_speed_m_s", first_motion["max_forward_m_s"]),
                ("nav", "max_yaw_rad_s", first_motion["max_yaw_rad_s"])):
            if data[section][key] > cap:
                data[section][key] = cap
                tightened.append("%s.%s" % (section, key))
        if tightened:
            warnings.append("首次运动 profile 已收紧速度限幅：" + "、".join(tightened))

    align = data["map"].setdefault("align", {})
    align["x"] = _number(align.get("x"), 0.0)
    align["y"] = _number(align.get("y"), 0.0)
    align["yaw_deg"] = _number(align.get("yaw_deg"), 0.0)

    data["web"]["host"] = str(data["web"].get("host") or "127.0.0.1")
    data["web"]["port"] = int(_clamp(_number(data["web"].get("port"), 8710), 1, 65535))
    data["web"]["token"] = str(data["web"].get("token") or "")
    origins = data["web"].get("allowed_origins") or []
    if isinstance(origins, str):
        origins = [item.strip() for item in origins.split(",") if item.strip()]
    data["web"]["allowed_origins"] = [str(item) for item in origins
                                      if str(item).strip()]
    data["web"]["max_clients"] = int(_clamp(
        _number(data["web"].get("max_clients"), 6), 1, 32))
    data["web"]["max_message_bytes"] = int(_clamp(
        _number(data["web"].get("max_message_bytes"), 65536), 1024, 1024 * 1024))
    data["record"]["hz"] = _clamp(_number(data["record"].get("hz"), 10.0), 1.0, 50.0)
    data["record"]["enabled"] = bool(data["record"].get("enabled", False))
    data["record"]["dir"] = str(data["record"].get("dir") or "host_ui/sessions")

    perception = data["perception"]
    for key, default in (("map_topic", "/projected_map"),
                          ("depth_topic", "/camera/depth/image_rect_raw"),
                          ("lidar_topic", "/rslidar_points"),
                          ("obstacle_topic", "/airace/obstacles")):
        value = perception.get(key)
        perception[key] = str(value).strip() if isinstance(value, str) and value.strip() else default
    for key, default in (("depth_max_age_s", 0.5), ("lidar_max_age_s", 0.36),
                         ("map_correction_max_age_s", 8.0), ("obstacle_max_age_s", 0.5)):
        perception[key] = _clamp(_number(perception.get(key), default), 0.01, 30.0)
    encodings = perception.get("expected_depth_encodings")
    if not isinstance(encodings, list) or not encodings:
        encodings = ["16UC1", "32FC1"]
    perception["expected_depth_encodings"] = [str(item) for item in encodings if str(item).strip()]
    if not perception["expected_depth_encodings"]:
        perception["expected_depth_encodings"] = ["16UC1", "32FC1"]
    frame = perception.get("expected_depth_frame")
    perception["expected_depth_frame"] = str(frame).strip() if isinstance(frame, str) and frame.strip() else None

    kind = str(data["link"].get("kind") or "mock").strip().lower()
    if kind == "vendor":
        kind = "udp"
    elif kind == "ros1":
        kind = "ros"
    data["link"]["kind"] = kind
    if not isinstance(data["link"].get("options"), dict):
        data["link"]["options"] = {}

    competition = data["competition_report"]
    competition["enabled"] = bool(competition.get("enabled", False))
    competition["round_dir"] = str(competition.get("round_dir") or "host_ui/rounds")
    reporter = competition.get("reporter")
    if not isinstance(reporter, dict):
        reporter = dict(DEFAULTS["competition_report"]["reporter"])
    reporter["url"] = str(reporter.get("url") or "").strip()
    reporter["method"] = (str(reporter.get("method") or "POST").strip().upper() or "POST")
    if not isinstance(reporter.get("headers"), dict):
        reporter["headers"] = {}
    if not isinstance(reporter.get("auth"), dict):
        reporter["auth"] = dict(DEFAULTS["competition_report"]["reporter"]["auth"])
    if not isinstance(reporter.get("events"), dict):
        reporter["events"] = {}
    if not isinstance(reporter.get("field_map"), dict):
        reporter["field_map"] = {}
    reporter["timeout_s"] = _clamp(_number(reporter.get("timeout_s"), 3.0), 0.1, 30.0)
    reporter["retries"] = int(_clamp(_number(reporter.get("retries"), 3), 0, 10))
    backoff = reporter.get("retry_backoff_s")
    if not isinstance(backoff, (list, tuple)):
        backoff = [0.5, 2.0]
    reporter["retry_backoff_s"] = [_clamp(_number(value, 0.), 0., 30.) for value in backoff]
    reporter["queue_capacity"] = int(_clamp(_number(reporter.get("queue_capacity"), 64), 1, 1024))
    reporter["block_public_destinations"] = reporter.get("block_public_destinations", True) is not False
    competition["reporter"] = reporter
    return data, warnings


class Config:
    """配置容器，支持点号读写与文件持久化。"""

    def __init__(self, data: dict | None = None, path: Path | None = None) -> None:
        self.path = Path(path) if path else None
        self.warnings: list[str] = []
        self.data, self.warnings = normalize(data or {})

    # ------------------------------------------------------------------ 读写
    def get(self, dotted: str, default: Any = None) -> Any:
        node: Any = self.data
        for part in dotted.split("."):
            if not isinstance(node, dict) or part not in node:
                return default
            node = node[part]
        return node

    def set(self, dotted: str, value: Any) -> None:
        parts = dotted.split(".")
        node = self.data
        for part in parts[:-1]:
            if not isinstance(node.get(part), dict):
                node[part] = {}
            node = node[part]
        node[parts[-1]] = value

    def update(self, patch: dict) -> list[str]:
        """局部更新并重新收敛；返回警告。"""
        self.data, warnings = normalize(deep_merge(self.data, patch))
        self.warnings = warnings
        return warnings

    def replace(self, data: dict) -> list[str]:
        self.data, warnings = normalize(data)
        self.warnings = warnings
        return warnings

    def to_dict(self) -> dict:
        return copy.deepcopy(self.data)

    def public(self) -> dict:
        """可下发给前端的配置（当前无敏感字段，保留接口）。"""
        return self.to_dict()

    # ------------------------------------------------------------------ 持久化
    @classmethod
    def load(cls, path: str | Path | None) -> "Config":
        if not path:
            return cls()
        file_path = Path(path)
        if not file_path.exists():
            return cls(path=file_path)
        raw = json.loads(file_path.read_text(encoding="utf-8"))
        return cls(raw, path=file_path)

    def save(self, path: str | Path | None = None) -> Path:
        target = Path(path) if path else self.path
        if target is None:
            raise ValueError("未指定配置文件路径")
        target.parent.mkdir(parents=True, exist_ok=True)
        with tempfile.NamedTemporaryFile(mode="w", encoding="utf-8", dir=target.parent,
                                         prefix=f".{target.name}.", delete=False) as stream:
            temporary = Path(stream.name)
            try:
                json.dump(self.data, stream, ensure_ascii=False, indent=2)
                stream.close()
                temporary.replace(target)
            finally:
                stream.close()
                temporary.unlink(missing_ok=True)
        self.path = target
        return target
