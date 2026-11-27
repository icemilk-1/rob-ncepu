"""遥测快照协作者：``snapshot`` 与 ``hello`` 的只读聚合。

Phase 1 Step 6 从 ``HostNode`` 抽出。快照契约（与 server / Onboard 约定）：

* ``snapshot(now=None)`` 的签名与返回键集合保持不变；
* 只允许短持 ``_lock``；不新增任何锁，也不在 tick 持 ``_mission_lock`` 时
  获取 ``_posture_lock`` 之外的锁（本协作者只在原位置读 posture）；
* ``OnboardNode.snapshot`` 仍以 ``HostNode.snapshot(self, now)`` 为底再叠加
  onboard/first_motion/external_planner 字段；
* ``runtime.readiness`` 与这些字段的生成位置不动，本协作者只读已算好的值；
* 性能：20 Hz 广播循环同步调用，拷贝保持原有限界（scan/trail 尾部切片）。

协作者不 import ``HostNode``，只使用注入 host 的公开/既有属性。
"""

from __future__ import annotations

import time

from .state import transform_pose
from .transports import KINDS, available_kinds


class Telemetry:
    """Read-only snapshot aggregation."""

    def __init__(self, host) -> None:
        self._host = host

    def snapshot(self, now: float | None = None) -> dict:
        host = self._host
        now = time.monotonic() if now is None else now
        with host._lock:
            frame = host.frame
            scan_count = len(host.scan)
            grid = host.map
            frame_count = host.frame_count
        safety_core = host.safety.snapshot()
        safety_payload = {
            "estop": safety_core["estop"],
            "estop_reason": safety_core["estop_reason"],
            "estop_engages": safety_core["estop_engages"],
            "output": safety_core["output"],
            "teleop": safety_core["teleop"],
            "nav_active": safety_core["nav_active"],
            "counters": safety_core["counters"],
        }
        nav = host.nav.snapshot().as_dict()
        align = host.config.get("map.align") or {}
        pose = None
        frame_payload = None
        map_pose = None
        if frame is not None:
            age = max(0.0, now - frame.stamp)
            frame_payload = {
                "source": frame.source,
                "battery_level_raw": frame.raw.get("battery_level_raw"),
                "age_s": round(age, 3),
                "position": [round(v, 4) for v in frame.position],
                "rpy_deg": [round(v, 3) for v in frame.rpy_deg],
                "velocity_body": [round(v, 4) for v in frame.velocity_body],
                "velocity_world": [round(v, 4) for v in frame.velocity_world],
                "basic": frame.basic,
                "gait": frame.gait,
                "motion": frame.motion,
                "joystick": [round(v, 4) for v in frame.joystick],
                "goal_velocity": [round(v, 4) for v in frame.goal_velocity],
                "mode_ready": frame.mode_ready(int(host.config.get("safety.ready_basic", 6))),
                "takeover": frame.joystick_active(
                    float(host.config.get("safety.joystick_threshold", 0.03))),
                "battery_percent": host._battery_percent(frame),
                "error_state": frame.raw.get("error_state"),
                "is_charging": frame.raw.get("is_charging"),
                "motion_state": frame.raw.get("motion_state"),
                "zero_position_flag": frame.raw.get("zero_position_flag"),
            }
            map_x, map_y, map_yaw = transform_pose(
                frame.position[0], frame.position[1], frame.yaw_deg, align)
            map_pose = {"x": round(map_x, 4), "y": round(map_y, 4),
                        "yaw_deg": round(map_yaw, 3)}
            pose = [round(map_x, 4), round(map_y, 4), round(map_yaw, 3)]
        try:
            link = host.transport.status()
        except Exception:
            link = {"connected": False, "kind": host.link_kind}
        link.setdefault("kind", host.link_kind)
        localized = host.map_pose()
        if localized is not None:
            pose = [round(value, 4) for value in localized]
            map_pose = dict(zip(("x", "y", "yaw_deg"), pose))
        elif host.link_kind == "ssh_ros":
            pose = None
            map_pose = None
        link.setdefault("connected", False)
        link["frames"] = frame_count
        link["last_frame_age_s"] = (
            round(now - frame.stamp, 3) if frame is not None else None)

        execution = host._execution_summary(link)
        battery_percent = host._battery_percent(frame)
        low_battery = (battery_percent is not None and
                       battery_percent <= float(host.config.get(
                           "safety.low_battery_percent", 20.0)))
        state_timeout = float(host.config.get("safety.state_timeout_s", 0.8))
        frame_age = None if frame is None else max(0.0, now - frame.stamp)
        with host._posture_lock:
            posture = dict(host.posture_state)
        if posture.get("since"):
            posture["age_s"] = round(now - posture["since"], 1)
        capabilities = dict(getattr(host.transport, "capabilities", {}) or {})
        link_health = link.get("health") or {}
        link_system = link.get("system") or {}
        link_control = link.get("control") or {}
        link_execution = link.get("execution") or {}
        control_session = (link_control.get("control_session")
                           or link_execution.get("control_session") or {})
        temperature_c = link_health.get("max_c")
        temperature_source = "joint" if temperature_c is not None else None
        if temperature_c is None:
            temperature_c = link_health.get("temperature_c")
            temperature_source = (link_health.get("temperature_source")
                                  or "board") if temperature_c is not None else None
        joint_temperature_c = link_health.get("joint_temperature_c")
        robot_version = host.robot_version or ""
        if not robot_version and link_system:
            robot_version = "@".join(
                str(part) for part in (link_system.get("rosdistro"),
                                       link_system.get("hostname")) if part)
        health = {
            "execution_reason": execution["reason"],
            "armed": execution["armed"],
            "mode_confirmed": execution["mode_confirmed"],
            "depth_age_s": execution["depth_age_s"],
            "bridge_depth_age_s": (link_control.get("bridge_depth_age_s")
                                   if link_control.get("bridge_depth_age_s") is not None
                                   else execution["depth_age_s"]),
            "camera_depth_age_s": (link_control.get("camera_depth_age_s")
                                   if link_control.get("camera_depth_age_s") is not None
                                   else execution["depth_age_s"]),
            "depth_fresh": (link_control.get("depth_fresh")
                            if link_control.get("depth_fresh") is not None
                            else execution.get("depth_fresh")),
            "control_session": control_session,
            "error_state": None if frame is None else frame.raw.get("error_state"),
            "battery_percent": battery_percent,
            "low_battery": low_battery,
            "temperature_c": temperature_c,
            "temperature_source": temperature_source,
            "joint_temperature_c": joint_temperature_c,
            "reconnect_attempts": (link.get("reconnect") or {}).get("attempts", 0),
            "bridge_ok": bool(link.get("connected")) and frame_age is not None
            and frame_age <= state_timeout,
            "versions": {"host_ui": host.version,
                         "robot": robot_version or None},
            "system": link_system,
        }

        mapping = dict(link.get("mapping") or {}, **host._mapping_request,
                       map_saved=host._saved_map)
        if getattr(host, "runtime_location", "host") == "onboard":
            # The onboard service owns mapping; the console only reports it.
            map_health = link.get("map_health") or {}
            map_loaded = host.map is not None
            mapping.update(
                mode="system_managed",
                map_loaded=map_loaded,
                map_age_s=map_health.get("age_s"),
                auto_state=("waiting_for_first_map" if not map_loaded
                            else "updating" if map_health.get("valid") else "stale"),
            )
        return {
            "server_time": round(time.time(), 3),
            "uptime_s": round(now - host.started_at, 1),
            "link": link,
            "mapping": mapping,
            "localization": link.get("localization") or {},
            "map_health": link.get("map_health") or {},
            "frame": frame_payload,
            "pose": pose,
            "map_pose": map_pose,
            "map": {
                "loaded": grid is not None,
                "describe": grid.describe() if grid is not None else None,
                "align": align,
            },
            "safety": safety_payload,
            "battery": {
                "percent": battery_percent,
                "low": low_battery,
                "charging": None if frame is None else frame.raw.get("is_charging"),
            },
            "health": health,
            "execution": execution,
            "posture": posture,
            "exploration": host.exploration_snapshot(),
            "navigation_shadow": host.navigation_shadow,
            "operator": host.operator_snapshot(),
            "capabilities": capabilities,
            "version": host.version,
            "build_identity": host.build_identity,
            "nav": nav,
            "limits": host.config.get("limits"),
            "nav_config": host.config.get("nav"),
            "safety_config": host.config.get("safety"),
            "counters": {
                "frames": frame_count,
                "frame_hz": round(host.frame_rate.hz, 1),
                "control_hz": round(host.control_rate.hz, 1),
                "broadcast_hz": round(host.broadcast_rate.hz, 1),
                "odometer_m": round(host.trail.odometer_m, 2),
                "trail_points": len(host.trail.points),
                "scan_points": scan_count,
                "clients": host.clients,
            },
            "recording": host.recorder.status(),
            "simulation": getattr(host.transport, "kind", "") == "mock",
            "events": host.events.recent(1),
        }

    def hello(self) -> dict:
        """WebSocket 建连时的完整初始化数据。"""
        host = self._host
        return {
            "snapshot": self.snapshot(),
            "map": host.map_payload(),
            "trail": [[round(x, 3), round(y, 3)] for x, y in host.trail.all_points()[-4000:]],
            "events": host.events.recent(120),
            "config": host.config.public(),
            "kinds": list(available_kinds()),
            "kind_labels": dict(KINDS),
            "nav_path": host.plan_preview(),
        }