"""录制协作者：启停、metadata 与 tick 行写入。

Phase 1 Step 5 从 ``HostNode`` 抽出。约束：

* ``recorder`` 对象仍归 HostNode（Onboard 用 ``AsyncRecorder`` 替换它）；
* ``start_recording`` / ``stop_recording`` / ``_record_tick`` /
  ``_record_navigation_tick`` 的方法名与返回契约不变；
* ``TickRecordContext`` **只消费** ``HostNode.tick`` 已算好的
  ``navigation_suggestion``，不回读 ``external_source`` / ``_external_active()``，
  避免与门禁分支出现两份真相；
* ``lite2-navigation-tick-v1`` 的 schema 字段只增不删；
* ``_last_recorded_nav_path_version`` / ``_last_row_time`` 保留为 HostNode
  可读写属性（现有测试直接写）。

协作者不 import ``HostNode``，只使用注入 host 的 ``recorder`` / ``config`` /
``link_kind`` / ``version`` / ``build_identity`` / ``navigation_source_identity`` /
``map_describe`` / ``add_event`` / ``nav`` / ``safety`` / ``posture_state`` /
``exploration_state`` / ``started_at`` / ``_lock`` / ``map`` / ``scan`` /
``scan_stamp`` / ``last_frame_wall`` / ``_execution_summary`` / ``_battery_percent``。
"""

from __future__ import annotations

import time
from dataclasses import dataclass


@dataclass
class TickRecordContext:
    """One control tick's already-computed values for the recorder."""

    now: float
    decision: object
    navigation_suggestion: object = None
    pose: object = None
    frame: object = None
    link_status: dict | None = None
    cycle_timing: dict | None = None
    navigation_requested: bool = False


class RecordingControl:
    """录制启停、metadata 与 tick/navigation 行。"""

    def __init__(self, host) -> None:
        self._host = host
        self.last_nav_path_version = None
        self.last_row_time = 0.0

    # ------------------------------------------------------------------ 生命周期
    def start(self, prefix: str = "session") -> tuple[bool, str]:
        host = self._host
        if host.recorder.active:
            return True, "录制已在进行"
        metadata = {
            "link": host.link_kind,
            "host_ui_version": host.version,
            "host_build_identity": host.build_identity,
            "limits": host.config.get("limits"),
            "safety": host.config.get("safety"),
            "map": host.map_describe(),
            "map_align": host.config.get("map.align"),
            "navigation_config": host.config.get("nav"),
            "navigation_source_identity": host.navigation_source_identity,
            "navigation_units": {"distance": "m", "host_yaw": "deg", "time": "s"},
            "pose_frame_convention": {"odometry": "odom", "localized_pose": "map"},
            "navigation_trace": {
                "file": "navigation.jsonl",
                "schema": "lite2-navigation-tick-v1",
                "sampling": "each host control tick while navigation is active",
                "clock_domains": ["host_wall", "host_monotonic", "robot_ros_time"],
                "imu_capture": "latest available sensor_msgs/Imu samples with source stamps",
            },
        }
        try:
            directory = host.recorder.start(metadata, prefix=prefix)
        except Exception as error:
            host.add_event("error", "record_error", f"录制启动失败：{error}")
            return False, str(error)
        self.last_nav_path_version = None
        host.add_event("info", "record_start", f"开始录制：{directory.name}")
        return True, f"开始录制 {directory}"

    def stop(self) -> tuple[bool, str]:
        host = self._host
        if not host.recorder.active:
            return True, "当前没有录制任务"
        directory = host.recorder.stop()
        self.last_nav_path_version = None
        host.add_event("info", "record_stop", f"录制结束：{directory}")
        return True, f"录制已停止：{directory}"

    # ------------------------------------------------------------------ 导航行
    def record_navigation(self, context: TickRecordContext) -> None:
        """Write low-volume, per-control-cycle diagnostics during navigation."""
        host = self._host
        if not host.recorder.active or not context.navigation_requested:
            return
        now = context.now
        pose = context.pose
        frame = context.frame
        link_status = context.link_status or {}
        nav_snapshot = host.nav.snapshot().as_dict()
        with host._lock:
            grid = host.map
        localization = dict(link_status.get("localization") or {})
        path_version = nav_snapshot.get("planned_at")
        include_path = path_version != self.last_nav_path_version
        if include_path:
            self.last_nav_path_version = path_version
        raw = (frame.raw or {}) if frame is not None else {}
        onboard_execution = dict(link_status.get("execution") or {})
        row = {
            "schema": "lite2-navigation-tick-v1",
            "host_wall_time_s": round(time.time(), 6),
            "host_monotonic_time_s": round(now, 6),
            "elapsed_session_s": round(now - host.started_at, 6),
            "clock_domains": {
                "host_wall": "host wall clock",
                "host_monotonic": "host monotonic clock",
                "localization_source": ("robot_ros_time" if host.link_kind == "ssh_ros"
                                         else "transport_frame_clock"),
                "localization_source_stamp_s": localization.get("odom_stamp_s"),
                "imu_source": "robot_ros_time" if host.link_kind == "ssh_ros" else None,
            },
            "control_timing": dict(context.cycle_timing or {}),
            "pose_map": (None if pose is None else
                         [round(float(pose[0]), 7), round(float(pose[1]), 7),
                          round(float(pose[2]), 9)]),
            "pose_frame_id": grid.name if pose is not None and grid is not None else None,
            "pose_valid": pose is not None,
            "pose_source_stamp_s": (localization.get("odom_stamp_s")
                                    if host.link_kind == "ssh_ros" else
                                    (None if frame is None else frame.stamp)),
            "pose_source_age_s": (localization.get("age_s")
                                  if host.link_kind == "ssh_ros" else
                                  (None if frame is None else max(0.0, now - frame.stamp))),
            "pose_transport_receive_monotonic_s": localization.get("received"),
            "robot_localization": localization,
            "imu_samples": dict(link_status.get("imu_samples") or {}),
            "map_to_odom_age_s": localization.get("transform_age_s"),
            "map_to_odom_source_stamp_s": localization.get("transform_stamp_s"),
            "map_version": (None if grid is None else {
                "session_id": grid.session_id,
                "content_revision": grid.content_revision,
                "map_identity": grid.map_identity,
                "source_stamp": grid.source_stamp,
                "frame_id": grid.name,
            }),
            "path_version": path_version,
            "path_frame_id": grid.name if grid is not None and nav_snapshot.get("path") else None,
            "path": nav_snapshot.get("path") if include_path else None,
            "goal": nav_snapshot.get("goal"),
            "navigation_state": nav_snapshot.get("state"),
            "navigation_progress": nav_snapshot.get("progress"),
            "controller_tracking": dict(nav_snapshot.get("tracking") or {}),
            "navigation_suggestion": (None if context.navigation_suggestion is None else
                                      [float(value) for value in context.navigation_suggestion]),
            "safety_output": [float(context.decision.linear_m_s),
                              float(context.decision.angular_rad_s)],
            "safety_source": context.decision.source,
            "safety_zero_reason": context.decision.zero_reason,
            "safety_estop": host.safety.estop,
            "robot_feedback": (None if frame is None else {
                "source": frame.source,
                "receive_monotonic_s": frame.stamp,
                "basic": frame.basic,
                "rpy_deg": list(frame.rpy_deg),
                "angular_raw": raw.get("angular"),
                "position": list(frame.position),
                "velocity_body": list(frame.velocity_body),
                "velocity_world": list(frame.velocity_world),
                "goal_velocity": list(frame.goal_velocity),
                "motion": frame.motion,
            }),
            "execution_summary": host._execution_summary(link_status),
            "onboard_execution": onboard_execution,
        }
        host.recorder.write_navigation_row(row)

    # ------------------------------------------------------------------ 常规行
    def record_tick(self, context: TickRecordContext) -> None:
        host = self._host
        if not host.recorder.active:
            return
        now = context.now
        frame = context.frame
        pose = context.pose
        hz = float(host.config.get("record.hz", 10.0))
        if now - self.last_row_time < 1.0 / max(hz, 1.0):
            return
        self.last_row_time = now
        with host._lock:
            grid = host.map
            scan = list(host.scan)
            scan_received_monotonic = host.scan_stamp or None
            frame_received_wall = host.last_frame_wall or None
        map_reference = host.recorder.write_map_snapshot(grid)
        nav_snapshot = host.nav.snapshot().as_dict()
        recorded_link = dict(context.link_status or {})
        recorded_link.setdefault("kind", host.link_kind)
        localization = recorded_link.get("localization") or {}
        execution = host._execution_summary(recorded_link)
        if host.link_kind == "ssh_ros":
            pose_timestamp = localization.get("odom_stamp_s")
            pose_timestamp_source = "robot_ros_odom_header"
            pose_age = localization.get("age_s")
        else:
            pose_timestamp = None if frame is None else frame.stamp
            pose_timestamp_source = None if frame is None else frame.source
            pose_age = (None if frame is None else max(0.0, now - frame.stamp))
        row = {
            "t": round(now - host.started_at, 3),
            "ts": round(time.time(), 3),
            "pose": None if pose is None else [round(pose[0], 4), round(pose[1], 4),
                                               round(pose[2], 2)],
            "pose_frame_id": None if pose is None else (grid.name if grid is not None else "map"),
            "pose_valid": pose is not None,
            "pose_timestamp_s": pose_timestamp,
            "pose_timestamp_source": pose_timestamp_source,
            "pose_receive_timestamp_wall_s": (
                time.time() if host.link_kind == "ssh_ros" and pose is not None
                else frame_received_wall),
            "pose_receive_timestamp_monotonic_s": localization.get("received"),
            "pose_frame_age_s": pose_age,
            "imu_samples": dict(recorded_link.get("imu_samples") or {}),
            "pose_odom": (None if frame is None else [round(frame.position[0], 4),
                                                       round(frame.position[1], 4),
                                                       round(frame.yaw_deg, 3)]),
            "velocity_body": None if frame is None
            else [round(v, 4) for v in frame.velocity_body],
            "velocity_world": None if frame is None
            else [round(v, 4) for v in frame.velocity_world],
            "rpy_deg": None if frame is None
            else [round(v, 4) for v in frame.rpy_deg],
            "angular_raw": None if frame is None else (frame.raw or {}).get("angular"),
            "command": [round(context.decision.linear_m_s, 4),
                        round(context.decision.angular_rad_s, 4)],
            "navigation_suggestion": (None if context.navigation_suggestion is None else
                                      [round(value, 6) for value in context.navigation_suggestion]),
            "safety_output": [round(context.decision.linear_m_s, 6),
                              round(context.decision.angular_rad_s, 6)],
            "source": context.decision.source,
            "zero_reason": context.decision.zero_reason,
            "execution_feedback_body": (None if frame is None else
                                        [round(value, 6) for value in frame.velocity_body]),
            "basic": None if frame is None else frame.basic,
            "estop": host.safety.estop,
            "nav": host.nav.state,
            "link": host.link_kind,
            "battery_percent": host._battery_percent(frame),
            "armed": execution["armed"],
            "execution_reason": execution["reason"],
            "posture": host.posture_state.get("state"),
            "exploration": host.exploration_state.get("state"),
            "map_reference": map_reference,
            "map_version": None if grid is None else {
                "session_id": grid.session_id,
                "content_revision": grid.content_revision,
                "map_identity": grid.map_identity,
                "source_stamp": grid.source_stamp,
                "frame_id": grid.name,
            },
            "map_align": host.config.get("map.align"),
            "nav_goal": nav_snapshot.get("goal"),
            "nav_path": nav_snapshot.get("path"),
            "nav_state": nav_snapshot.get("state"),
            "nav_path_frame_id": grid.name if grid is not None and nav_snapshot.get("path") else None,
            "nav_path_version": nav_snapshot.get("planned_at"),
            "nav_tracking": nav_snapshot.get("tracking"),
            "control_timing": dict(context.cycle_timing or {}),
            "robot_localization": dict(recorded_link.get("localization") or {}),
            "onboard_execution": dict(recorded_link.get("execution") or {}),
            "sensor_observation": {
                "frame_id": "odom" if host.link_kind in ("ros1", "mock") else None,
                "timestamp_s": None,
                "timestamp_source": "unavailable_from_transport_callback",
                "receive_monotonic_s": scan_received_monotonic,
                "age_s": (None if scan_received_monotonic is None else
                          round(now - scan_received_monotonic, 4)),
                "valid": bool(scan),
                "points_odom": scan,
            },
        }
        host.recorder.write_row(row)