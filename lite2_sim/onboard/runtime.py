"""Onboard mission adapter using the original Host navigation and SafetyCore."""
from __future__ import annotations

import copy
import json
import math
import os
from collections import deque
from concurrent.futures import ProcessPoolExecutor
from concurrent.futures.process import BrokenProcessPool
import multiprocessing
from pathlib import Path
import subprocess
import threading
import time
import uuid

from host_ui.app.config import Config
from host_ui.app.exploration_control import EXPLORATION_PLAN_PENDING, FrontierRetry, plan_exploration
from host_ui.app.navigation_backend import LocalNavigationBackend
from host_ui.app.node import ControlNode
from host_ui.app.nav import PlanResult
from host_ui.app.map_identity import is_significant_correction
from host_ui.app.paths import data_root, resolve_path
from host_ui.app.types import wrap_deg

from .planner_suggestion import GOAL_FAILURE_STATUSES, PlannerSuggestion
from .teb_backend import TebSuggestionBackend
from .missions import MissionLedger, TERMINAL_STATES
from .target_reporting import (EVENT_TARGET_DETECTED, EVENT_TASK_FINISHED, EVENT_TASK_STARTED,
                               LanEventReporter, RoundEvidenceWriter)
from .transport import OnboardExecutionTransport, ShadowRosTransport, finite_payload
from .readiness import derive as derive_readiness
from .recorder import AsyncRecorder
from .rescue_observation import StationaryObservation
from navigation_core.race_mission import RaceMission
from navigation_core.race_stages import RaceStageManager
from navigation_core.rescue import RescueMission, RescueTargetTracker


#: 停机/拒绝原因码 → 现场可读的中文说明。原因码本身保持不变：账本、API
#: 响应和测试都按代码匹配，说明只用于事件日志、/api/status 与界面提示。
REASON_TEXT = {
    "operator_link_timeout": "操控租约超时（控制台心跳中断）",
    "execution_not_armed": "执行未使能（需先站立再使能）",
    "execution_control_lost": "执行控制租约丢失，已请求停车；请重新使能后继续",
    "first_motion_distance_cap": "目标距离超过首次运动上限",
    "first_motion_battery_low": "电量低于首次运动下限",
    "first_motion_battery_unknown": "电量未知，首次运动按保守策略拒绝",
    "first_motion_distance_exceeded": "累计行驶里程超过首次运动上限",
    "teb_suggestion_stale": "TEB 速度建议过期，已停车",
    "teb_goal_rejected": "TEB/move_base 目标被拒绝，已停车",
    "local_ingress_unavailable": "机载 ROS 数据入口不可用",
    "stale_lidar": "激光雷达数据过期",
    "stale_depth": "深度数据过期",
    "stale_state": "机器人状态反馈过期",
    "stale_execution": "执行反馈过期",
    "stale_correction": "地图校正过期",
    "map_invalid": "实时地图无效或过期",
    "localization_invalid": "定位无效或未与点云对齐",
    "obstacle_input_error": "障碍源输入异常",
    "obstacle_calibration_missing": "障碍源未标定",
    "estop": "急停锁存中",
    "posture_active": "姿态切换进行中",
    "task_paused": "任务已暂停",
    "task_cancelled": "任务已取消",
    "planning_rejected": "规划拒绝启动",
    "finish_region_reached": "已到达探索终点区域",
    "map_clear_pending": "正在清除在线地图，请等待确认",
    "controller_exception": "控制循环异常",
    "task_operation_failed": "任务处理异常",
    "goal_reached": "已到达目标",
    "rescue_observation": "静止观测中",
}

RECOVERABLE_EXPLORATION_INPUTS = {
    "localization_invalid", "map_invalid", "stale_correction",
    "stale_lidar", "stale_depth", "stale_state", "stale_execution",
}

#: 可恢复故障原因码：任务因此暂停后，故障消失即自动续跑（继续同一任务）。
#: 只收"输入/链路/操控端"类故障；急停、人工解除、人工暂停、姿态切换与
#: 规划类失败仍要求人工处置，绝不自动续跑。
AUTO_RESUME_REASONS = frozenset({
    "operator_link_timeout", "execution_control_lost",
    "stale_lidar", "stale_depth", "stale_state", "stale_execution",
    "stale_correction", "localization_invalid", "map_invalid",
    "teb_suggestion_stale",
})
#: 操控端掉线时 ``stop_all`` 传入的是中文说明而非原因码：命中这些标记同样
#: 保留任务，待操控端恢复后自动续跑。人工停车/人工断链不在其中。
AUTO_RESUME_STOP_MARKERS = (
    "客户端断开", "客户端切换", "所有客户端断开", "操控者已离开",
)
AUTO_RESUME_RETRY_S = 2.0
AUTO_RESUME_MAX_ATTEMPTS = 10

#: One realtime diagnostic frame must stay far below the IPC per-frame caps
#: (transport drops >64 KiB, the ROS ingress closes a >128 KiB frame).
#: 2026-11-28 现场：任务历史每 0.2 s 进入 navigation_status，333 条≈128 KB，
#: 把 ingress 的逐帧上限打满后整条 socket 断连，UI 反复 stale_state/map_invalid。
DIAGNOSTIC_BUDGET_BYTES = 48 * 1024
#: Optional detail shed first when a diagnostic exceeds the budget. The full
#: data stays available through the HTTP snapshot and the durable task ledger.
DIAGNOSTIC_SHED_ORDER = ("victim_tracks", "rescue_target_records", "last_reobserve",
                         "stage_observer", "race", "rescue", "last_task_response",
                         "control_samples", "nav", "pose", "map")
PATH_PREVIEW_MAX_POINTS = 1500


def diagnostic_size(payload):
    return len(json.dumps(payload, allow_nan=False, separators=(",", ":")))


def bounded_diagnostic(payload, budget=DIAGNOSTIC_BUDGET_BYTES):
    """Bound one realtime status frame so a long mission cannot break the IPC link.

    Optional fields are shed deterministically until the frame fits, and every
    omission is reported in ``diagnostic_truncated`` so a consumer can tell a
    slim frame from a complete one. The active task and the candidate are
    always kept; as a last resort only the task list content is emptied
    (``task_count``/``active_task_id`` remain).
    """
    if diagnostic_size(payload) <= budget:
        return payload
    slim, dropped = dict(payload), []
    for field in DIAGNOSTIC_SHED_ORDER:
        if diagnostic_size(slim) <= budget:
            break
        if field in slim:
            slim.pop(field)
            dropped.append(field)
    if diagnostic_size(slim) > budget and slim.get("tasks"):
        slim["tasks"] = []
        dropped.append("tasks")
    slim["diagnostic_truncated"] = dropped
    return slim


def bounded_path_points(points, max_points=PATH_PREVIEW_MAX_POINTS):
    """Decimate a plan preview so one path frame stays well below the IPC cap."""
    if len(points) <= max_points:
        return points
    stride = -(-len(points) // max_points)
    kept = points[::stride]
    if kept[-1] != points[-1]:
        kept.append(points[-1])
    return kept


class OnboardNode(ControlNode):
    """Run the shared planner with diagnostic output and optional local bridge execution."""

    runtime_location = "onboard"
    motion_output_enabled = False
    complete_exploration_on_map_closure = False

    def __init__(self, config: Config, ledger_path=None, socket_path=None, *,
                 observation_feedback=None, control_socket=None):
        # Preserve algorithm/limit parameters. The first deployment enforces
        # operator presence and fresh local inputs independently of UI settings.
        safety = {"require_operator": True}
        if control_socket is not None:
            safety["vendor_estop_on_estop"] = True
        config.update({"link": {"kind": "onboard"}, "map": {"demo": False, "file": None},
                       "safety": safety})
        self._mission_lock = threading.RLock()
        self._map_clear_pending = False
        self._planner_pool = None
        self._pending_plan = None
        self._planned_path = None
        self._planning_generation = 0
        self._pending_goto_replan = None
        self._oscillation_retried_task = None
        self._frontier_retry = FrontierRetry()
        self._exploration_probe = None
        self._last_probe_direction = 0
        self._probe_blocked_forward = False
        self._probe_retry_at = 0.0
        self.control_socket = control_socket
        self.motion_output_enabled = control_socket is not None
        self._teb_nav_backend = TebSuggestionBackend()
        self.last_stop = {}
        # First-motion guards: (task_id, odometer_m) baseline captured at each
        # GOTO (re)start, plus the last measurable detail for events/refusals.
        self._first_motion_baseline = None
        self._first_motion_detail = ""
        # TEB 出口诊断：建议过期原因（供 _fault_detail 使用）。
        self.external_source = None
        self._external_stale = False
        self._planner_goal_id = None
        self._teb_completing_goal_id = None
        self._external_detail = ""
        # TEB 诊断：等待首帧事件与停滞链（只读，不参与门禁）。
        self._waiting_reported = None
        self._stagnation_since = None
        self._low_forward_since = None
        self._last_fault = ""
        self._after_turn_goal = None
        self._stagnation_goal_id = None
        self._stagnation_bridge_since = None
        self._stagnation_pose = None
        self._stagnation_moved_m = 0.0
        self._last_stagnation_event = 0.0
        self._operator_fault = {}
        self._operator_lease_warned = False
        # 可恢复故障暂停后的自动续跑意图：{"task_id","kind","reason",
        # "attempts","retry_at"}；由 _halt / _pause_for_sensor_fault 记录，
        # 故障清除且预检通过后由 _tick_auto_resume 续跑同一任务。
        self._auto_resume = None
        # Localization/map inputs can drop for a single sample while the SLAM
        # map is updating. Hold the task through that gap; cancel only if it
        # persists.
        self._transient_fault_reason = None
        self._transient_fault_since = 0.0
        self._exploration_input_fault = ""
        # Automatic re-arm: restore the bridge lease after an unintended loss.
        # A human disarm or e-stop latches it off until a manual arm.
        self._manual_disarm = False
        self._rearm_after = 0.0
        self._rearm_thread = None
        self._finish_region_map = None
        self._finish_region_route = False
        self._finish_region_retry_at = 0.0
        self._finish_marker_hits = 0
        self._finish_marker_last_s = None
        self._finish_marker_reported = False
        # 不同 H 早停保护（P0-c）：探索起点位姿、终点区域布防/门控节流时间。
        self._exploration_start_pose = None
        self._finish_region_arm_report_at = 0.0
        self._finish_marker_gated_at = 0.0
        # 独立赛道任务（RACE）：纯状态机在 navigation_core.race_mission，
        # 运行时只负责把它的 goal 交给既有 set_goal/SafetyCore/执行门禁链。
        self._race_mission = None
        self._race_stationary_polls = 0
        self._race_finish_report = None
        super().__init__(config)
        # Report TEB for real onboard execution. Shadow instances retain the
        # host-compatible identity used by their offline evaluator.
        if self.motion_output_enabled:
            self.navigation_source_identity["controller"] = "teb"
            self.navigation_source_identity["model_sha256"] = None
        self.nav.diagnose_start = True
        self.recorder = AsyncRecorder(self.recorder)
        target = ledger_path or config.get("onboard.ledger_path", "onboard_data/tasks.json")
        self.ledger = MissionLedger(target)
        self.socket_path = socket_path or config.get("onboard.socket_path", "/tmp/airace-p6-ingress.sock")
        self._latency = []
        self._last_diagnostic_s = 0.0
        self.last_task_response = None
        self._stage_ids = config.get("onboard.stage_ids", ["S0"])
        if not isinstance(self._stage_ids, list) or not all(isinstance(value, str) and value for value in self._stage_ids):
            raise ValueError("onboard.stage_ids must contain stage identifiers")
        self.stage_manager = RaceStageManager(self._stage_ids)
        self._stage_task_id = None
        self.stage_observer = self._stage_snapshot()
        self.rescue_mission = RescueMission()
        self._target_tracker_options = {
            field: config.get("onboard.vision." + field, default)
            for field, default in dict(min_frames=3, min_confidence=.5, merge_radius_m=.16,
                candidate_timeout_s=1., target_lost_s=2.).items()
        }
        self.victim_tracker = RescueTargetTracker(**self._target_tracker_options)
        self.last_reobserve = None
        self._observation_feedback = observation_feedback
        self._active_observation = None
        self._observation_attempts = 0
        self._observation_limit = max(0, int(config.get("onboard.observation_limit", 2)))
        self._pending_detections = deque(maxlen=8)
        self._vision_generation = 0
        self._vision_clock_anchor = None
        self._rescue_lock = threading.RLock()
        self._detection_ready = threading.Condition(self._rescue_lock)
        self._vision_idle = threading.Event()
        self._vision_idle.set()
        self._vision_stopping = False
        self._vision_dropped = 0
        self._vision_errors = 0
        self._vision_thread = threading.Thread(target=self._vision_worker,
            name="onboard-rescue-targets", daemon=True)
        self._vision_thread.start()
        competition = self.config.get("competition_report") or {}
        round_dir = resolve_path(competition.get("round_dir"), data_root())
        self.competition_evidence = RoundEvidenceWriter(
            round_dir if round_dir is not None else Path("host_ui") / "rounds",
            enabled=bool(competition.get("enabled", False)))
        reporter_settings = dict(competition.get("reporter") or {})
        reporter_settings["enabled"] = bool(competition.get("enabled", False))
        self.competition_reporter = LanEventReporter(
            reporter_settings,
            on_failure_path=lambda: self.competition_evidence.directory,
            event_sink=self.add_event)

    def _stage_snapshot(self):
        manager = self.stage_manager
        return dict(source="navigation_core.race_stages.RaceStageManager", stage_id=manager.stage_id,
            state=manager.state, attempts=manager.attempts, path_version=manager.path_version,
            observer_only=True, motion_gate_validated=False, stage_passed=False,
            completion_evidence="pending_field_evaluator")

    def _update_stage_observer(self, now, task):
        if task is None or task["state"] != "running":
            return
        if self._stage_task_id != task["task_id"]:
            self.stage_manager = RaceStageManager(self._stage_ids)
            self._stage_task_id = task["task_id"]
        # A route endpoint cannot establish stage clearance, support or rescue
        # completion. Keep those explicit evaluator inputs unapproved in shadow.
        self.stage_manager.update(now, inputs_valid=False,
            path_version=self.nav.snapshot().planned_at, path_safe=False, stage_passed=False)
        self.stage_observer = self._stage_snapshot()

    def connect(self, kind=None, options=None):
        if kind not in (None, "onboard"):
            return False, "机载服务只接受本机 ROS 数据入口"
        with self._connection_lock:
            if isinstance(self.transport, ShadowRosTransport):
                return True, "机载数据入口已启动"
            settings = dict(self.config.get("onboard") or {})
            perception = self.config.get("perception") or {}
            settings.update(socket_path=self.socket_path, limits=self.config.get("limits"),
                            require_obstacle_guard=
                                os.environ.get("LITE2_REQUIRE_OBSTACLE_GUARD", "1") != "0")
            settings.update(
                depth_max_age_s=float(perception.get("depth_max_age_s", .5)),
                lidar_max_age_s=float(perception.get("lidar_max_age_s", .36)),
                map_correction_max_age_s=float(perception.get("map_correction_max_age_s", 8.0)),
                obstacle_max_age_s=float(perception.get("obstacle_max_age_s", .5)),
                depth_topic=perception.get("depth_topic"),
                lidar_topic=perception.get("lidar_topic"),
                obstacle_topic=perception.get("obstacle_topic"))
            if self.motion_output_enabled:
                transport = OnboardExecutionTransport(settings, self._callbacks, self.control_socket)
                transport.authorization = (
                    lambda: self._can_execute_navigation() or self._teleop_authorized())
                transport.reverse_authorization = (
                    lambda: self._reverse_authorized())
                self._setup_external_source()
            else:
                transport = ShadowRosTransport(settings, self._callbacks)
                transport.task_callback = self._handle_ros_task
                transport.heartbeat_callback = self.note_operator_activity
            transport.candidate_context = self._candidate_context
            transport.start()
            self.transport = transport
            self.link_kind = "onboard"
            self.link_started_at = time.monotonic()
        return True, "机载 ROS 数据入口已启动"

    def _handle_ros_task(self, payload):
        self.note_operator_activity()
        try:
            self.last_task_response = self.submit_task(payload)
        except Exception as error:
            self.last_task_response = {"ok": False, "message": str(error), "state": "rejected"}

    def _config_lock(self):
        return self._mission_lock

    def active_task_id(self) -> str | None:
        current = self.ledger.task()
        return current.get("task_id") if current else None

    def _navigation_backend(self):
        if self.motion_output_enabled:
            backend = getattr(self, "_teb_nav_backend", None)
            if backend is None:
                backend = TebSuggestionBackend()
                self._teb_nav_backend = backend
            return backend
        # Offline shadow evaluation has no ROS move_base process and does not
        # send motion commands. Keep its evaluator separate from execute mode.
        backend = getattr(self, "_local_nav_backend", None)
        if backend is None:
            backend = LocalNavigationBackend()
            self._local_nav_backend = backend
        return backend

    def _update_navigation(self, now, pose, grid, speed_feedback):
        if self.motion_output_enabled:
            return None
        return super()._update_navigation(now, pose, grid, speed_feedback)

    def _note_teb_waiting(self, suggestion):
        """Report (once per goal) that TEB accepted a goal but sent no frame."""
        goal_id = self._planner_goal_id
        if suggestion is None:
            self._waiting_reported = None
            return
        if goal_id is None or self._waiting_reported == goal_id:
            return
        age = float(suggestion.get("age_s") or 0.0)
        if age < 3.0:
            return
        self._waiting_reported = goal_id
        source = getattr(self, "external_source", None)
        if suggestion.get("result_waiting"):
            # 到点终态已到、动作 result 未到：这是完成宽限，不是"无建议"。
            status = source.status() if source is not None else {}
            self.add_event(
                "info", "teb_result_grace",
                "TEB 到点停发速度建议，完成宽限内等待动作结果（已 %.1f s）" % age,
                goal_id=goal_id, age_s=round(age, 3),
                result_grace_remaining_s=status.get("result_grace_remaining_s"),
                adapter=status.get("last_status"))
            return
        self.add_event(
            "warn", "teb_goal_waiting",
            "TEB 已接收目标但 %.1f s 未发布速度建议（仍在目标启动宽限内）" % age,
            goal_id=goal_id, age_s=round(age, 3),
            adapter=(source.status().get("last_status") if source is not None else None))

    def _note_teb_completing(self, goal_id, state=None, cmd_frames=None,
                             cmd_vel_age_s=None):
        """Record (once per goal) that TEB reached a stop-settle completion wait."""
        if goal_id is None or self._teb_completing_goal_id == goal_id:
            return
        self._teb_completing_goal_id = goal_id
        self.add_event(
            "info", "teb_stop_settle",
            "TEB 速度建议暂时中断，已回零等待新建议或动作结果",
            goal_id=goal_id, state=state, cmd_frames=cmd_frames,
            cmd_vel_age_s=(None if cmd_vel_age_s is None
                           else round(float(cmd_vel_age_s), 3)))

    def _external_active(self):
        if self.external_source is None or not self.motion_output_enabled:
            return False
        task = self.ledger.task()
        return bool(task and task["state"] == "running"
                    and task["kind"] in ("GOTO", "START", "RACE"))

    def _setup_external_source(self):
        source_name = "teb"
        label = "TEB"
        options = self.config.get("teb_motion") or {}
        path = (os.environ.get("AIRACE_TEB_EXPORT_SOCK")
                or options.get("socket_path") or "/dev/shm/airace-teb.sock")
        stale = float(options.get("stale_s", 0.3))
        fresh = float(options.get("fresh_s", 0.2))
        if fresh > stale:
            self.add_event("warn", "%s_motion_fresh_gt_stale" % source_name,
                           "%s_motion.fresh_s > stale_s，fresh 已按 stale 钳制"
                           % source_name)
        silence_cfg = float(options.get("silence_reconnect_s", 0) or 0)
        if 0 < silence_cfg < max(1.0, stale * 10.0):
            self.add_event("warn", "%s_motion_silence_too_short" % source_name,
                           "%s_motion.silence_reconnect_s=%.2f 过短：%s 旋转/重规划间隙可能"
                           "导致反复断连与 seq 复位（建议 ≥%.2f）"
                           % (source_name, silence_cfg, label, max(1.0, stale * 10.0)))
        actionable_cfg = float(options.get("result_actionable_s", 0) or 0)
        if 0 < actionable_cfg < 1.5:
            self.add_event("warn", "%s_motion_result_actionable_too_short" % source_name,
                           "%s_motion.result_actionable_s=%.2f 低于瞬态故障抑制窗口(1.0 s)"
                           "＋余量，故障期内到达的拒绝可能被过期丢弃（建议 0=自动 或 ≥1.5）"
                           % (source_name, actionable_cfg))
        reverse = float(self.config.get("limits.max_reverse_m_s", 1.0))
        if reverse <= 0:
            self.add_event("warn", "%s_motion_reverse_nonpositive" % source_name,
                           "limits.max_reverse_m_s <= 0：导航反向建议将被全部拒绝")
        source = PlannerSuggestion(
            path,
            max_linear_m_s=float(self.config.get("limits.max_forward_m_s", 1.0)),
            max_reverse_m_s=reverse,
            max_angular_rad_s=float(self.config.get("limits.max_yaw_rad_s", 1.0)),
            require_goal_id=True,
            require_source_stamp=True,
            stale_s=stale,
            fresh_s=fresh,
            silence_reconnect_s=silence_cfg or None,
            goal_grace_s=(float(options.get("goal_grace_s", 0) or 0) or None),
            # 到点完成宽限（0=自动 min(2, max(1, 3×stale))）：终态 status 已到、
            # 动作 result 未到时回零等待，不判 stale。goal_grace_s 语义不变。
            result_grace_s=float(options.get("result_grace_s", 0) or 0))
        source.connect(timeout=0.3)  # 失败不致命：ControlNode.tick 每拍 ensure_connected（1 s 节流）负责重连
        self.external_source = source
        self._motion_source_name = source_name
        self.add_event("info", "%s_motion_source" % source_name,
                       "%s 速度出口已启用（建议来源，SafetyCore/桥门禁不变）" % label,
                       socket_path=path)

    def _map_clear_stationary(self):
        """Check fresh planar feedback after disarm for the 2D map reset."""
        deadline = time.monotonic() + .8
        first = previous = None
        samples = 0
        prone_positions = []
        while time.monotonic() < deadline:
            execution = self._link_status().get("execution") or {}
            now = time.monotonic()
            if now >= deadline:
                break
            state = execution.get("state") or {}
            control = execution.get("control") or {}
            stamps = state.get("received"), state.get("command_received")
            body = state.get("velocity_body") or []
            angular = state.get("angular") or []
            target = state.get("goal_velocity") or []
            position = (state.get("position") or [])[:2]
            prone = (state.get("basic") == 1 and len(position) == 2
                     and all(isinstance(v, (float, int)) and math.isfinite(v)
                             for v in position))
            # Prone SDK feedback can report residual velocity at a fixed position.
            planar_limit = .05 if prone else .02
            valid = (control.get("armed") is False
                     and len(body) == len(angular) == len(target) == 3
                     and all(isinstance(v, (float, int)) and math.isfinite(v)
                             and 0 <= now - v <= .3 for v in stamps)
                     and all(isinstance(v, (float, int)) for v in body[:2])
                     and (math.hypot(*body[:2]) <= planar_limit if prone
                          else all(abs(v) <= planar_limit for v in body[:2]))
                     and isinstance(angular[2], (float, int)) and abs(angular[2]) <= .02
                     and all(isinstance(v, (float, int)) and abs(v) <= .005 for v in target))
            if not valid:
                first = previous = None
                samples = 0
                prone_positions.clear()
            elif previous is None or all(a > b for a, b in zip(stamps, previous)):
                if previous is not None and prone != bool(prone_positions):
                    first = None
                    samples = 0
                    prone_positions.clear()
                if prone and any(math.dist(position, old) > .004 for old in prone_positions):
                    first = None
                    samples = 0
                    prone_positions.clear()
                if prone:
                    prone_positions.append(position)
                first = max(stamps) if first is None else first
                previous = stamps
                samples += 1
                if samples >= 3 and min(stamps) - first >= .2:
                    return True
            time.sleep(.025)
        return False

    def _map_clear_block_reason(self):
        if not self.motion_output_enabled:
            return "当前为观察模式"
        if self._map_clear_pending:
            return self._fault_message("map_clear_pending")
        task = self.ledger.task()
        if task and task["state"] in ("accepted", "running", "paused"):
            return "请先取消当前导航或探索任务"
        if self.safety.posture_active:
            return "请等待姿态切换完成"
        if self.transport.owns_control():
            return "请先解除使能"
        return ""

    def clear_live_map(self):
        with self._mission_lock:
            reason = self._map_clear_block_reason()
            if reason:
                return False, reason
            if not self._map_clear_stationary():
                return False, "未收到连续的静止反馈，或底盘仍在移动，暂不能清图"
            self._map_clear_pending = True
        try:
            subprocess.run(
                ["/bin/bash", "-c",
                 "source /opt/ros/melodic/setup.bash && "
                 "exec rosservice call /octomap_server/reset"],
                check=True, timeout=20, capture_output=True)
            self._mapping_control().clear_live(time.monotonic())
            self.add_event("info", "live_map_cleared", "已清除在线 OctoMap")
            return True, "在线地图已清除，等待新地图"
        except (OSError, subprocess.SubprocessError) as error:
            stderr = getattr(error, "stderr", None)
            detail = stderr.decode(errors="replace").strip() if stderr else str(error)
            self.add_event("error", "live_map_clear_failed", "在线地图清除失败",
                           service="/octomap_server/reset", error=detail)
            if isinstance(error, subprocess.TimeoutExpired):
                return False, "等待 OctoMap 清图回执超时（20 秒）"
            return False, "未收到在线地图清除确认，请检查 OctoMap 服务"
        finally:
            with self._mission_lock:
                self._map_clear_pending = False

    def _candidate_context(self):
        task = self.ledger.task()
        return dict(task_id=None if task is None else task["task_id"],
                    task_state=None if task is None else task["state"],
                    safety_core_zero_reason=self.safety.last_decision.zero_reason,
                    raw_navigation_suggestion=self.nav.snapshot().tracking.get("controller_command"))

    def map_pose(self, link_status=None):
        status = self._link_status() if link_status is None else link_status
        localization = status.get("localization") or {}
        if not status.get("connected") or localization.get("valid") is not True:
            return None
        with self._lock:
            grid = self.map
        if grid is None or str(localization.get("frame", "")).lstrip("/") != grid.name.lstrip("/"):
            return None
        try:
            values = tuple(float(localization[key]) for key in ("x", "y", "yaw_deg"))
        except (KeyError, TypeError, ValueError):
            return None
        return values if all(math.isfinite(value) for value in values) else None

    def _navigation_map_ready(self, status=None):
        status = self._link_status() if status is None else status
        return self.map is not None and bool((status.get("map_health") or {}).get("valid"))

    def _first_motion_profile(self):
        """Active first-motion profile, or None when the phase is not enabled."""
        profile = self.config.get("first_motion") or {}
        if not isinstance(profile, dict) or not profile.get("enabled"):
            return None
        return profile

    def _battery_now(self):
        with self._lock:
            frame = self.frame
        return ControlNode._battery_percent(frame)

    def _first_motion_admission_fault(self, request):
        """额外准入上限：首动阶段的 GOTO 直线距离与电量下限。

        只增加拒绝，不放宽任何既有条件。定位不可用时不做距离判断——
        既有的 set_goal 路径会以自己的原因拒绝。START 探索沿用其前沿
        距离包络（explore.max_goal_distance_m），不受 GOTO 距离上限约束。
        细节写入 ``_first_motion_detail``，由 :meth:`_rejection` 带出。
        """
        profile = self._first_motion_profile()
        if profile is None:
            return ""
        if request.get("command") == "GOTO":
            try:
                goal_x, goal_y = float(request["x"]), float(request["y"])
            except (KeyError, TypeError, ValueError):
                goal_x = goal_y = None
            pose = self.map_pose() if goal_x is not None else None
            cap = float(profile.get("max_goto_distance_m", 0.) or 0.)
            if pose is not None and cap > 0:
                distance = math.hypot(goal_x - pose[0], goal_y - pose[1])
                if distance > cap:
                    self._first_motion_detail = (
                        "目标直线距离 %.2f m 超过首次运动上限 %.2f m" % (distance, cap))
                    return "first_motion_distance_cap"
        floor = float(profile.get("min_battery_percent", 0.) or 0.)
        if floor > 0:
            battery = self._battery_now()
            if battery is None:
                self._first_motion_detail = (
                    "首次运动电量下限 %.0f%%，当前电量未知（fail-closed）" % floor)
                return "first_motion_battery_unknown"
            if battery < floor:
                self._first_motion_detail = (
                    "当前电量 %.0f%% 低于首次运动下限 %.0f%%" % (battery, floor))
                return "first_motion_battery_low"
        return ""

    def _first_motion_runtime_fault(self, now):
        """行进中的首动守卫；命中后由既有 tick 停车路径处理（零速+暂停）。"""
        profile = self._first_motion_profile()
        if profile is None or not self.motion_output_enabled:
            return ""
        task = self.ledger.task()
        if not task or task["state"] != "running" or task["kind"] not in ("GOTO", "START"):
            return ""
        floor = float(profile.get("min_battery_percent", 0.) or 0.)
        if floor > 0:
            battery = self._battery_now()
            if battery is not None and battery < floor:
                self._first_motion_detail = (
                    "行进中电量 %.0f%% 低于下限 %.0f%%，停车并保持使能" % (battery, floor))
                return "first_motion_battery_low"
        budget = float(profile.get("max_travel_m", 0.) or 0.)
        if budget > 0 and self._first_motion_baseline is not None:
            task_id, baseline = self._first_motion_baseline
            if task_id == task["task_id"]:
                travelled = self.trail.odometer_m - baseline
                if travelled > budget:
                    self._first_motion_detail = (
                        "累计行驶 %.2f m 超过首次运动上限 %.2f m，停车并暂停任务"
                        % (travelled, budget))
                    return "first_motion_distance_exceeded"
        return ""

    def _fault(self, now, status=None):
        if self._operator_stale(now):
            self._operator_fault = dict(
                operator_id=self.operator_id,
                lease_age_s=(round(now - self.last_operator_activity, 3)
                             if self.last_operator_activity > 0 else None),
                checked_monotonic_s=now,
                last_activity_monotonic_s=self.last_operator_activity,
                motion_output_enabled=self.motion_output_enabled)
            return "operator_link_timeout"
        if not isinstance(self.transport, ShadowRosTransport):
            return "local_ingress_unavailable"
        fault = self.transport.input_fault(status, include_motion_guard=False)
        if fault:
            return fault
        if getattr(self, "_external_stale", False) and self.motion_output_enabled:
            task = self.ledger.task()
            if task and task["state"] == "running" and task["kind"] in ("GOTO", "START", "RACE"):
                source = getattr(self, "external_source", None)
                source_name = getattr(self, "_motion_source_name", None) or "teb"
                label = "TEB"
                default_fresh = float(self.config.get("%s_motion.fresh_s" % source_name, 0.2))
                default_stale = float(self.config.get("%s_motion.stale_s" % source_name, 0.3))
                fresh = float(getattr(source, "fresh_s", default_fresh))
                stale = float(getattr(source, "stale_s", default_stale))
                self._external_detail = (
                    "%s 速度建议超过 fresh %.2f s（stale %.2f s）未更新，停车并暂停任务"
                    % (label, fresh, stale))
                status = source.status() if source is not None else {}
                adapter = status.get("last_status") or {}
                if adapter:
                    self._external_detail += (
                        "；适配器 state=%s cmd_frames=%s age=%.1fs"
                        % (adapter.get("state"), adapter.get("cmd_frames"),
                           float(adapter.get("age_s") or 0.0)))
                self._external_detail += (
                    "；cmd_vel_age_s=%s result_grace_remaining_s=%s"
                    % (adapter.get("cmd_vel_age_s"),
                       status.get("result_grace_remaining_s")))
                return "%s_suggestion_stale" % source_name
        return self._first_motion_runtime_fault(now)

    def _graph_health_tick(self, link_status, now):
        """建图输入活动的慢诊断（只记录事件，绝不参与定位/运动门禁）。

        现场实测 read_until 约 21.7 Hz 连续发布（静止亦然）；阈值只把年龄映射成
        active/idle/stale。以 10 s 级 warn 提示建图侧可能停摆，恢复时记 info。
        """
        localization = (link_status or {}).get("localization") or {}
        health = localization.get("graph_health")
        if health not in ("active", "idle", "stale"):
            return
        previous = getattr(self, "_graph_health_state", None)
        self._graph_health_state = health
        if health == "stale" and previous != "stale":
            self.add_event(
                "warn", "graph_activity_stale",
                "建图输入活动超过慢诊断阈值未更新（只记录，不影响定位/运动门禁）",
                graph_activity_age_s=localization.get("graph_activity_age_s"),
                graph_activity_max_age_s=localization.get("graph_activity_max_age_s"))
        elif health == "active" and previous in ("idle", "stale"):
            self.add_event("info", "graph_activity_recovered", "建图输入活动已恢复")

    def _map_correction_health_tick(self, link_status):
        """地图校正“当前年龄”慢告警（用户 2026-11-22 选 A：只告警，不判 invalid）。

        静止时 `/hdl_graph_slam/odom2pub` 可能长时间不更新，因此当前年龄只作
        运维信号；是否升级为运动门禁等 d9 实测“运动时校正间隔”后再定。
        """
        localization = (link_status or {}).get("localization") or {}
        fresh = localization.get("map_correction_currently_fresh")
        if fresh is None:
            return
        previous = getattr(self, "_map_correction_fresh_state", None)
        self._map_correction_fresh_state = bool(fresh)
        if fresh is False and previous is not False:
            self.add_event(
                "warn", "map_correction_stale",
                "地图校正样本已超过当前新鲜窗口（只告警，不影响定位/运动门禁）",
                map_correction_age_s=localization.get("map_correction_age_s"),
                map_correction_current_max_age_s=localization.get(
                    "map_correction_current_max_age_s"))
        elif fresh is True and previous is False:
            self.add_event("info", "map_correction_fresh", "地图校正样本恢复在当前窗口内")

    def _race_tick(self, now, link_status):
        """把赛道状态机的决策接到既有导航/安全链（不新增运动出口）。"""
        mission = getattr(self, "_race_mission", None)
        task = self.ledger.task()
        if mission is None or task is None or task["kind"] != "RACE":
            return
        if task["state"] != "running":
            # paused/accepted/terminal：不 tick、不选目标、不发 goal。
            # 恢复只能经 RESUME（mission.resume），不允许地图/定位有效就自动续跑。
            return
        pose = self.map_pose()
        with self._lock:
            grid = self.map
        localization = (link_status or {}).get("localization") or {}
        frame = self.frame
        speed = None
        frame_age = None
        if frame is not None:
            frame_age = now - float(getattr(frame, "stamp", 0.0))
            try:
                speed = abs(float(frame.velocity_body[0]))
            except (TypeError, ValueError, IndexError):
                speed = None
        if (frame_age is not None and 0.0 <= frame_age <= 1.5
                and speed is not None and speed < 0.02):
            self._race_stationary_polls = min(self._race_stationary_polls + 1, 10)
        else:
            self._race_stationary_polls = 0
        map_valid = self._navigation_map_ready(link_status)
        decision = mission.tick(
            now=now, grid=grid, pose=pose,
            localization_valid=localization.get("valid") is True,
            map_valid=map_valid, nav_state=self.nav.state,
            stationary=self._race_stationary_polls >= 3, estop=self.safety.estop)
        warn_codes = {"race_paused", "race_cancelled", "race_failed", "race_goal_blocked",
                      "race_goal_timeout", "race_waiting", "race_finish_retry",
                      "race_goal_rejected"}
        for event in decision.get("events") or []:
            code = str(event.get("code") or "")
            detail = {key: value for key, value in event.items()
                      if key not in ("code", "message")}
            self.add_event("warn" if code in warn_codes else "info", code,
                           str(event.get("message") or ""), **detail)
        if decision.get("stop") and self.nav.state in ("following", "aligning"):
            self.nav.cancel(decision.get("reason") or "race_stop")
            self.safety.clear_nav()
        goal = decision.get("goal")
        if (goal and self.nav.state not in ("following", "aligning")
                and grid is not None and pose is not None and map_valid):
            ok, message = ControlNode.set_goal(self, float(goal[0]), float(goal[1]), None)
            if not ok:
                # 公开入口：计数、清 goal、发 race_goal_rejected，达到上限置 failed；
                # 事件由下一次 tick 的 decision.events 转发，不在此重复写。
                mission.note_goal_rejected(str(message), now)
        report = decision.get("finish_report")
        if report and report != getattr(self, "_race_finish_report", None):
            self._race_finish_report = dict(report)
            self.add_event("info", "race_finish_report",
                           "赛道结束回执已生成，保持停车等待确认", report=dict(report))
        status = decision.get("status")
        if status in ("completed", "failed") and task["state"] in ("accepted", "running", "paused"):
            if status == "completed":
                self._halt("race_finished", "succeeded")
                self.add_event("info", "race_finished", "赛道任务完成")
            else:
                self._halt("race_failed", "failed")
                self.add_event("warn", "race_failed",
                               "赛道任务失败：" + str(decision.get("reason")))

    def _external_result_notes(self):
        """把外部规划器非门禁终态转成 info 事件（只记录，不触发任何门禁）。"""
        source = getattr(self, "external_source", None)
        if source is None or not self.motion_output_enabled:
            return
        source_name = getattr(self, "_motion_source_name", None) or "teb"
        label = "TEB"
        prefix = "%s_" % source_name
        for note in source.take_notes():
            source_kind = note.get("source", "result")
            if source_kind == "transport":
                self.add_event("warn", prefix + "transport_event",
                               "%s 出口传输事件：%s（age=%s s，阈值=%s s；随后重连）"
                               % (label, note.get("status"), note.get("age_s"),
                                  note.get("threshold_s")),
                               status=note.get("status"),
                               age_s=note.get("age_s"),
                               threshold_s=note.get("threshold_s"))
            elif note.get("status") == "result_expired":
                self.add_event("warn", prefix + "result_expired",
                               "%s 动作结果超出可行动窗口：age=%s s，阈值=%s s"
                               "（只记录，不暂停）"
                               % (label, note.get("age_s"), note.get("threshold_s")),
                               age_s=note.get("age_s"),
                               threshold_s=note.get("threshold_s"))
            else:
                self.add_event("info", prefix + "result_status",
                               "%s 动作状态：%s（仅记录，不触发门禁）"
                               % (label, note.get("status")), status=note.get("status"))

    def _external_result_fault(self):
        """主 tick 专用：消费一次外部规划器动作结果，拒绝/不可用即故障。

        破坏性读取只允许出现在这里；_fault() 会被守卫式调用（观察前置条件），
        不能在那种路径上把结果抽干（否则门禁被诊断路径吃掉）。

        时效由适配器按 `<source>_motion.result_actionable_s`（0=自动
        `max(3×stale_s, 2.0)`，显式大于瞬态故障抑制窗口）判定；过期结果只记
        `<source>_result_expired` 诊断。仅当前任务是 running/GOTO 才据此停车，
        避免旧目标的拒绝误伤新任务。
        """
        source = getattr(self, "external_source", None)
        if source is None or not self.motion_output_enabled:
            return ""
        source_name = getattr(self, "_motion_source_name", None) or "teb"
        label = "TEB"
        stale_effective = float(getattr(
            source, "stale_s", self.config.get("%s_motion.stale_s" % source_name, 0.3)))
        # 可行动窗口与瞬态故障抑制窗口（1.0 s）显式解耦：故障窗口内产生的
        # 拒绝必须在窗口清除后仍可被行动一次，默认取 max(3×stale, 2.0)。
        actionable = float(self.config.get("%s_motion.result_actionable_s" % source_name, 0) or 0)
        if actionable <= 0:
            actionable = max(stale_effective * 3.0, 2.0)
        result = source.take_actionable_result(actionable)
        if not result:
            return ""
        # 防御性复核：适配器/客户端已按 goal_id 过滤，但旧目标的迟到结果
        # 绝不能据此取消或暂停新目标。
        result_goal_id = result.get("goal_id")
        if (result_goal_id is not None and self._planner_goal_id is not None
                and result_goal_id != self._planner_goal_id):
            self.add_event("info", "teb_result_late",
                           "忽略旧目标结果，不作用于当前目标",
                           result_goal_id=result_goal_id,
                           active_goal_id=self._planner_goal_id,
                           status=result.get("status"))
            return ""
        task = self.ledger.task()
        if not task or task["state"] != "running" or task["kind"] not in ("GOTO", "START", "RACE"):
            return ""
        if result.get("status") == "STATUS_SUCCEEDED":
            pending = self._after_turn_goal
            if pending is not None:
                if result_goal_id != pending[0]:
                    return ""
                self._after_turn_goal = None
                self.safety.clear_nav()
                next_id = uuid.uuid4().hex
                if not source.send_goal(*pending[1], goal_id=next_id):
                    self._external_detail = "调头后原目标下发失败"
                    return "%s_goal_rejected" % source_name
                self._planner_goal_id = next_id
                self._teb_completing_goal_id = None
                return ""
            self._cancel_external_goal()
            self.safety.clear_nav()
            self.nav.finish("arrived", "TEB 已到达目标")
            return ""
        oscillating = (result.get("status") == "STATUS_ABORTED" and
                       "oscillating" in (result.get("detail") or "").lower())
        if (oscillating and task["kind"] == "GOTO" and result_goal_id
                and result_goal_id == self._planner_goal_id
                and self._oscillation_retried_task != task["task_id"]):
            self._queue_goto_retry(task, time.monotonic(), "振荡停车，等待重新规划")
            self.add_event("warn", "teb_oscillation_retry",
                           "move_base 报告振荡，停车一秒后从当前位置重规划一次",
                           goal_id=result_goal_id)
            return ""
        if (result.get("status") == "STATUS_ABORTED"
                and result.get("detail", "").startswith("Failed to find a valid plan.")):
            self.add_event("warn", "teb_global_plan_failed", "move_base 全局规划失败",
                           goal_id=result_goal_id, detail=result["detail"])
        if task["kind"] == "START" and result.get("status") in GOAL_FAILURE_STATUSES:
            self._cancel_external_goal()
            self.safety.clear_nav()
            self.nav.finish("blocked", "TEB 路径受阻，停车等待重规划")
            self.add_event("warn", "teb_frontier_blocked", "TEB 路径受阻，停车等待重规划",
                           goal_id=result.get("goal_id"), status=result["status"])
            return ""
        self._external_detail = (
            "%s 目标被拒绝（%s），停车并暂停任务" % (label, result.get("status")))
        if oscillating:
            self._external_detail = "move_base 再次报告振荡，已停车并暂停任务"
        return "%s_goal_rejected" % source_name

    def _operator_stale(self, now):
        # First real deployment always stops on monitor/task-channel loss.
        timeout = float(self.config.get("safety.nav_operator_timeout_s", 2.5))
        if self.motion_output_enabled and self.operator_id is None:
            return True
        if self.last_operator_activity <= 0:
            return True
        age = now - self.last_operator_activity
        # `now` may legitimately be older than the lease stamp: the command
        # handler or the heartbeat refreshes the lease from another thread
        # after this caller sampled its clock. A lease newer than `now` means
        # the operator is alive; only an implausibly future stamp is a fault.
        return age > timeout or age < -timeout

    def _fault_detail(self, reason, now=None):
        """原因码的量化说明（租约年龄、阈值等）；没有可补充的内容返回 None。"""
        if reason in ("first_motion_distance_cap", "first_motion_battery_low",
                      "first_motion_battery_unknown", "first_motion_distance_exceeded"):
            return self._first_motion_detail or None
        if reason in ("teb_suggestion_stale", "teb_goal_rejected"):
            return self._external_detail or None
        if reason != "operator_link_timeout":
            return None
        now = time.monotonic() if now is None else now
        timeout = float(self.config.get("safety.nav_operator_timeout_s", 2.5))
        if self.motion_output_enabled and self.operator_id is None:
            return "当前无人持有操控权，阈值 %.1f s" % timeout
        if self.last_operator_activity <= 0:
            return "尚未收到控制台心跳，阈值 %.1f s" % timeout
        age = now - self.last_operator_activity
        if age < 0:
            return "心跳时间戳比当前采样晚 %.3f s，阈值 %.1f s" % (-age, timeout)
        return "已 %.1f s 未收到控制台心跳，阈值 %.1f s" % (age, timeout)

    def _fault_message(self, reason, now=None):
        """事件日志用的完整中文说明，末尾保留原因码便于检索。"""
        text = REASON_TEXT.get(str(reason))
        detail = self._fault_detail(reason, now)
        if text and detail:
            return "%s：%s（%s）" % (text, detail, reason)
        if text:
            return "%s（%s）" % (text, reason)
        return detail or str(reason)

    def _rejection(self, fault, state):
        """拒绝响应：message 保持原因码（契约），detail 附带可读细节。"""
        response = {"ok": False, "message": fault, "state": state}
        detail = self._fault_detail(fault)
        if detail:
            response["detail"] = detail
        return response

    def _log_operator_lease(self, now):
        """操控租约失联/恢复各记录一次，避免 25 Hz 控制环刷屏。"""
        if not self._operator_stale(now):
            if self._operator_lease_warned:
                self._operator_lease_warned = False
                self.add_event("info", "operator_lease_restored",
                               "操控租约恢复：控制台心跳已重新到达，可继续使能/导航")
            return
        if self._operator_lease_warned or self.operator_id is None:
            return
        self._operator_lease_warned = True
        self.add_event("warn", "operator_lease_expired",
                       self._fault_message("operator_link_timeout", now),
                       operator_id=self.operator_id,
                       last_activity_monotonic_s=self.last_operator_activity,
                       timeout_s=float(self.config.get("safety.nav_operator_timeout_s", 2.5)))

    def _restore_execution_lease(self, now):
        """Re-arm after an unintended loss; a human disarm/e-stop latches it off."""
        if (not self.motion_output_enabled or self.safety.estop or self._manual_disarm
                or self.safety.posture_active or self.posture_state.get("state") == "pending"
                or getattr(self, "_closed", False)
                or not isinstance(self.transport, OnboardExecutionTransport)):
            return
        if self.transport.owns_control() or now < self._rearm_after:
            return
        with self._lock:
            frame = self.frame
        if frame is None or frame.basic != 6 or not 0 <= now - frame.stamp <= .3:
            return
        task = self.ledger.task()
        if not task or task["state"] not in ("accepted", "running", "paused"):
            return
        if self._rearm_thread is not None and self._rearm_thread.is_alive():
            return
        self._rearm_after = now + 2.0
        self._rearm_thread = threading.Thread(target=self._auto_rearm,
                                              name="onboard-rearm", daemon=True)
        self._rearm_thread.start()

    def _auto_rearm(self):
        try:
            ok, message = self.arm(automatic=True)
        except Exception as error:  # noqa: BLE001 - the control loop must never die here
            ok, message = False, str(error)
        if ok:
            self.add_event("info", "execution_rearmed",
                           "检测到非人为解除，已自动恢复使能：" + message)
        else:
            self._rearm_after = time.monotonic() + 10.0
            self.add_event("warn", "execution_rearm_failed",
                           "自动恢复使能失败：" + message)

    def _can_execute_navigation(self):
        # Both point-goal navigation and free exploration drive the same
        # navigator/SafetyCore path. Any other task kind (PAUSE/RESUME/CANCEL/
        # RETURN/ABORT) must never authorize the bridge by itself.
        task = self.ledger.task()
        return (task is not None and task["kind"] in ("GOTO", "START", "RACE")
                and task["state"] == "running"
                and not self.safety.estop and not self._operator_stale(time.monotonic()))

    def _reverse_authorized(self):
        if self.safety.last_decision.source == "teleop":
            return self._teleop_authorized()
        if self.safety.last_decision.source != "nav" or not self._external_active():
            return False
        return self._reverse_guard_available()

    def _reverse_guard_available(self):
        guard = (self.transport.status().get("execution") or {}).get("obstacle_guard") or {}
        return (guard.get("mode") == "motion_guard"
                and guard.get("reverse_guard_enabled") is True
                and guard.get("source_missing") is False)

    def _teleop_authorized(self):
        """Manual deadman input authorizes the bridge for concrete teleop motion."""
        teleop = (self.safety.snapshot().get("teleop") or {})
        try:
            magnitude = (abs(float(teleop.get("linear") or 0.0))
                         + abs(float(teleop.get("angular") or 0.0)))
        except (TypeError, ValueError):
            magnitude = 0.0
        return (bool(teleop.get("deadman")) and magnitude > 1e-9
                and not self.safety.estop)

    def _manual_override_active(self):
        """操作者正在手动接管：软件遥操 deadman 或物理遥控摇杆有输入。

        人工接管优先于自动续跑：接管期间不允许把暂停的自动任务自动拉回
        running（与 SafetyCore "takeover cancels navigation and never
        auto-resumes" 的语义一致）。
        """
        if self._teleop_authorized():
            return True
        with self._lock:
            frame = self.frame
        threshold = float(self.config.get("safety.joystick_threshold", .03))
        return frame is not None and frame.joystick_active(threshold)

    def arm(self, automatic=False):
        if not self.motion_output_enabled:
            return False, "当前为机载影子验收，执行授权尚未开放"
        with self._mission_lock:
            if automatic and (self._manual_disarm or self.safety.posture_active
                              or self.posture_state.get("state") == "pending"):
                return False, "人工解除或姿态切换中"
            if self._operator_stale(time.monotonic()):
                detail = self._fault_detail("operator_link_timeout")
                return False, "需要在线操作者：" + (detail or "请先在右上角取得操控权")
            fault = self._preflight_fault(require_armed=False)
            if fault:
                return False, fault
            result = self.transport.arm()
            if result[0]:
                self.last_stop = {}
                if not automatic:
                    self._manual_disarm = False
            return result

    def posture(self, action):
        with self._mission_lock:
            if self._map_clear_pending:
                return False, self._fault_message("map_clear_pending")
            return self._start_posture(action)

    def _start_posture(self, action):
        if action not in ("stand", "lie"):
            return False, "姿态动作必须是 stand 或 lie"
        setter = getattr(self.transport, "set_posture", None)
        if not callable(setter):
            return False, "机载服务没有姿态执行接口"
        if self.safety.estop:
            return False, "急停锁存中，先复位急停"
        if not self._link_status().get("connected"):
            return False, "链路未连接，无法切换姿态"
        with self._lock:
            frame = self.frame
        if frame is None or time.monotonic() - frame.stamp > float(
                self.config.get("safety.state_timeout_s", .8)):
            return False, "没有新鲜状态反馈，无法切换姿态"
        if action == "stand" and int(frame.basic) != 1:
            return False, f"只有趴下状态(basic=1)才能起立，当前 basic={frame.basic}"
        if action == "lie" and int(frame.basic) != 6:
            return False, f"只有站立状态(basic=6)才能趴下，当前 basic={frame.basic}"
        if action == "lie":
            # Fence automatic arm even if the bridge revoked the token just
            # before this manual posture request.
            self._manual_disarm = True
        if (action == "lie" and isinstance(self.transport, OnboardExecutionTransport)
                and self.transport.owns_control()):
            # 趴下即自动解除：先释放执行租约，否则桥接会拒绝带租约的姿态请求。
            self._halt("趴下前自动解除使能", "paused", release_control=True)
            self.add_event("info", "posture_disarm", "趴下前自动解除使能")
        if isinstance(self.transport, OnboardExecutionTransport) and self.transport.owns_control():
            return False, "姿态切换前请先解除执行控制租约"
        with self._posture_lock:
            if self.posture_state.get("state") == "pending":
                return False, "已有姿态切换正在进行"
        # 与 posture_control 同一锁序约束：stop_all 不得在 _posture_lock 内。
        # 现在显式调用的是基类实现（不取 _mission_lock），但任何人把它"清理"
        # 成 self.stop_all(...) 或基类内部将来取任务锁，都会立刻形成 ABBA。
        ControlNode.stop_all(self, "姿态切换前停车")
        with self._posture_lock:
            if self.posture_state.get("state") == "pending":
                return False, "已有姿态切换正在进行"
            self.nav.cancel("姿态切换，导航取消")
            self.safety.begin_posture(action)
            self._posture_cancel.clear()
            self.posture_state = {"state": "pending", "action": action,
                                  "message": "正在切换，请勿操作", "since": time.monotonic()}
            self.note_operator_activity()
            self._posture_thread = threading.Thread(
                target=self._run_onboard_posture, args=(action, setter), daemon=True)
            self._posture_thread.start()
        self.add_event("info", "posture_request",
                       "请求%s，运动已锁定" % ("起立" if action == "stand" else "趴下"))
        return True, "正在%s…" % ("起立" if action == "stand" else "趴下")

    def _run_onboard_posture(self, action, setter):
        try:
            ok, message = setter(action)
        except Exception as error:
            ok, message = False, "姿态切换异常：%s" % error
        cancelled = self._posture_cancel.is_set()
        self.safety.end_posture()
        with self._posture_lock:
            if cancelled:
                state, message = "cancelled", "姿态切换已取消"
            elif ok:
                state = "ok"
            else:
                state = "failed"
            self.posture_state = {"state": state, "action": action,
                                  "message": message, "since": time.monotonic()}
        level = "info" if ok and not cancelled else ("warn" if cancelled else "error")
        self.add_event(level, "posture", message)

    def disarm(self):
        with self._mission_lock:
            self._manual_disarm = True
            self._halt("操作者解除执行授权", "paused", release_control=True)
        return True, "已撤销任务并请求零速，等待实机停车反馈"

    def set_teleop(self, linear, angular, deadman):
        if self.safety.estop:
            return False, "急停锁存中，先复位急停"
        if not self.motion_output_enabled:
            return False, "当前为机载影子验收，执行授权尚未开放"
        getter = getattr(self.transport, "bridge_armed", None)
        try:
            armed = bool(getter()) if callable(getter) else False
        except Exception:  # noqa: BLE001 - a broken status read means not armed
            armed = False
        if not armed:
            return False, "请先使能（arm）后再手动操控"
        # Reuse the shared SafetyCore path: deadman, 0.35 s command timeout,
        # takeover cancels navigation/exploration and never auto-resumes.
        return super().set_teleop(linear, angular, deadman)

    def _halt(self, reason, task_state="paused", release_control=False):
        self._exploration_probe = None
        self._pending_goto_replan = None
        source = getattr(self, "external_source", None)
        if source is not None:
            # 持续故障会让 tick 每拍重复进入 _halt（同一任务已按同一原因暂停）。
            # 若每次都 cancel+discard，故障窗口内到达的 TEB 结果会在故障清除前被
            # 丢掉，`teb_result_expired` 诊断（以及窗口内拒绝的一次性行动）永远
            # 不可达。首次停车/换原因/运行中任务仍照常取消并丢弃旧结果。
            task = self.ledger.task()
            repeated = (task is not None and task["state"] == "paused"
                        and self.last_stop.get("reason") == reason)
            if not repeated:
                self._cancel_external_goal()
        if reason != "rescue_observation" and self._active_observation:
            self._finish_observation("interrupted:" + reason)
        # Base methods avoid recursively submitting another command to the ledger.
        # Pass the readable form: ControlNode.stop_all turns the reason into the
        # "stop" event message, and a bare code is unreadable in the field log.
        ControlNode.stop_all(self, self._fault_message(reason))
        self.nav.cancel(reason)
        self.safety.clear_nav()
        task = self.ledger.task()
        # 赛道任务：按停车语义分派给纯状态机（重复故障的重复 _halt 不重复派发，
        # 避免 race_paused 事件风暴）。
        if (task is not None and task["kind"] == "RACE"
                and getattr(self, "_race_mission", None) is not None):
            mission = self._race_mission
            if task_state == "paused" and task["state"] != "paused":
                mission.pause(reason)
            elif task_state == "cancelled" and task["state"] != "cancelled":
                mission.cancel(reason)
            elif (task_state in ("succeeded", "failed")
                  and mission.status not in ("completed", "failed", "cancelled")):
                mission.cancel(reason)
        live = isinstance(self.transport, OnboardExecutionTransport)
        # Sticky arming: a software fault, sensor gap or task stop zeroes the
        # velocity and stops the task, but keeps the bridge in automatic mode.
        # Only an explicit disarm or e-stop releases the control lease.
        keep_lease = live and not release_control and self.transport.owns_control()
        pending_stop = self.last_stop.get("stop_id") if live and not self.transport.owns_control() else None
        stop_accepted = False if keep_lease else (self.transport.revoke() if live else False)
        self.transport.send_velocity(0., 0.)
        stop_scope = "shadow_candidate_only"
        if self.motion_output_enabled:
            stop_scope = ("local_bridge_lease_kept" if keep_lease
                          else ("local_bridge" if stop_accepted else "unconfirmed"))
        if not pending_stop:
            self.last_stop = dict(reason=reason, issued_monotonic_s=time.monotonic(),
                candidate_zero=True, sdk_stop_confirmed=False,
                acknowledgement_scope=stop_scope, bridge_stop_accepted=stop_accepted,
                stop_id=self.transport.last_stop_id if stop_accepted else None,
                motion_output_enabled=self.motion_output_enabled,
                reason_text=self._fault_message(reason))
            if reason == "operator_link_timeout":
                # Keep the lease arithmetic that produced the stop visible in
                # /api/status so a field retry can be diagnosed without logs.
                self.last_stop["operator"] = dict(self._operator_fault or {})
        if task:
            if task_state == "paused" and task["kind"] == "START":
                self._set_exploration("paused", reason)
                if self.rescue_mission.state not in ("paused", "completed", "failed", "cancelled", "idle"):
                    self.rescue_mission.pause(reason)
            elif task_state == "cancelled" and task["kind"] == "START":
                self._set_exploration("cancelled", self._fault_message(reason))
                if self.rescue_mission.state not in ("completed", "failed", "cancelled", "idle"):
                    self.rescue_mission.cancel(reason)
                self._finish_competition_round(task["task_id"], "cancelled", reason)
            elif task_state == "failed" and task["kind"] == "START":
                if self.rescue_mission.state not in ("completed", "failed", "cancelled", "idle"):
                    self.rescue_mission.fail(reason)
                self._finish_competition_round(task["task_id"], "failed", reason)
            elif task_state == "succeeded" and task["kind"] == "START":
                self._finish_competition_round(task["task_id"], "succeeded", reason)
            self.ledger.transition(task["task_id"], task_state, reason)
        self._arm_auto_resume(task, task_state, reason)

    def _pause_for_sensor_fault(self, reason):
        """Pause navigation on a stale sensor without dropping the arm lease."""
        self._cancel_external_goal()
        self.nav.cancel(reason)
        self.safety.clear_nav()
        self.last_stop = dict(reason=reason, issued_monotonic_s=time.monotonic(),
                              candidate_zero=True, sdk_stop_confirmed=False,
                              acknowledgement_scope="local_bridge_zero_pending",
                              bridge_stop_accepted=False, stop_id=None,
                              motion_output_enabled=self.motion_output_enabled)
        task = self.ledger.task()
        if not task or task["state"] not in ("accepted", "running"):
            return
        self.ledger.transition(task["task_id"], "paused", reason)
        self._arm_auto_resume(task, "paused", reason)
        if self._auto_resume is not None:
            message = self._fault_message(reason) + "，任务保留，数据恢复后自动继续"
        else:
            message = self._fault_message(reason) + "，任务已暂停，保持使能等待人工继续"
        self.add_event("warn", "sensor_stale", message)

    @staticmethod
    def _auto_resume_eligible(reason) -> bool:
        """该停车原因是否属于"故障恢复后自动续跑"（人工原因一律 false）。"""
        text = str(reason or "")
        if text in AUTO_RESUME_REASONS:
            return True
        return any(marker in text for marker in AUTO_RESUME_STOP_MARKERS)

    def _arm_auto_resume(self, task, task_state, reason):
        """记录"故障暂停、恢复后自动续跑"意图；人工暂停/取消/终态则清除。

        任务保留在 ledger 的 paused 状态（不取消），因此恢复后仍能复用同一任务
        的失败记忆与终点区域；是否真正续跑由 ``_tick_auto_resume`` 在完整安全
        预检通过后决定。
        """
        eligible = (task is not None and task_state == "paused"
                    and task.get("kind") in ("START", "GOTO")
                    and self._auto_resume_eligible(reason))
        if not eligible:
            self._auto_resume = None
            return
        pending = self._auto_resume
        if (pending is not None and pending["task_id"] == task["task_id"]
                and pending["reason"] == reason):
            return
        self._auto_resume = dict(task_id=task["task_id"], kind=task["kind"],
                                 reason=reason, attempts=0,
                                 retry_at=time.monotonic() + AUTO_RESUME_RETRY_S)
        self.add_event("info", "task_auto_resume_armed",
                       "可恢复故障导致停车，任务保留；条件恢复后自动继续：%s"
                       % self._fault_message(reason),
                       task_id=task["task_id"], reason=reason)

    def _tick_auto_resume(self, now, fault, link_status):
        """故障恢复后自动继续被暂停的同一任务（不跳过任何安全门禁）。

        只续跑 ``_arm_auto_resume`` 记录过的暂停；完整预检（操作者租约、桥使能、
        急停/姿态、地图清障）任一不满足就保持暂停等待，不消耗重试次数。人工
        PAUSE/CANCEL、人工解除/急停、姿态切换与规划类失败不会进入这里。
        """
        pending = getattr(self, "_auto_resume", None)
        if pending is None:
            return False
        task = self.ledger.task()
        if (task is None or task["task_id"] != pending["task_id"]
                or task["state"] != "paused"
                or task["kind"] not in ("START", "GOTO")):
            self._auto_resume = None
            return False
        if (fault or self.safety.estop or self.safety.posture_active
                or self._manual_disarm):
            return False
        if self._manual_override_active():
            # 操作者正在手动操控/物理遥控：人工接管优先，放弃自动续跑。
            self._auto_resume = None
            return False
        if now < pending["retry_at"]:
            return False
        if self._preflight_fault():
            # 操作者未回归 / 桥未使能 / 地图清障中：继续等待。
            return False
        if self._first_motion_admission_fault(task["request"]):
            # 首动守卫（电量/距离/里程）不通过时保持暂停，等待人工处置。
            return False
        ok, message = self._start_task(task["kind"], dict(task["request"]))
        if ok:
            self.ledger.transition(task["task_id"], "running", "auto_resume")
            if (task["kind"] == "START"
                    and self.rescue_mission.state == "paused"):
                # 与人工 RESUME 对齐：探索任务续跑必须同时恢复救援任务，
                # 否则目标生命周期会一直停在 paused。
                self.rescue_mission.resume()
            self._auto_resume = None
            self.add_event("info", "task_auto_resumed",
                           "故障已恢复，自动继续任务：%s"
                           % self._fault_message(pending["reason"]),
                           task_id=task["task_id"], reason=pending["reason"],
                           result=str(message))
            return True
        pending["attempts"] += 1
        pending["retry_at"] = now + AUTO_RESUME_RETRY_S
        if pending["attempts"] >= AUTO_RESUME_MAX_ATTEMPTS:
            self._auto_resume = None
            self.add_event("warn", "task_auto_resume_failed",
                           "故障已恢复但任务无法自动继续（%s），请人工继续"
                           % message,
                           task_id=task["task_id"], reason=pending["reason"],
                           result=str(message))
        return False

    def submit_task(self, payload):
        if not isinstance(payload, dict):
            return {"ok": False, "message": "任务指令必须为对象"}
        request = copy.deepcopy(payload)
        request["command"] = str(request.get("command", "")).upper()
        region = request.get("finish_region")
        if request["command"] in ("START", "RACE") and region is not None:
            if not isinstance(region, dict):
                return self._rejection("finish_region 必须包含 x、y，radius_m 默认为 0.5", "rejected")
            tolerance = float(self.config.get("nav.tolerance_m", .30))
            x, y, radius = region.get("x"), region.get("y"), region.get("radius_m", max(.5, tolerance))
            try:
                valid = all(type(value) in (int, float) and math.isfinite(value)
                            for value in (x, y, radius))
            except OverflowError:
                valid = False
            if not valid or radius <= 0:
                return self._rejection("终点区域需要有效的地图坐标和正半径", "rejected")
            if radius < tolerance:
                return self._rejection(f"终点半径至少为导航到达容差 {tolerance:g} m", "rejected")
            request["finish_region"] = dict(x=x, y=y, radius_m=radius)
        with self._mission_lock:
            return self.ledger.execute(request, self._apply_task_guarded)

    def _apply_task_guarded(self, request):
        try:
            return self._apply_task(request)
        except Exception:
            self._halt("task_operation_failed", "failed")
            raise

    def _apply_task(self, request):
        command, task_id = request["command"], request["task_id"]
        task = self.ledger.task(task_id)
        active = self.ledger.task()
        if command in ("RETURN", "ABORT"):
            return {"ok": False, "message": "当前能力尚未通过返航或撤离验收", "state": "rejected"}
        if command in ("START", "GOTO", "RACE"):
            if task is not None:
                same = task["kind"] == command and all(task["request"].get(key) == request.get(key)
                    for key in ("x", "y", "yaw_deg", "finish_region"))
                return {"ok": same, "message": "任务已存在" if same else "task_id 已用于其他任务",
                        "state": task["state"], "duplicate": same}
            if active:
                return {"ok": False, "message": "请先暂停或取消当前任务", "state": "rejected"}
            # Obstacle protection deliberately stays on the non-zero velocity
            # path: a missing/stale/uncalibrated obstacle source zeroes that
            # command and keeps the task, arm and control lease. It must not
            # gate enabling or task admission.
            # Admission keeps the preflight's operator check: a START that
            # arrives with an expired lease is rejected, exactly like any other
            # motion command. The START handler must not refresh the lease
            # before this check, or the gate would never fire.
            fault = self._preflight_fault()
            if fault:
                self.ledger.put_task(task_id, command, request, "rejected", fault)
                return self._rejection(fault, "rejected")
            fault = self._first_motion_admission_fault(request)
            if fault:
                self.ledger.put_task(task_id, command, request, "rejected", fault)
                return self._rejection(fault, "rejected")
            self.ledger.put_task(task_id, command, request, "accepted")
            if command == "START":
                with self._lock:
                    grid = self.map
                    self._finish_region_map = (self._map_session, grid.name) if grid else None
                # 不同 H 早停保护：记录探索起点，供无 finish_region 时的
                # finish_marker 距离门控使用。取不到位姿时由首个 running tick 补记。
                self._exploration_start_pose = self.map_pose()
                self._finish_region_arm_report_at = 0.0
                self._finish_marker_gated_at = 0.0
                self.rescue_mission.start()
                self.victim_tracker = RescueTargetTracker(**self._target_tracker_options)
                self.last_reobserve = None
                self._observation_attempts = 0
                self._vision_clock_anchor = None
                with self._detection_ready:
                    self._vision_generation += 1
                    self._pending_detections.clear()
                    self._vision_idle.set()
            ok, message = self._start_task(command, request)
            if ok:
                # 新任务取代任何旧的自动续跑意图。
                self._auto_resume = None
                if command == "START":
                    self._begin_competition_round(task_id, request)
            if command == "START" and not ok:
                self.rescue_mission.fail(message)
                self._finish_competition_round(task_id, "failed", message)
            self.ledger.transition(task_id, "running" if ok else "failed", "" if ok else message)
            response = {"ok": ok, "message": message, "state": "running" if ok else "failed",
                        "motion_output_enabled": self.motion_output_enabled, "shadow": not self.motion_output_enabled}
            if not ok and self.motion_output_enabled:
                self._halt("planning_rejected", "failed")
            if command == "GOTO" and message == "shared_core:start_blocked":
                response["start_diagnosis"] = self.nav.last_start_diagnosis
            if command == "GOTO" and message.startswith("shared_core:goal_blocked"):
                response["goal_diagnosis"] = self.nav.last_goal_diagnosis
            return response
        if task is None:
            return {"ok": False, "message": "任务不存在", "state": "rejected"}
        if task["state"] in TERMINAL_STATES:
            return {"ok": False, "message": "任务已有最终结果", "state": task["state"]}
        if command == "PAUSE":
            self._halt("task_paused", "paused")
            return {"ok": True, "message": "任务已暂停，已请求零速", "state": "paused",
                    "stop": dict(self.last_stop)}
        if command == "CANCEL":
            self._halt("task_cancelled", "cancelled")
            return {"ok": True, "message": "任务已取消，已请求零速", "state": "cancelled",
                    "stop": dict(self.last_stop)}
        if command == "RESUME":
            if self._active_observation:
                return {"ok": False, "message": "静止复核尚未结束", "state": task["state"]}
            if task["state"] != "paused":
                return {"ok": False, "message": "任务尚未暂停", "state": task["state"]}
            fault = self._preflight_fault()
            if fault:
                return self._rejection(fault, "paused")
            fault = self._first_motion_admission_fault(task["request"])
            if fault:
                return self._rejection(fault, "paused")
            if task["kind"] == "START" and self.rescue_mission.state == "paused":
                self.rescue_mission.resume()
            if task["kind"] == "RACE":
                # RESUME 必须复用同一 mission（保留 segment/finish 状态），
                # 不能走 _start_task 重建。
                mission = getattr(self, "_race_mission", None)
                if mission is None:
                    return {"ok": False, "message": "赛道状态缺失，请取消后重新下发",
                            "state": task["state"]}
                self.note_operator_activity()
                mission.resume(time.monotonic())
                self.ledger.transition(task_id, "running", "")
                self._auto_resume = None
                return {"ok": True, "message": "赛道任务继续", "state": "running",
                        "race": mission.snapshot()}
            ok, message = self._start_task(task["kind"], task["request"])
            self.ledger.transition(task_id, "running" if ok else "paused", "" if ok else message)
            if ok:
                self._auto_resume = None
            return {"ok": ok, "message": message, "state": "running" if ok else "paused"}
        if command in ("RACE_FINISH", "RACE_ACK"):
            # 非运动控制命令（模拟裁判用）：不需要 arm、不发速度，只推进状态机。
            mission = getattr(self, "_race_mission", None)
            if task["kind"] != "RACE" or mission is None:
                return {"ok": False, "message": "当前任务不是赛道任务", "state": task["state"]}
            now = time.monotonic()
            if command == "RACE_FINISH":
                mission.confirm_finish(now)
                message = "终点确认已记录"
            else:
                # 只有状态机已经生成结束回执（完成终点 + 已静止）才允许确认，
                # 否则空操作会把任务误置成功。
                if mission.status != "finish_pending" or not mission.finish_report:
                    return {"ok": False, "message": "尚未生成结束回执，不能确认",
                            "state": task["state"], "race": mission.snapshot()}
                mission.mark_finish_acknowledged(now)
                if mission.status == "completed":
                    self._halt("race_finished", "succeeded")
                    self.add_event("info", "race_finished", "赛道任务完成（回执已确认）")
                    return {"ok": True, "message": "结束回执已确认", "state": "succeeded",
                            "race": mission.snapshot()}
                return {"ok": False, "message": "结束回执确认后状态未完成",
                        "state": task["state"], "race": mission.snapshot()}
            return {"ok": True, "message": message, "state": task["state"],
                    "race": mission.snapshot()}
        return {"ok": False, "message": "不支持的任务命令", "state": "rejected"}

    def _preflight_fault(self, require_armed=True):
        if self._map_clear_pending:
            return "map_clear_pending"
        if self.safety.estop:
            return "estop"
        if self.safety.posture_active:
            return "posture_active"
        if not isinstance(self.transport, ShadowRosTransport):
            return "local_ingress_unavailable"
        if self.motion_output_enabled and require_armed:
            if self._operator_stale(time.monotonic()):
                return "operator_link_timeout"
            if not self.transport.bridge_armed():
                return "execution_not_armed"
        return self.transport.input_fault()

    def _start_task(self, kind, request):
        self.note_operator_activity()
        if self.motion_output_enabled and (
                self.external_source is None or not self.external_source.ensure_connected()):
            return False, "TEB 适配器未连接，无法启动导航"
        if kind == "RACE":
            mission = getattr(self, "_race_mission", None)
            task_id = str(request.get("task_id") or "")
            if (mission is not None and mission.task_id == task_id
                    and mission.status not in ("completed", "failed", "cancelled")):
                return True, "赛道任务已存在"
            cfg = dict(self.config.get("race") or {})
            cfg.setdefault("inflate_m", self.config.get("nav.inflate_m", .45))
            self._race_mission = RaceMission(
                cfg, finish_region=request.get("finish_region"), task_id=task_id)
            self._race_stationary_polls = 0
            self._race_finish_report = None
            self._race_mission.start(time.monotonic())
            return True, "赛道任务已启动，等待地图与定位"
        if kind == "START":
            self._exploration_probe = None
            self._last_probe_direction = 0
            self._probe_blocked_forward = False
            self._probe_retry_at = 0.0
            self._finish_region_route = False
            self._finish_region_retry_at = 0.0
            self._finish_marker_hits = 0
            self._finish_marker_last_s = None
            self._finish_marker_reported = False
            return ControlNode.start_exploration(self)
        try:
            goal = tuple(float(request[key]) for key in ("x", "y"))
            yaw = request.get("yaw_deg")
            if yaw is not None:
                yaw = float(yaw)
            if not all(math.isfinite(value) for value in goal) or (yaw is not None and not math.isfinite(yaw)):
                raise ValueError("nonfinite_goal")
        except (KeyError, TypeError, ValueError):
            return False, "目标坐标必须是有限数值"
        ok, message = ControlNode.set_goal(self, goal[0], goal[1], yaw)
        if ok and kind == "GOTO":
            # 每次 GOTO（含 RESUME 后的再启动）获得一份新的里程预算；
            # 预算按实际行驶里程消耗，不按直线距离。
            self._first_motion_baseline = (request.get("task_id"), self.trail.odometer_m)
        if ok and self.motion_output_enabled:
            message = "teb:" + message
        return ok, message

    @staticmethod
    def _explorer_config(config):
        options = ControlNode._explorer_config(config)
        options["coverage_sweeps"] = True
        # TEB 轨道：frontier 选点与预览路径也只走已知自由区，与全局规划
        # （GlobalPlanner allow_unknown=false）保持同一口径。
        if config.get("nav.teb_requires_known_free", True) is True:
            options["allow_unknown"] = False
        return options

    def _teb_known_free(self):
        return self.config.get("nav.teb_requires_known_free", True) is True

    def _navigation_config(self):
        options = super()._navigation_config()
        options.update(exploration_controller="legacy", shared_exploration_core_enabled=True)
        if self._teb_known_free():
            # 目标准入/到达判定与全局规划一致：未知格不可通行。
            options["allow_unknown"] = False
        return options

    def _set_exploration(self, state, message, now=None):
        if state not in ("active", "waiting_for_map_clearance"):
            self._planning_generation += 1
            self._planned_path = None
            self._frontier_retry.reset()
        return super()._set_exploration(state, message, now)

    def _refresh_exploration_preview(self, now, force=False):
        # The planner process publishes its preview with the decision.
        return None

    def _exploration_plan(self, grid, pose, now, shared=False, target=None, purpose="finish"):
        task = self.ledger.task()
        task_id = task["task_id"]
        token = (task_id, self._planning_generation, getattr(grid, "session_id", self._map_session))
        request = (purpose, tuple(target)) if target is not None else ("frontier", shared)
        if self._pending_plan is not None:
            future, previous_token, previous_request, old_grid, old_pose, started = self._pending_plan
            stale = (previous_token != token or
                     is_significant_correction(old_grid, grid) or
                     math.dist(old_pose[:2], pose[:2]) > grid.resolution or
                     abs(wrap_deg(old_pose[2] - pose[2])) > 10.0 or
                     now - started > 5.0)
            if not future.done():
                return EXPLORATION_PLAN_PENDING
            if stale or previous_request == request:
                self._pending_plan = None
                if not stale:
                    return self._consume_exploration_plan(future, old_grid)
            else:
                return EXPLORATION_PLAN_PENDING
        if self._planner_pool is None:
            self._planner_pool = ProcessPoolExecutor(
                max_workers=1, mp_context=multiprocessing.get_context("spawn"))
        options = self._navigation_config()
        if target is None:
            options["exploration_controller"] = self.config.get("explore.exploration_controller", "legacy")
        # All three frontier policies feed the same planner geometry used by
        # the onboard tracker. The simulation policy still ranks viewpoints.
        snapshot = copy.deepcopy(grid)
        future = self._planner_pool.submit(plan_exploration, self.explorer, snapshot,
                                           pose, now, shared, options, target)
        self._pending_plan = (future, token, request, snapshot, pose, now)
        if future.done():
            self._pending_plan = None
            return self._consume_exploration_plan(future, snapshot)
        self.exploration_state["message"] = "正在规划探索路径，停车等待"
        return EXPLORATION_PLAN_PENDING

    def _consume_exploration_plan(self, future, snapshot):
        try:
            explorer, decision, preview, path = future.result()
        except BrokenProcessPool:
            self._planner_pool.shutdown(wait=False, cancel_futures=True)
            self._planner_pool = None
            raise
        self._planned_path = (path, snapshot) if path is not None else None
        if preview is not None:
            self.explorer = explorer
            self._exploration_preview = preview
            stats = explorer.stats()
            self.exploration_state.update(frontiers=int(stats.get("frontiers") or 0),
                                          blacklisted=int(stats.get("blacklisted") or 0))
        return decision

    def _cancel_external_goal(self):
        self._after_turn_goal = None
        self._planner_goal_id = None
        self._external_stale = False
        self._teb_completing_goal_id = None
        source = self.external_source
        if source is not None:
            source.cancel()
            source.discard_result()

    def _finish_goal_submission(self, x, y, yaw_deg, accepted):
        self._teb_completing_goal_id = None
        ok, message = accepted
        if not ok:
            if self.motion_output_enabled:
                self.add_event("warn", "nav_admission_rejected", message, x=x, y=y)
            return accepted
        goal_id = uuid.uuid4().hex
        if not self.motion_output_enabled:
            self._planner_goal_id = goal_id
            return accepted
        snapshot = self.nav.snapshot()
        goal = snapshot.goal
        source = self.external_source
        if goal is not None and source is not None and source.ensure_connected():
            x, y, yaw_deg = goal
            yaw_rad = None if yaw_deg is None else math.radians(float(yaw_deg))
            # For a position-only goal, arrive facing the last path segment.
            # An explicit operator heading (including zero) takes precedence.
            if yaw_rad is None and snapshot.path:
                end_x, end_y = snapshot.path[-1][:2]
                for px, py in reversed(snapshot.path[:-1]):
                    dx, dy = end_x - px, end_y - py
                    if math.hypot(dx, dy) > 1e-3:
                        yaw_rad = math.atan2(dy, dx)
                        break
            self._after_turn_goal = None
            pose = self.map_pose()
            if pose is not None and not self._reverse_guard_available():
                for px, py in snapshot.path:
                    dx, dy = px - pose[0], py - pose[1]
                    if math.hypot(dx, dy) < 0.25:
                        continue
                    heading = math.atan2(dy, dx)
                    if abs(wrap_deg(math.degrees(heading) - pose[2])) > 90.0:
                        self._after_turn_goal = (goal_id, (x, y, yaw_rad))
                        x, y, yaw_rad = pose[0], pose[1], heading
                    break
            source.discard_result()
            if source.send_goal(float(x), float(y), yaw_rad, goal_id=goal_id):
                self._planner_goal_id = goal_id
                self._external_stale = False
                return True, message
        self._cancel_external_goal()
        ControlNode.cancel_nav(self, "TEB 未接收目标，导航未启动")
        self.add_event("warn", "teb_send_failed", "TEB 目标下发失败，保持停车")
        return False, "TEB 未接收目标，导航未启动"

    def _submit_exploration_goal(self, target, pose, yaw_deg=None):
        planned, self._planned_path = self._planned_path, None
        if planned is None or not self._navigation_map_ready():
            return False, "探索路径已失效"
        with self._lock:
            grid = self.map
            result, snapshot = planned
            if (grid is None or grid.session_id != snapshot.session_id
                    or is_significant_correction(snapshot, grid)):
                return False, "规划期间地图坐标发生变化"
            accepted = self.nav.accept_goal(*target[:2], yaw_deg, grid, pose, time.monotonic(),
                                            result, reselect_on_block=True)
        return self._finish_goal_submission(*target[:2], yaw_deg, accepted)

    def _defer_frontier_failure(self, goal, now):
        """Give a frontier multiple chances on fresh maps before suppressing it."""
        radius = float(self.config.get("explore.blacklist_radius_m", .30))
        grid = self.map
        stamp = getattr(grid, "source_stamp", None) or self.map_revision
        retry, first = self._frontier_retry.observe_failure(goal, stamp, now, radius)
        if first:
            self.add_event("info", "frontier_retry", "前沿路线受阻，停车等待新地图后重规划",
                           goal=list(goal))
        if not retry:
            return False
        self._exploration_retry_at = now + 1.0
        self.exploration_state["message"] = "前沿路线受阻，停车等待重规划"
        return True

    @staticmethod
    def _probe_corridor_clear(grid, pose, target, turning=False):
        """Check all intersecting cells of the padded Lite2 footprint swept to target."""
        # Same 60 x 30 cm footprint and 5 cm padding as the TEB costmaps.
        length, width = .35, .20
        ax, ay = grid.world_to_cell(*pose[:2])
        if turning:
            radius = math.hypot(length, width) / grid.resolution
            for y in range(math.ceil(ay - radius - 1), math.floor(ay + radius) + 1):
                for x in range(math.ceil(ax - radius - 1), math.floor(ax + radius) + 1):
                    dx = max(x - ax, ax - x - 1, 0.)
                    dy = max(y - ay, ay - y - 1, 0.)
                    if math.hypot(dx, dy) <= radius and not grid.is_free(x, y):
                        return False
            return True
        bx, by = grid.world_to_cell(*target)
        cx, cy = (ax + bx) / 2, (ay + by) / 2
        yaw = math.radians(pose[2] - grid.origin[2])
        c, s = math.cos(yaw), math.sin(yaw)
        dx, dy = (bx - ax) / 2, (by - ay) / 2
        along = length / grid.resolution + abs(dx * c + dy * s)
        across = width / grid.resolution + abs(-dx * s + dy * c)
        ex = abs(c) * along + abs(s) * across
        ey = abs(s) * along + abs(c) * across
        # Test the grid axes via the bounding box, then the two body axes.
        cell_projection = .5 * (abs(c) + abs(s))
        for y in range(math.ceil(cy - ey - 1), math.floor(cy + ey) + 1):
            for x in range(math.ceil(cx - ex - 1), math.floor(cx + ex) + 1):
                u, v = x + .5 - cx, y + .5 - cy
                if (abs(u * c + v * s) <= along + cell_projection and
                        abs(-u * s + v * c) <= across + cell_projection and
                        not grid.is_free(x, y)):
                    return False
        return True

    def _start_exploration_probe(self, now, pose):
        """Move toward a nearby viewpoint through a strictly clear corridor."""
        if (not isinstance(self.transport, OnboardExecutionTransport)
                or not self.transport.owns_control()
                or not self._can_execute_navigation()
                or self._exploration_probe is not None
                or now < self._probe_retry_at):
            return False
        grid = self.map
        if grid is None or pose is None:
            return False
        self._probe_retry_at = now + 1.0
        angle = math.radians(pose[2])
        reverse = self._reverse_guard_available()
        preferred = (-self._last_probe_direction or 1) if reverse else (
            -1 if self._probe_blocked_forward else 1)
        for direction in (preferred, -preferred):
            turn = direction < 0 and not reverse
            if turn and not self._probe_corridor_clear(grid, pose, pose[:2], turning=True):
                continue
            for step in (.55, .40):
                if step <= float(self.config.get("nav.tolerance_m", .30)):
                    continue
                distance = direction * step
                target = (pose[0] + distance * math.cos(angle),
                          pose[1] + distance * math.sin(angle))
                if self._probe_corridor_clear(grid, pose, target):
                    break
            else:
                continue
            yaw = wrap_deg(pose[2] + 180.) if turn else pose[2]
            self._cancel_external_goal()
            result = PlanResult(True, [pose[:2], target], "探索移动观察")
            accepted = self.nav.accept_goal(*target, yaw, grid, pose, now, result,
                                            reselect_on_block=True)
            ok, _ = self._finish_goal_submission(*target, yaw, accepted)
            if not ok:
                return False
            self._exploration_probe = (target, now + (25. if turn else 10.), turn, direction, yaw)
            self._last_probe_direction = direction
            label = "转身前移" if turn else ("前移" if direction > 0 else "后退")
            self.exploration_state["message"] = "暂无可达路线，" + label + "寻找新路线"
            self.add_event("info", "exploration_probe_started",
                           self.exploration_state["message"], target=list(target), direction=label)
            return True
        return False

    def _tick_exploration_probe(self, now, pose, can_plan):
        if self._exploration_probe is None:
            return False
        target, deadline, turn, direction, yaw = self._exploration_probe
        grid = self.map
        rotating = turn and self._after_turn_goal is not None
        if (can_plan and grid is not None and now < deadline
                and (rotating or abs(wrap_deg(pose[2] - yaw)) <= 25.0)
                and (direction > 0 or turn or self._reverse_guard_available())
                and self.nav.state in ("following", "aligning")
                and (not rotating or self._probe_corridor_clear(grid, pose, pose[:2], turning=True))
                and self._probe_corridor_clear(grid, (*pose[:2], yaw) if rotating else pose, target)):
            return True
        self._exploration_probe = None
        self._probe_blocked_forward = direction > 0 and can_plan and self.nav.state != "arrived"
        self._cancel_external_goal()
        self.nav.cancel("移动观测结束，重新规划前沿")
        self.safety.clear_nav()
        self._exploration_retry_at = now
        self.add_event("info", "exploration_probe_finished", "移动观测结束，重新规划前沿")
        return False

    def _exploration_tick(self, now, pose, link_up, status):
        task = self.ledger.task()
        if (not task or task["kind"] != "START" or task["state"] != "running"
                or self._exploration_input_fault):
            return
        if self._exploration_start_pose is None and pose is not None:
            # START 受理时定位不可用的兜底：首个有效 tick 位姿即探索起点。
            self._exploration_start_pose = tuple(pose)
        can_plan = (
            self.exploration_state.get("state") in ("active", "waiting_for_map_clearance")
            and pose is not None and link_up and self._navigation_map_ready(status)
            and not self.safety.estop and not self.safety.posture_active
            and not self._operator_stale(now)
            and self.frame is not None and not self.frame.joystick_active(
                float(self.config.get("safety.joystick_threshold", .03))))
        if self._tick_exploration_probe(now, pose, can_plan):
            return
        if can_plan:
            if self._exploration_state_machine().retry_blocked_frontier(now, pose, status):
                return
            region = task["request"].get("finish_region")
            if region and self._tick_finish_region(task, region, pose, now):
                return
        return ControlNode._exploration_tick(self, now, pose, link_up, status)

    def _tick_finish_region(self, task, region, pose, now):
        # 不同 H 早停保护：未完成足够的探索目标前不承认终点区域到达，
        # 继续正常探索。不做"地图完成自动放行"；需要时显式设 0 关闭。
        try:
            min_goals = int(self.config.get("explore.finish_region_min_goals", 1))
        except (TypeError, ValueError):
            min_goals = 1
        goals = int(self.exploration_state.get("goals_visited") or 0)
        center = region["x"], region["y"]
        if min_goals > 0 and goals < min_goals:
            if now - self._finish_region_arm_report_at >= 5.0:
                self._finish_region_arm_report_at = now
                distance = math.dist(pose[:2], center)
                self.add_event(
                    "info", "finish_region_not_armed",
                    "终点区域未布防：已完成 %d/%d 个探索目标，距终点 %.2f m"
                    % (goals, min_goals, distance),
                    goals_visited=goals, min_goals=min_goals,
                    distance_m=round(distance, 3), task_id=task["task_id"])
            return False
        with self._lock:
            grid = self.map
            map_identity = (self._map_session, grid.name) if grid else None
        if map_identity != self._finish_region_map:
            self._halt("终点区域所属地图已更换，请在新地图上重新设置终点", "paused")
            return True
        if math.dist(pose[:2], center) <= region["radius_m"]:
            self.rescue_mission.complete("finish_region_reached")
            message = self._fault_message("finish_region_reached")
            self._set_exploration("completed", message, now)
            self._halt("finish_region_reached", "succeeded")
            self.add_event("info", "exploration_complete", message, finish_region=region,
                           task_id=task["task_id"])
            return True
        if self.nav.state in ("following", "aligning"):
            return self._finish_region_route
        if self._finish_region_route:
            self._finish_region_route = False
            self._finish_region_retry_at = now + 3.0
        if now < self._finish_region_retry_at or now < self._exploration_observe_until:
            return False
        if not grid.is_free(*grid.world_to_index(*center)):
            if self._pending_plan and self._pending_plan[2][0] == "finish":
                self._planning_generation += 1
            return False
        target = self._exploration_plan(grid, pose, now, target=center)
        if target is EXPLORATION_PLAN_PENDING:
            return self._pending_plan[2][0] == "finish"
        self._finish_region_retry_at = now + 3.0
        ok, _ = self._submit_exploration_goal(target, pose)
        if ok:
            self._finish_region_route = True
            self._exploration_goal = None
            self._set_exploration("active", "已找到通往终点区域的路线", now)
        return ok

    def _legacy_command(self, command, **fields):
        task = self.ledger.task()
        task_id = task["task_id"] if task and command in ("PAUSE", "RESUME", "CANCEL") else uuid.uuid4().hex
        result = self.submit_task(dict(command=command, task_id=task_id,
                                       command_id=uuid.uuid4().hex, **fields))
        return bool(result.get("ok")), str(result.get("message", ""))

    def start_exploration(self):
        task = self.ledger.task()
        return self._legacy_command("RESUME" if task and task["state"] == "paused" else "START")

    def set_goal(self, x, y, yaw_deg=None):
        return self._legacy_command("GOTO", x=x, y=y, yaw_deg=yaw_deg)

    def stop_exploration(self, reason="操作者停止探索"):
        return self._legacy_command("CANCEL") if self.ledger.task() else (True, "当前没有任务")

    def cancel_nav(self, message="导航已取消"):
        with self._mission_lock:
            self._halt(message, "cancelled")
        return True, message

    def _on_map_correction_replan(self, reason, grid):
        """回环/关键帧重建更新地图身份时：立即取消旧路径与旧 TEB 目标，保持任务存活并在下一拍重规划。"""
        with self._mission_lock:
            self._planning_generation += 1
            self._planned_path = None
            self._exploration_probe = None
            self._cancel_external_goal()
            self.nav.cancel(reason)
            self.safety.clear_nav()
            self.add_event("info", "nav_cancel", reason)
            self.add_event(
                "warn", "map_correction_replan",
                f"地图身份变化：{getattr(grid, 'map_identity', '')} "
                f"rev={getattr(grid, 'content_revision', 0)}",
            )
            task = self.ledger.task()
            if task and task["state"] == "running" and task["kind"] == "GOTO":
                req = task.get("request") or {}
                if "x" in req and "y" in req:
                    self._pending_goto_replan = {
                        "task_id": task["task_id"],
                        "x": float(req["x"]),
                        "y": float(req["y"]),
                        "yaw_deg": req.get("yaw_deg"),
                        "deadline_s": time.monotonic() + 3.0,
                    }

    def _queue_goto_retry(self, task, now, reason):
        req = task["request"]
        self._oscillation_retried_task = task["task_id"]
        self._cancel_external_goal()
        self.nav.cancel(reason)
        self.safety.clear_nav()
        self._pending_goto_replan = dict(
            task_id=task["task_id"], x=req["x"], y=req["y"], yaw_deg=req.get("yaw_deg"),
            retry_at=now + 1., deadline_s=now + 4.)

    def _tick_goto_map_replan(self, now, task, fault, link_status):
        pending = getattr(self, "_pending_goto_replan", None)
        if not pending:
            return False
        if not task or task["state"] != "running" or task["task_id"] != pending["task_id"]:
            self._pending_goto_replan = None
            return False
        pose = self.map_pose(link_status)
        retry_at = pending.get("retry_at")
        if retry_at is not None and now < retry_at:
            return True
        if fault or pose is None or not self._navigation_map_ready(link_status):
            if now <= pending["deadline_s"]:
                return True
            self._pending_goto_replan = None
            if retry_at is not None:
                self._halt("重规划时导航输入不可用", "paused")
                return True
            return False
        self._pending_goto_replan = None
        ok, message = ControlNode._submit_goal(
            self, pending["x"], pending["y"], pending["yaw_deg"], pose
        )
        if retry_at is not None:
            if ok:
                self.add_event("info", "teb_oscillation_replanned", "已重新下发原导航目标",
                               goal_id=self._planner_goal_id)
            else:
                self._halt("原目标无法重新规划：" + message, "paused")
            return True
        if ok:
            self.add_event(
                "info", "map_correction_replanned",
                f"已在回环校正后的新地图重新规划目标 ({pending['x']:.2f}, {pending['y']:.2f})",
                goal_id=self._planner_goal_id,
            )
            return True
        self.add_event(
            "warn", "map_correction_replan_rejected",
            f"回环校正后新地图无法到达原目标：{message}",
        )
        return False

    def set_operator(self, client_id):
        if not self.motion_output_enabled:
            return super().set_operator(client_id)
        with self._mission_lock:
            if self.operator_id is not None and self.operator_id != client_id:
                self.stop_all("操控者已变更，需重新使能")
            return super().set_operator(client_id)

    def stop_all(self, reason="操作者立即停车"):
        # ControlNode may call this while initializing/shutting down its transport.
        if not hasattr(self, "ledger"):
            return ControlNode.stop_all(self, reason)
        with self._mission_lock:
            self._halt(reason, "paused")
        return True, "已撤销任务并请求零速，等待实机停车反馈"

    def _stop_cancels_exploration(self):
        # 基类 stop_all 会把探索置为 cancelled。机载运行时只暂停任务，
        # 恢复后自动续跑；结束探索只允许人工取消或到达终点区域/终点标志。
        return False

    def tick(self, now=None):
        with self._mission_lock:
            # Sample the clock only once the lock is held. A command handler
            # (START/GOTO admission) holds this lock while refreshing the
            # operator lease; a timestamp captured while waiting for it would be
            # older than that refresh and would judge a live operator timed out.
            if now is None:
                now = time.monotonic()
            started = time.perf_counter()
            if self.last_stop.get("stop_id") and not self.last_stop["sdk_stop_confirmed"]:
                execution = self._link_status().get("execution") or {}
                report = execution.get("stop_feedback") or {}
                received = execution.get("received_monotonic_s")
                sent = report.get("zero_sent_monotonic_s")
                confirmed = report.get("vendor_zero_confirmed_monotonic_s")
                if (execution.get("command_source") == "onboard_local"
                        and report.get("stop_id") == self.last_stop["stop_id"]
                        and all(isinstance(v, (int, float)) and math.isfinite(v)
                                for v in (received, sent, confirmed))
                        and 0 <= now - received <= .5 and sent <= confirmed <= received):
                    self.last_stop.update(sdk_stop_confirmed=True,
                        acknowledgement_scope="vendor_motion_feedback",
                        vendor_zero_confirmed_monotonic_s=confirmed)
            task = self.ledger.task()
            link_status = self._link_status()
            fault = "estop" if self.safety.estop else self._fault(now, link_status)
            if not fault or fault == "teb_suggestion_stale":
                # An action can report failure immediately after its last
                # velocity expires. Let the current goal's result drive retry.
                result_fault = self._external_result_fault()
                fault = result_fault or (fault if self._external_stale else "")
                if fault == "teb_suggestion_stale" and self._exploration_probe is not None:
                    self._cancel_external_goal()
                    self.safety.clear_nav()
                    self.nav.finish("blocked", "TEB 探针无可用速度，重新规划")
                    fault = ""
            self._external_result_notes()
            self._log_operator_lease(now)
            self._graph_health_tick(link_status, now)
            self._map_correction_health_tick(link_status)
            if fault and self.safety.posture_active:
                # A broken ingress/bridge must release the posture latch after
                # the in-flight control request observes cancellation.
                self._posture_cancel.set()
            has_live_lease = (isinstance(self.transport, OnboardExecutionTransport)
                              and self.transport.owns_control())
            if (not fault and self.motion_output_enabled and task and task["state"] == "running"
                    and not self.transport.bridge_armed()):
                fault = "execution_control_lost"
            exploring = task and task["kind"] == "START" and task["state"] == "running"
            if (not fault and self._planner_goal_id and self._after_turn_goal is None
                    and self._exploration_probe is None and task and task["state"] == "running"
                    and task["kind"] in ("START", "GOTO") and self.nav.state in ("following", "aligning")):
                goal = self.nav.snapshot().goal
                pose = self.map_pose(link_status)
                position_only = exploring or (goal and goal[2] is None)
                if goal and pose and position_only:
                    remaining = math.hypot(goal[0] - pose[0], goal[1] - pose[1])
                    if remaining <= float(self.config.get("nav.tolerance_m", .30)):
                        self._cancel_external_goal()
                        self.safety.clear_nav()
                        self.nav.finish("arrived", "已进入目标位置范围（距目标 %.2f m）" % remaining)
            waiting_for_inputs = exploring and fault in RECOVERABLE_EXPLORATION_INPUTS
            soft_sensor_fault = fault in ("stale_lidar", "stale_depth")
            transient_fault = fault in ("localization_invalid", "map_invalid",
                                        "stale_correction")
            suppress_halt = False
            if transient_fault:
                if self._transient_fault_reason is None:
                    self._transient_fault_since = now
                if self._transient_fault_reason != fault:
                    self._transient_fault_reason = fault
                    self.add_event("warn", "input_fault_transient",
                                   self._fault_message(fault) + ("，停车等待输入恢复" if exploring
                                                                 else "，等待输入恢复（最多 1 s）"),
                                   localization=dict(link_status.get("localization") or {}),
                                   map_health=dict(link_status.get("map_health") or {}))
                suppress_halt = now - self._transient_fault_since < 1.0
            elif self._transient_fault_reason is not None and not fault:
                self._transient_fault_reason = None
                self.add_event("info", "input_fault_recovered", "定位/地图输入恢复，任务继续")
            if waiting_for_inputs:
                self._planning_generation += 1
                self._exploration_probe = None
                self._frontier_retry.reset()
                message = self._fault_message(fault) + "，保持探索任务，停车等待输入恢复"
                if self._exploration_input_fault != fault and not transient_fault:
                    self.add_event("warn", "exploration_waiting", message, reason=fault)
                if self._exploration_input_fault != fault:
                    self._cancel_external_goal()
                self.nav.cancel(message)
                self.exploration_state["message"] = message
            elif self._exploration_input_fault and exploring and not fault:
                self.exploration_state["message"] = "输入已恢复，继续探索"
                self.add_event("info", "exploration_input_recovered", "输入已恢复，继续探索")
            self._exploration_input_fault = fault if waiting_for_inputs else ""
            if soft_sensor_fault and not waiting_for_inputs and task and task["state"] in ("accepted", "running"):
                self._pause_for_sensor_fault(fault)
                task = self.ledger.task()
            if fault and not waiting_for_inputs and not soft_sensor_fault and not suppress_halt and (
                    has_live_lease or (task and task["state"] in ("accepted", "running"))):
                if fault == "estop":
                    self._manual_disarm = True
                self._halt(fault, "paused",
                           release_control=fault in ("estop", "execution_control_lost"))
                if fault == "execution_control_lost":
                    execution = link_status.get("execution") or {}
                    bridge_release = (execution.get("control") or {}).get("last_lease_release")
                    self.add_event("warn", "execution_lease_diagnostics", "执行租约失效详情",
                                   bridge_release=bridge_release, bridge_reason=execution.get("reason"),
                                   control_error=link_status.get("control_error"))
            if fault:
                self.safety.release_teleop()
                self.safety.clear_nav()
            self._restore_execution_lease(now)
            try:
                self._tick_auto_resume(now, fault, link_status)
            except Exception:
                # 自动续跑本身异常时不要每拍重试刷屏：作废续跑意图并保持
                # 暂停，由操作者人工继续；异常仍向上抛给控制循环记录。
                self._auto_resume = None
                raise
            self._tick_observation(now, fault)
            if task and task["state"] in ("running", "paused") and self._vision_clock_anchor:
                source_stamp, captured_at = self._vision_clock_anchor
                for event in self.victim_tracker.expire(source_stamp + max(0., now - captured_at)):
                    self.rescue_mission.handle_target_event(event)
                    self.recorder.write_event(dict(level="info", code="victim_TargetLost", **event))
            try:
                result = ControlNode.tick(self, now, status=link_status, hold_navigation=bool(fault))
            except Exception:
                self._halt("controller_exception", "paused" if exploring else "failed")
                raise
            task = self.ledger.task()
            self._race_tick(now, link_status)
            self._update_stage_observer(now, task)
            self._sync_rescue_navigation(task)
            task = self.ledger.task()
            if task and task["state"] == "running" and task["kind"] not in ("START", "RACE"):
                if not self._tick_goto_map_replan(now, task, fault, link_status):
                    state = self.nav.state
                    if state == "arrived":
                        self.ledger.transition(task["task_id"], "succeeded", state)
                        if self.motion_output_enabled:
                            self._halt("goal_reached", "succeeded")
                    elif state in ("failed", "blocked", "stuck", "cancelled"):
                        self.ledger.transition(task["task_id"], "failed", state)
                        if self.motion_output_enabled:
                            self._halt(state, "failed")
            self._last_fault = fault
            self._note_motion_state(fault)
            self._tick_stagnation(now, link_status)
            elapsed = time.perf_counter() - started
            self._latency.append(dict(monotonic_s=now, compute_s=elapsed,
                interval_s=None if len(self._latency) == 0 else now - self._latency[-1]["monotonic_s"],
                input_fault=fault))
            self._latency = self._latency[-1500:]
            if isinstance(self.transport, ShadowRosTransport) and now - self._last_diagnostic_s >= .2:
                self._last_diagnostic_s = now
                grid = self.map
                transport = self.transport
                status = dict(self.task_snapshot(), nav=self.nav.snapshot().as_dict(),
                              pose=self.map_pose(), map=grid.describe() if grid else None,
                              candidate=dict(transport.candidate),
                              last_task_response=self.last_task_response,
                              control_samples=self._latency[-10:], motion_output_enabled=self.motion_output_enabled)
                tasks = status["tasks"]
                status["task_count"] = len(tasks)
                status["tasks"] = [task for task in tasks
                                   if task.get("task_id") == status.get("active_task_id")]
                transport.publish_diagnostic("navigation_status",
                                             bounded_diagnostic(finite_payload(status)))
                transport.publish_diagnostic("navigation_path", dict(
                    frame_id=grid.name if grid is not None else "map",
                    points=bounded_path_points(self.plan_preview())))
            return result

    def _begin_competition_round(self, task_id, request=None):
        if not self.competition_evidence.enabled:
            return
        metadata = {}
        if isinstance(request, dict):
            metadata["request"] = {key: value for key, value in request.items() if key != "token"}
        directory = self.competition_evidence.open_round(task_id, metadata=metadata)
        round_no = self.competition_evidence.status()["round_no"]
        self.competition_reporter.submit(EVENT_TASK_STARTED, dict(
            task_id=task_id, round_id=task_id, round_no=round_no))
        self.add_event("info", "competition_round_started", f"赛事上报：本轮开始（{task_id}）",
                       task_id=task_id, round_no=round_no,
                       round_dir=str(directory) if directory else "")

    def _report_competition_target(self, task_id, event):
        if not self.competition_evidence.enabled:
            return None
        evidence = self.victim_tracker.evidence_for(event["target_id"])
        row = self.competition_evidence.record_confirmation(
            task_id=task_id, target_id=event["target_id"],
            timestamp_s=event["timestamp_s"], evidence=evidence)
        self.competition_reporter.submit(EVENT_TARGET_DETECTED, dict(
            task_id=task_id, round_id=row["round_id"], round_no=row["round_no"],
            target_id=row["target_id"], timestamp_s=row["timestamp_s"],
            confidence=row["confidence"], label=row["label"], bbox_xyxy=row["bbox_xyxy"]))
        missing = bool(row["evidence_missing"])
        self.add_event("warn" if missing else "info", "competition_target_evidence",
                       (f"赛事上报：目标 {row['target_id']} 已确认，同帧证据缺失（{row['evidence_reason']}）"
                        if missing else f"赛事上报：目标 {row['target_id']} 已确认，同帧图已落盘"),
                       task_id=task_id, target_id=row["target_id"],
                       evidence_path=row.get("evidence_path"), evidence_missing=missing,
                       evidence_reason=row.get("evidence_reason"))
        return row

    def _finish_competition_round(self, task_id, status, reason=""):
        if not self.competition_evidence.enabled:
            return
        summary = self.competition_evidence.close_round(status, reason=reason)
        if summary is None:
            return
        self.competition_reporter.submit(EVENT_TASK_FINISHED, dict(
            task_id=task_id, round_id=task_id, round_no=summary["round_no"],
            status=status, reason=reason))
        self.add_event("info", "competition_round_finished",
                       f"赛事上报：本轮结束（{task_id}，{status}）", task_id=task_id,
                       status=status, reason=reason, written=summary.get("written"),
                       missing=summary.get("missing"))

    def receive_detection(self, payload):
        """Queue detector output for the current rescue generation."""
        if not isinstance(payload, dict):
            return False
        with self._detection_ready:
            if len(self._pending_detections) == self._pending_detections.maxlen:
                self._pending_detections.popleft()
                self._vision_dropped += 1
            self._pending_detections.append((self._vision_generation, time.monotonic(),
                                             copy.deepcopy(payload)))
            self._vision_idle.clear()
            self._detection_ready.notify()
        return True

    def _vision_worker(self):
        while True:
            with self._detection_ready:
                self._detection_ready.wait_for(lambda: self._pending_detections or self._vision_stopping)
                if self._vision_stopping and not self._pending_detections:
                    self._vision_idle.set()
                    return
                generation, queued_at, payload = self._pending_detections.popleft()
            try:
                with self._mission_lock:
                    if generation == self._vision_generation:
                        ingress_at = float(payload.get("received_monotonic_s", queued_at))
                        source_age = float(payload.get("source_age_at_ingress_s", 0.))
                        queue_age = time.monotonic() - ingress_at
                        if 0 <= queue_age and 0 <= source_age and queue_age + source_age <= .5:
                            self._process_detection(payload)
                        else:
                            self._vision_dropped += 1
            except Exception as error:
                self._vision_errors += 1
                self.add_event("error", "vision_worker_error", str(error))
            finally:
                with self._detection_ready:
                    if not self._pending_detections:
                        self._vision_idle.set()
                    self._detection_ready.notify_all()

    def flush_detections(self, timeout_s=1.0):
        """Wait for already-queued perception messages in deterministic offline runs."""
        return self._vision_idle.wait(float(timeout_s))

    def _process_detection(self, payload):
        task = self.ledger.task()
        if not task or task["kind"] != "START":
            return
        observing = task["state"] == "paused" and self._active_observation is not None
        capture_s = None
        if observing:
            request, observation = self._active_observation
            now = time.monotonic()
            self._tick_observation(now, self._fault(now))
            if self._active_observation is None or observation.state != "observing":
                return
            if "source_age_at_ingress_s" not in payload:
                return
            capture_s = float(payload["received_monotonic_s"]) - float(payload["source_age_at_ingress_s"])
            if not observation.started_s <= capture_s <= now:
                return
        elif task["state"] != "running":
            return
        if self._observe_finish_marker(payload, task):
            return
        events = self.victim_tracker.update(payload, now_s=payload.get("timestamp_s"))
        stamp = float(payload["timestamp_s"])
        if self._vision_clock_anchor is None or stamp > self._vision_clock_anchor[0]:
            receipt = float(payload.get("received_monotonic_s", time.monotonic()))
            self._vision_clock_anchor = (stamp, receipt - float(payload.get("source_age_at_ingress_s", 0.)))
        self.recorder.write_event(dict(level="info", code="victim_detection_frame",
                timestamp_s=payload.get("timestamp_s"), image_valid=payload.get("image_valid") is True,
                depth_valid=payload.get("depth_valid") is True,
                localization_valid=payload.get("localization_valid") is True,
                candidates=len(payload.get("detections", ())),
                provenance=payload.get("source", "external_detector_d435i")))
        for event in events:
            code = event.get("type", "TargetEvent")
            self.rescue_mission.handle_target_event(event)
            if not observing and code == "VerificationRequested" and event["localization_valid"] is not True:
                request = dict(task_id=task["task_id"], target_id=event["target_id"],
                               timestamp_s=event["timestamp_s"], stage_id=self.stage_observer["stage_id"])
                self.recorder.write_event(dict(level="info", code="TARGET_REOBSERVE_REQUESTED", **request))
                # Stage observations are diagnostic. There is currently no
                # executor acknowledgement authorizing a stationary observation.
                now = time.monotonic()
                observation = StationaryObservation(now)
                if (self._observation_feedback is not None and not self._active_observation
                        and self._observation_attempts < self._observation_limit and not self._fault(now)):
                    feedback = self._read_observation_feedback(request["stage_id"])
                    if feedback.get("approved") is True:
                        self._halt("rescue_observation", "paused")
                        observation.requested_s = self.last_stop["issued_monotonic_s"]
                        self._active_observation = (request, observation)
                        self._observation_attempts += 1
                        continue
                observation.advance(now, approved=False, stationary=False)
                self.last_reobserve = dict(request, outcome="deferred",
                    reason=("observation_limit_reached"
                            if self._observation_attempts >= self._observation_limit
                            else observation.reason))
                self.recorder.write_event(dict(level="info", code="TARGET_REOBSERVE_FINISHED",
                                               **self.last_reobserve))

            if code == "TargetConfirmed":
                snapshot = next((item for item in self.victim_tracker.snapshot()
                                 if item["target_id"] == event["target_id"]), {})
                target = dict(event, localization_status=snapshot.get("localization_status", "UNLOCATED"),
                              stage_id=self.stage_observer["stage_id"] if self._stage_task_id == task["task_id"]
                              else self._stage_ids[0],
                              xyz_map=snapshot.get("xyz_map"), first_seen_s=snapshot.get("first_seen_s"),
                              last_seen_s=snapshot.get("last_seen_s"))
                self.rescue_mission.target_confirmed(target)
                self.ledger.record_target(task["task_id"], target)
                self._report_competition_target(task["task_id"], event)
                # Reporting is idempotent. A confirmed 2-D target may be
                # reported as UNLOCATED and enriched later if valid TF arrives.
                record = self.victim_tracker.mark_reported(event["target_id"], event["timestamp_s"])
                if record:
                    record.update(stage_id=target["stage_id"], confirming_frames=event["confirming_frames"])
                    self.rescue_mission.handle_target_event(record)
                    self.rescue_mission.target_reported(record)
                    self.ledger.record_target(task["task_id"], record)
                    self.recorder.write_event(dict(level="info", code="victim_target_reported", **record))
                if self.rescue_mission.state == "confirming":
                    self.rescue_mission.resume_search()
            elif code == "TargetLocated":
                located = self.rescue_mission.target_located(event["target_id"], event["xyz_map"],
                    map_frame=event.get("map_frame", "map"),
                    uncertainty_m=event.get("uncertainty_m"))
                if located:
                    located.update(location_timestamp_s=event["timestamp_s"],
                                   location_camera=event["source_camera"],
                                   depth_m=event["depth_m"], camera_xyz_m=event["camera_xyz_m"])
                    self.ledger.record_target(task["task_id"],
                        {key: value for key, value in located.items() if key != "type"})
                    self.recorder.write_event(dict(level="info", code="victim_target_located", **located))
            else:
                self.recorder.write_event(dict(level="info", code="victim_" + code, **event))

        if observing and any(event["type"] == "TargetLocated"
                and event["target_id"] == request["target_id"] for event in events):
            reported = any(record["target_id"] == request["target_id"]
                           for record in self.ledger.target_records(task["task_id"]))
            if reported:
                now = time.monotonic()
                self._tick_observation(now, self._fault(now), evidence_s=capture_s)

    def _observe_finish_marker(self, payload, task):
        """Confirm the H finish marker from consecutive RGB detector frames.

        The detector contract is intentionally small. A candidate may use
        ``label``/``class_name`` and ``confidence``. Three valid observations
        within one second prevent a single noisy frame from ending exploration.
        """
        options = self.config.get("onboard.finish_marker") or {}
        if options.get("enabled", True) is False or self._finish_marker_reported:
            return False
        labels = options.get("labels", ["h", "finish", "finish_marker", "终点"])
        labels = {str(label).strip().lower() for label in labels}
        try:
            threshold = float(options.get("min_confidence", .5))
            required = max(1, int(options.get("min_frames", 3)))
            window_s = max(.1, float(options.get("window_s", 1.0)))
            min_goals = max(0, int(options.get("min_goals", 1)))
            min_distance = max(0.0, float(options.get("min_distance_m", 2.0)))
            margin = max(0.0, float(options.get("finish_region_margin_m", 0.5)))
        except (TypeError, ValueError):
            threshold, required, window_s = .5, 3, 1.0
            min_goals, min_distance, margin = 1, 2.0, 0.5
        # 早停保护的开关本身就是"必须为 true 才通过"；缺失按默认 true。
        require_image = options.get("require_image_valid", True) is not False
        require_localization = options.get("require_localization", True) is not False
        candidates = tuple(payload.get("detections", ())) + tuple(payload.get("other_detections", ()))
        candidate = next((item for item in candidates
                          if isinstance(item, dict)
                          and str(item.get("label", item.get("class_name", ""))).strip().lower() in labels
                          and self._finite_confidence(item.get("confidence")) >= threshold), None)
        if candidate is None:
            self._finish_marker_hits = 0
            self._finish_marker_last_s = None
            return False
        reason = self._finish_marker_gate(payload, task, min_goals, min_distance,
                                          margin, require_image, require_localization)
        if reason:
            # 被门控拦下的命中不得被"存起来"：起点 H 的帧不能凑进终点窗口。
            self._finish_marker_hits = 0
            self._finish_marker_last_s = None
            self._note_finish_marker_gated(reason, task, min_goals)
            return False
        stamp = payload.get("timestamp_s")
        try:
            stamp = float(stamp)
        except (TypeError, ValueError):
            stamp = time.monotonic()
        if not math.isfinite(stamp):
            self._finish_marker_hits = 0
            self._finish_marker_last_s = None
            return False
        if self._finish_marker_last_s is None or stamp - self._finish_marker_last_s > window_s:
            self._finish_marker_hits = 1
        else:
            self._finish_marker_hits += 1
        self._finish_marker_last_s = stamp
        if self._finish_marker_hits < required:
            return False
        self._finish_marker_reported = True
        self.rescue_mission.complete("finish_marker_detected")
        self._set_exploration("completed", "已识别终点标志 H", time.monotonic())
        self._halt("finish_marker_detected", "succeeded")
        self.add_event("info", "exploration_complete", "已识别终点标志 H，任务结束",
                       task_id=task["task_id"], confidence=self._finite_confidence(candidate.get("confidence")),
                       confirming_frames=self._finish_marker_hits)
        return True

    def _finish_marker_gate(self, payload, task, min_goals, min_distance,
                            margin, require_image, require_localization):
        """不同 H 早停保护：返回阻止确认的原因码，空串表示放行。

        顺序：image_valid → localization_valid → pose → goals_visited →
        （有 finish_region：距区域中心 <= 半径 + margin；无 region：离探索
        起点 >= min_distance_m）。数据缺失一律按不通过处理，绝不伪造。
        """
        if require_image and payload.get("image_valid") is not True:
            return "image"
        if require_localization and payload.get("localization_valid") is not True:
            return "localization"
        pose = self.map_pose()
        if pose is None:
            return "no_pose"
        goals = int(self.exploration_state.get("goals_visited") or 0)
        if min_goals > 0 and goals < min_goals:
            return "no_goals"
        region = (task.get("request") or {}).get("finish_region")
        if region is not None:
            try:
                center = (float(region["x"]), float(region["y"]))
                radius = float(region.get("radius_m") or 0.0)
            except (KeyError, TypeError, ValueError):
                return "outside_region"
            if math.dist(pose[:2], center) > radius + margin:
                return "outside_region"
            return ""
        start = self._exploration_start_pose
        if start is None or math.dist(pose[:2], start[:2]) < min_distance:
            return "too_close"
        return ""

    def _note_finish_marker_gated(self, reason, task, min_goals):
        """记录一次（每 5 s 最多）被早停保护拦下的 H 观测。"""
        now = time.monotonic()
        if now - self._finish_marker_gated_at < 5.0:
            return
        self._finish_marker_gated_at = now
        pose = self.map_pose()
        self.add_event(
            "info", "finish_marker_gated",
            "已看到终点标志 H，但不同 H 早停保护未放行（%s）" % reason,
            reason=reason, task_id=task.get("task_id"),
            goals_visited=int(self.exploration_state.get("goals_visited") or 0),
            min_goals=min_goals,
            pose=(None if pose is None else [round(float(v), 3) for v in pose[:2]]))

    @staticmethod
    def _finite_confidence(value):
        try:
            value = float(value)
        except (TypeError, ValueError):
            return float("nan")
        return value if math.isfinite(value) else float("nan")

    def _finish_observation(self, reason):
        request, _ = self._active_observation
        self._active_observation = None
        self.last_reobserve = dict(request, outcome="finished", reason=reason)
        self.recorder.write_event(dict(level="info", code="TARGET_REOBSERVE_FINISHED",
                                       **self.last_reobserve))

    def _read_observation_feedback(self, stage_id):
        try:
            feedback = self._observation_feedback(stage_id)
            if not isinstance(feedback, dict):
                raise ValueError("observation feedback must be an object")
            stamp = feedback.get("feedback_s")
            if stamp is not None and (type(stamp) not in (int, float) or not math.isfinite(stamp)):
                raise ValueError("invalid observation feedback timestamp")
            return feedback
        except Exception as error:
            self.add_event("error", "observation_feedback_error", str(error))
            return {}

    def _tick_observation(self, now, fault, evidence_s=None):
        if not self._active_observation:
            return
        request, observation = self._active_observation
        feedback = {} if fault else self._read_observation_feedback(request["stage_id"])
        state = observation.advance(now, approved=feedback.get("approved"),
            stationary=feedback.get("stationary"), feedback_s=feedback.get("feedback_s"),
            evidence_s=evidence_s)
        if state != "finished":
            return
        self._finish_observation(observation.reason)
        if not fault and observation.reason in ("observation_timeout", "target_reobserved"):
            self.submit_task(dict(command="RESUME", task_id=request["task_id"],
                                  command_id=uuid.uuid4().hex))

    def _sync_rescue_navigation(self, task):
        if not task or task["kind"] != "START" or task["state"] != "running":
            return
        state = self.rescue_mission.state
        nav_state = self.nav.state
        exploration = self.exploration_state.get("state")
        if exploration in ("paused", "cancelled"):
            if state != "paused":
                self.rescue_mission.pause("exploration_paused")
            self._set_exploration("paused", self.exploration_state["message"])
            self.ledger.transition(task["task_id"], "paused", "exploration_paused")
            return
        if exploration in ("completed", "failed", "blocked", "stuck"):
            self._cancel_external_goal()
            self.nav.cancel("探索等待可执行路线")
            self.safety.clear_nav()
            self._set_exploration("active", "保持探索，停车等待新观测")
            self._exploration_retry_at = time.monotonic() + 3.
            return
        if state in ("perceiving", "recovering") and nav_state in ("following", "aligning"):
            goal = self.nav.snapshot().goal
            if goal:
                self.rescue_mission.select_goal(goal)
        elif state == "navigating" and nav_state == "arrived":
            self.rescue_mission.navigation_result(arrived=True)
        elif state == "navigating" and nav_state in ("blocked", "stuck", "failed", "cancelled"):
            self.rescue_mission.navigation_result(arrived=False, failure=nav_state, continue_search=True)

    def task_snapshot(self):
        return dict(self.ledger.snapshot(), location="onboard", shadow=not self.motion_output_enabled,
                    motion_output_enabled=self.motion_output_enabled, last_stop=dict(self.last_stop),
                    stage_observer=dict(self.stage_observer),
                    last_reobserve=self.last_reobserve,
                    rescue=self.rescue_mission.snapshot(),
                    race=(self._race_mission.snapshot()
                          if getattr(self, "_race_mission", None) is not None else None),
                    victim_tracks=self.victim_tracker.snapshot(),
                    rescue_target_records=self.ledger.target_records(),
                    vision_worker=dict(pending=len(self._pending_detections),
                        dropped=self._vision_dropped, errors=self._vision_errors,
                        isolated_from_navigation_tick=True))

    def latency_snapshot(self):
        with self._mission_lock:
            rows = list(self._latency)
        compute = sorted(row["compute_s"] for row in rows)
        intervals = sorted(row["interval_s"] for row in rows if row["interval_s"] is not None)
        def percentile(values, fraction):
            return values[min(len(values) - 1, int((len(values) - 1) * fraction))] if values else None
        return dict(samples=len(rows), compute_p50_s=percentile(compute, .5),
                    compute_p95_s=percentile(compute, .95), interval_p95_s=percentile(intervals, .95),
                    rows=rows, motion_output_enabled=self.motion_output_enabled,
                    semantics="robot monotonic control-loop timing")

    def _motion_state(self, task, fault=""):
        """阶段 5 派生状态：只读，不参与任何门禁或输出决定。"""
        if self.safety.estop:
            return "ESTOP"
        if fault == "execution_control_lost":
            return "RECOVERY_REQUIRED"
        stop = self.last_stop or {}
        if stop.get("stop_id") and not stop.get("sdk_stop_confirmed"):
            return "STOPPING"
        if fault in ("teb_suggestion_stale", "teb_goal_rejected"):
            return "TEB_BLOCKED"
        running = bool(task and task.get("state") == "running")
        exploring = running and task.get("kind") == "START"
        if exploring and (self._frontier_retry.goal is not None
                          or self.nav.state in ("blocked", "failed")):
            return "FRONTIER_RESELECTING"
        if fault:
            return "DEGRADED"
        if stop.get("stop_id") and stop.get("sdk_stop_confirmed"):
            return "STOP_CONFIRMED"
        return "RUNNING" if running else "IDLE"

    def _planner_feedback(self, task=None):
        """阶段 5 统一反馈块：请求/下发/实测/停车确认的同一时钟域快照。"""
        task = self.ledger.task() if task is None else task
        decision = self.safety.last_decision
        transport = self.transport
        candidate = dict(getattr(transport, "candidate", {}) or {})
        sent = dict(getattr(transport, "last_sent", {}) or {})
        with self._lock:
            frame = self.frame
        measured_linear = measured_angular = None
        if frame is not None:
            try:
                # Frame.velocity_body 是 [vx, vy, vz]（线速度，机体系）；
                # 它没有角速度分量，角速度不是 velocity_body[1]（那是横移）。
                # 如实报 None，等执行反馈协议携带 yaw rate 再填。
                measured_linear = float(frame.velocity_body[0])
            except (TypeError, ValueError, IndexError):
                pass
        stop = self.last_stop or {}
        response = self.last_task_response or {}
        request = (task or {}).get("request") or {}
        fault = getattr(self, "_last_fault", "")
        source = getattr(self, "external_source", None)
        source_status = source.status() if source is not None else {}
        mode = ("probe" if self._exploration_probe is not None
                else "start_escape" if self._start_escape is not None else "goal")
        return dict(
            command_id=request.get("command_id") or response.get("command_id"),
            task_id=(task or {}).get("task_id"),
            goal_id=self._planner_goal_id,
            source=decision.source,
            suggestion_source=("teb" if self.motion_output_enabled else "shadow_eval"),
            backend=("teb" if self.motion_output_enabled else "shadow_eval"),
            mode=mode,
            created_monotonic_s=candidate.get("created_monotonic_s"),
            expires_monotonic_s=candidate.get("valid_until_monotonic_s"),
            requested_linear_m_s=decision.linear_m_s,
            requested_angular_rad_s=decision.angular_rad_s,
            sent_linear_m_s=sent.get("linear_m_s"),
            sent_angular_rad_s=sent.get("angular_rad_s"),
            measured_linear_m_s=measured_linear,
            measured_angular_rad_s=measured_angular,
            pose_map=self.map_pose(),
            stagnation=self._stagnation_summary(),
            teb=dict(linear_m_s=source_status.get("linear_m_s"),
                     angular_rad_s=source_status.get("angular_rad_s"),
                     age_s=source_status.get("age_s"),
                     goal_id=source_status.get("goal_id"),
                     last_goal_age_s=source_status.get("last_goal_age_s"),
                     waiting=source_status.get("waiting"),
                     result_pending=source_status.get("result_pending"),
                     result_grace_remaining_s=source_status.get(
                         "result_grace_remaining_s"),
                     adapter=source_status.get("last_status")),
            stop_confirmed=bool(stop.get("sdk_stop_confirmed")),
            zero_reason=decision.zero_reason or candidate.get("zero_reason") or "",
            state=self._motion_state(task, fault),
            fault=fault,
        )

    def _motion_chain(self, task=None):
        """建议→安全裁决→桥下发→实测位姿的同一时钟域快照（只读）。"""
        task = self.ledger.task() if task is None else task
        source = getattr(self, "external_source", None)
        decision = self.safety.last_decision
        sent = dict(getattr(self.transport, "last_sent", {}) or {})
        adapter = source.status() if source is not None else {}
        with self._lock:
            frame = self.frame
        pose = self.map_pose()
        armed = None
        if isinstance(self.transport, OnboardExecutionTransport):
            try:
                armed = bool(self.transport.bridge_armed(self._link_status()))
            except Exception:  # noqa: BLE001 - diagnosis must never gate motion
                armed = None
        return dict(
            task_id=(task or {}).get("task_id"),
            task_kind=(task or {}).get("kind"),
            task_state=(task or {}).get("state"),
            goal_id=self._planner_goal_id,
            mode=("probe" if self._exploration_probe is not None
                  else "start_escape" if self._start_escape is not None else "goal"),
            teb=dict(linear_m_s=adapter.get("linear_m_s"),
                     angular_rad_s=adapter.get("angular_rad_s"),
                     age_s=adapter.get("age_s"),
                     goal_id=adapter.get("goal_id"),
                     last_seq=adapter.get("last_seq"),
                     last_goal_age_s=adapter.get("last_goal_age_s"),
                     adapter=adapter.get("last_status")),
            safety=dict(linear_m_s=getattr(decision, "linear_m_s", None),
                        angular_rad_s=getattr(decision, "angular_rad_s", None),
                        zero_reason=getattr(decision, "zero_reason", "")),
            bridge=dict(last_sent=sent, last_stop=dict(self.last_stop or {}),
                        armed=armed),
            pose=dict(map=pose,
                      body=(list(frame.position) if frame is not None else None),
                      yaw_deg=(frame.yaw_deg if frame is not None else None)),
        )

    def _tick_stagnation(self, now, link_status=None):
        """Log sustained TEB requests and stop on confirmed execution without progress."""
        if not self.motion_output_enabled:
            self._reset_stagnation()
            return
        task = self.ledger.task()
        source = getattr(self, "external_source", None)
        cfg = self.config.get("teb_motion") or {}
        threshold = float(cfg.get("stagnation_s", 5.0))
        disp = float(cfg.get("stagnation_disp_m", 0.05))
        if (threshold <= 0 or disp <= 0 or not task or task["state"] != "running"
                or task["kind"] not in ("GOTO", "START", "RACE")
                or self._planner_goal_id is None or source is None):
            self._reset_stagnation()
            return
        status = source.status()
        age = status.get("age_s")
        fresh = (age is not None and 0 <= float(age) <= float(getattr(source, "fresh_s", 0.2))
                 and status.get("goal_id") == self._planner_goal_id)
        moving = fresh and (
            abs(float(status.get("linear_m_s") or 0.0)) >= 0.02
            or abs(float(status.get("angular_rad_s") or 0.0)) >= 0.05)
        adapter = status.get("last_status") or {}
        active_goal = (not self._last_fault
                     and self.nav.state in ("following", "aligning")
                     and status.get("goal_id") == self._planner_goal_id
                     and adapter.get("goal_id") == self._planner_goal_id
                     and adapter.get("state") in ("ACTIVE", "STATUS_ACTIVE")
                     and not status.get("result_pending"))
        exploring = active_goal and task["kind"] == "START"
        execution = (link_status or {}).get("execution") or {}
        sent = execution.get("sent") or []
        received = execution.get("received_monotonic_s")
        low_forward = (active_goal and fresh and task["kind"] in ("GOTO", "START")
                       and self.nav.state == "following" and self._after_turn_goal is None
                       and self.safety.last_decision.source == "nav"
                       and not self.safety.last_decision.zero_reason
                       and 0 < float(status.get("linear_m_s") or 0.) < .5
                       and len(sent) == 2 and 0 < sent[0] < .5
                       and received is not None and 0 <= now - received <= .3)
        pose = self.map_pose()
        if pose is None or not (moving or exploring or low_forward):
            self._reset_stagnation()
            return
        if self._stagnation_goal_id != self._planner_goal_id:
            self._reset_stagnation()
            self._stagnation_goal_id = self._planner_goal_id
        if low_forward:
            if self._low_forward_since is None:
                self._low_forward_since = now
        else:
            self._low_forward_since = None
        yaw = float(pose[2]) if len(pose) > 2 else 0.0
        if self._stagnation_since is None:
            self._stagnation_since = now
            self._stagnation_pose = (float(pose[0]), float(pose[1]), yaw)
            self._stagnation_moved_m = 0.0
            return
        moved = math.hypot(float(pose[0]) - self._stagnation_pose[0],
                           float(pose[1]) - self._stagnation_pose[1])
        turned = abs(wrap_deg(yaw - self._stagnation_pose[2]))
        self._stagnation_moved_m = max(self._stagnation_moved_m, moved)
        if moved >= disp or turned >= 10.0:
            self._stagnation_since = now
            self._stagnation_bridge_since = None
            self._stagnation_pose = (float(pose[0]), float(pose[1]), yaw)
            self._stagnation_moved_m = 0.0
            return
        if (low_forward and now - max(self._low_forward_since, self._stagnation_since) >= threshold):
            goal = self.nav.snapshot().goal
            if goal and math.hypot(goal[0] - pose[0], goal[1] - pose[1]) > float(
                    self.config.get("nav.tolerance_m", .30)):
                message = "持续低速前进但没有位姿进展"
                self.add_event("warn", "teb_low_speed_stall", message, goal_id=self._planner_goal_id,
                               sent_m_s=sent[0], requested_m_s=status["linear_m_s"], moved_m=moved)
                if exploring:
                    self._cancel_external_goal()
                    self.safety.clear_nav()
                    self.nav.finish("blocked", message + "，重新选择路线")
                elif self._oscillation_retried_task != task["task_id"]:
                    self._queue_goto_retry(task, now, message + "，重新规划")
                else:
                    self._halt(message + "，重试后仍受阻", "paused")
                self._reset_stagnation()
                return
        stop_after = float(cfg.get("stagnation_stop_s", 15.0))
        if not self._bridge_motion_confirmed(now):
            self._stagnation_bridge_since = None
        elif self._stagnation_bridge_since is None:
            self._stagnation_bridge_since = now
        bridge_duration = (0.0 if self._stagnation_bridge_since is None
                           else now - self._stagnation_bridge_since)
        if stop_after > 0 and bridge_duration >= stop_after:
            chain = self._motion_chain(task)
            self.add_event(
                "warn", "teb_no_motion_stop",
                "桥持续接收非零导航命令但底盘 %.1f s 无位姿进展，停车并暂停任务" %
                bridge_duration,
                for_s=round(bridge_duration, 3),
                chain=chain)
            self._halt("teb_no_motion", "paused")
            self._reset_stagnation()
            return
        if (exploring and stop_after > 0 and now - self._stagnation_since >= stop_after
                and self._stagnation_bridge_since is None):
            # Zero or intermittent suggestions can leave an ACTIVE action waiting
            # forever. Return it to the existing blocked-frontier retry policy.
            self.add_event("warn", "teb_exploration_no_progress",
                           "探索目标长时间没有位姿进展，已取消该目标并重新规划",
                           goal_id=self._planner_goal_id,
                           for_s=round(now - self._stagnation_since, 3))
            self._cancel_external_goal()
            self.safety.clear_nav()
            self.nav.finish("blocked", "探索目标无进展，重新规划")
            self._reset_stagnation()
            return
        if not moving or now - self._stagnation_since < threshold:
            return
        if now - self._last_stagnation_event < threshold:
            return
        self._last_stagnation_event = now
        goal = self.nav.snapshot().goal
        remaining = math.hypot(goal[0] - pose[0], goal[1] - pose[1]) if goal else None
        self.add_event(
            "warn", "teb_stagnation",
            "TEB 当前建议非零，但 %.1f s 内实测位移 < %.2f m" % (
                now - self._stagnation_since, disp)
            + ("，距目标 %.2f m" % remaining if remaining is not None else ""),
            for_s=round(now - self._stagnation_since, 3),
            moved_m=round(moved, 3),
            chain=self._motion_chain(task))

    def _reset_stagnation(self):
        self._stagnation_since = None
        self._low_forward_since = None
        self._stagnation_goal_id = None
        self._stagnation_bridge_since = None
        self._stagnation_pose = None
        self._stagnation_moved_m = 0.0

    def _bridge_motion_confirmed(self, now):
        decision = self.safety.last_decision
        sent = getattr(self.transport, "last_sent", None) or {}
        stamp = sent.get("created_monotonic_s")
        return (
            decision.source == "nav"
            and not decision.zero_reason
            and stamp is not None
            and self._stagnation_since <= stamp
            and 0 <= now - stamp <= 0.5
            and (abs(sent.get("linear_m_s", 0.0)) >= 0.02
                 or abs(sent.get("angular_rad_s", 0.0)) >= 0.05)
        )

    def _stagnation_summary(self, now=None):
        now = time.monotonic() if now is None else now
        active = self._stagnation_since is not None
        cfg = self.config.get("teb_motion") or {}
        return dict(active=active,
                    for_s=(round(now - self._stagnation_since, 3) if active else None),
                    moved_m=round(self._stagnation_moved_m, 3),
                    threshold_s=float(cfg.get("stagnation_s", 5.0)),
                    disp_m=float(cfg.get("stagnation_disp_m", 0.05)))

    def _note_motion_state(self, fault):
        state = self._motion_state(self.ledger.task(), fault)
        if state != getattr(self, "_last_motion_state", None):
            self._last_motion_state = state
            label = (
                "运动状态：%s（%s）" % (state, self._fault_message(fault))
                if state == "DEGRADED" and fault else "运动状态：%s" % state
            )
            self.add_event("info", "motion_state", label,
                           state=state, fault=fault or "")

    def snapshot(self, now=None):
        result = ControlNode.snapshot(self, now)
        if self.map_pose() is None:
            result["pose"] = None
            result["map_pose"] = None
        result["onboard"] = dict(self.task_snapshot(), candidate=dict(getattr(self.transport, "candidate", {})),
                                  control_samples=self._latency[-10:])
        result["onboard_tasks"] = self.ledger.snapshot()
        result["runtime"] = dict(location="onboard", shadow=not self.motion_output_enabled,
                                 motion_output_enabled=self.motion_output_enabled,
                                 map_clear_block_reason=self._map_clear_block_reason())
        # Echo the effective first-motion profile so field tools can size
        # goals before submitting them; the runtime still enforces it.
        result["first_motion"] = dict(self.config.get("first_motion") or {},
                                      active=self._first_motion_profile() is not None)
        result["race"] = (self._race_mission.snapshot()
                          if getattr(self, "_race_mission", None) is not None else None)
        source = getattr(self, "external_source", None)
        source_status = source.status() if source is not None else None
        result["external_planner"] = source_status
        if self.motion_output_enabled:
            plan = getattr(source, "global_plan", None)
            result["nav"]["global_plan"] = plan() if plan is not None else None
            result["nav"]["path_source"] = "python_preview"
        task = self.ledger.task() or {}
        exploring = task.get("kind") == "START"
        result["motion_source"] = "teb" if self.motion_output_enabled else "shadow_eval"
        result["navigation"] = dict(
            backend="teb" if self.motion_output_enabled else "shadow_eval",
            goal_selector=("unified_frontier_v1" if exploring else "operator"),
            exploration_selector=result["exploration"]["algorithm"],
            goal_id=self._planner_goal_id,
            mode=("probe" if self._exploration_probe is not None
                  else "start_escape" if self._start_escape is not None else "goal"),
            # 预览线仍是前沿选点用的 A* 代价路径；实际行走路径由 move_base/TEB 生成。
            preview_source="custom_frontier_astar",
            backend_state=source_status)
        result["planner_feedback"] = self._planner_feedback()
        status = self._link_status()
        bridge_armed = False
        owns_control = False
        if isinstance(self.transport, OnboardExecutionTransport):
            owns_control = self.transport.owns_control()
            bridge_armed = self.transport.bridge_armed(status)
        result["runtime"]["readiness"] = derive_readiness(
            status, "execute" if self.motion_output_enabled else "shadow",
            bridge_armed=bridge_armed, owns_control=owns_control,
            operator_stale=self._operator_stale(time.monotonic()),
            posture_active=self.safety.posture_active, estop=self.safety.estop)
        return result

    def shutdown(self):
        source = getattr(self, "external_source", None)
        if source is not None:
            source.close()
        if self._planner_pool is not None:
            self._planner_pool.shutdown(wait=False, cancel_futures=True)
        with self._detection_ready:
            self._vision_stopping = True
            self._detection_ready.notify_all()
        self._vision_thread.join(timeout=2.)
        self.competition_reporter.shutdown()
        super().shutdown()
