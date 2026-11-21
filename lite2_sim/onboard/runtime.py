"""Onboard mission adapter using the original Host navigation and SafetyCore."""
from __future__ import annotations

import copy
import math
import os
from collections import deque
import threading
import time
import uuid

from host_ui.app.config import Config
from host_ui.app.node import HostNode

from .missions import MissionLedger, TERMINAL_STATES
from .transport import OnboardExecutionTransport, ShadowRosTransport, finite_payload
from .recorder import AsyncRecorder
from .rescue_observation import StationaryObservation
from navigation_core.race_stages import RaceStageManager
from navigation_core.rescue import RescueMission, RescueTargetTracker


class OnboardNode(HostNode):
    """Run the shared planner with diagnostic output and optional local bridge execution."""

    runtime_location = "onboard"
    motion_output_enabled = False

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
        self.control_socket = control_socket
        self.motion_output_enabled = control_socket is not None
        self.last_stop = {}
        super().__init__(config)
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
            settings.update(socket_path=self.socket_path, limits=self.config.get("limits"),
                            require_obstacle_guard=
                                os.environ.get("LITE2_REQUIRE_OBSTACLE_GUARD", "1") != "0")
            if self.motion_output_enabled:
                transport = OnboardExecutionTransport(settings, self._callbacks, self.control_socket)
                transport.authorization = self._can_execute_navigation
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
        return bool((status.get("map_health") or {}).get("valid"))

    def _fault(self, now):
        if self._operator_stale(now):
            return "operator_link_timeout"
        if not isinstance(self.transport, ShadowRosTransport):
            return "local_ingress_unavailable"
        return self.transport.input_fault()

    def _operator_stale(self, now):
        # First real deployment always stops on monitor/task-channel loss.
        timeout = float(self.config.get("safety.nav_operator_timeout_s", 2.5))
        return ((self.motion_output_enabled and self.operator_id is None)
                or self.last_operator_activity <= 0 or not 0 <= now - self.last_operator_activity <= timeout)

    def _can_execute_navigation(self):
        task = self.ledger.task()
        return (task is not None and task["kind"] == "GOTO" and task["state"] == "running"
                and not self.safety.estop and not self._operator_stale(time.monotonic()))

    def arm(self):
        if not self.motion_output_enabled:
            return False, "当前为机载影子验收，执行授权尚未开放"
        with self._mission_lock:
            if self._operator_stale(time.monotonic()):
                return False, "需要在线操作者"
            fault = self._preflight_fault(require_armed=False)
            if fault:
                return False, fault
            result = self.transport.arm()
            if result[0]:
                self.last_stop = {}
            return result

    def posture(self, action):
        if action not in ("stand", "lie"):
            return False, "姿态动作必须是 stand 或 lie"
        setter = getattr(self.transport, "set_posture", None)
        if not callable(setter):
            return False, "机载影子服务没有姿态执行接口"
        if self.safety.estop:
            return False, "急停锁存中，先复位急停"
        return setter(action)

    def disarm(self):
        return self.stop_all("操作者解除执行授权")

    def set_teleop(self, linear, angular, deadman):
        self.stop_all("操作者请求接管，任务暂停")
        return False, "人工运动由现场遥控端操作"

    def _halt(self, reason, task_state="paused"):
        if reason != "rescue_observation" and self._active_observation:
            self._finish_observation("interrupted:" + reason)
        # Base methods avoid recursively submitting another command to the ledger.
        HostNode.stop_all(self, reason)
        self.nav.cancel(reason)
        self.safety.clear_nav()
        task = self.ledger.task()
        live = isinstance(self.transport, OnboardExecutionTransport)
        pending_stop = self.last_stop.get("stop_id") if live and not self.transport.owns_control() else None
        stop_accepted = self.transport.revoke() if live else False
        self.transport.send_velocity(0., 0.)
        stop_scope = "shadow_candidate_only"
        if self.motion_output_enabled:
            stop_scope = "local_bridge" if stop_accepted else "unconfirmed"
        if not pending_stop:
            self.last_stop = dict(reason=reason, issued_monotonic_s=time.monotonic(),
                candidate_zero=True, sdk_stop_confirmed=False,
                acknowledgement_scope=stop_scope, bridge_stop_accepted=stop_accepted,
                stop_id=self.transport.last_stop_id if stop_accepted else None,
                motion_output_enabled=self.motion_output_enabled)
        if task:
            if task_state == "paused" and task["kind"] == "START":
                self._set_exploration("paused", reason)
                if self.rescue_mission.state not in ("paused", "completed", "failed", "cancelled", "idle"):
                    self.rescue_mission.pause(reason)
            elif task_state == "cancelled" and task["kind"] == "START":
                if self.rescue_mission.state not in ("completed", "failed", "cancelled", "idle"):
                    self.rescue_mission.cancel(reason)
            elif task_state == "failed" and task["kind"] == "START":
                if self.rescue_mission.state not in ("completed", "failed", "cancelled", "idle"):
                    self.rescue_mission.fail(reason)
            self.ledger.transition(task["task_id"], task_state, reason)

    def submit_task(self, payload):
        if not isinstance(payload, dict):
            return {"ok": False, "message": "任务指令必须为对象"}
        request = copy.deepcopy(payload)
        request["command"] = str(request.get("command", "")).upper()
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
        if self.motion_output_enabled and command == "START":
            return {"ok": False, "message": "实机执行入口当前仅支持点目标 GOTO", "state": "rejected"}
        if command in ("START", "GOTO"):
            if task is not None:
                same = task["kind"] == command and all(task["request"].get(key) == request.get(key)
                    for key in ("x", "y", "yaw_deg"))
                return {"ok": same, "message": "任务已存在" if same else "task_id 已用于其他任务",
                        "state": task["state"], "duplicate": same}
            if active:
                return {"ok": False, "message": "请先暂停或取消当前任务", "state": "rejected"}
            fault = self._preflight_fault()
            if fault:
                self.ledger.put_task(task_id, command, request, "rejected", fault)
                return {"ok": False, "message": fault, "state": "rejected"}
            self.ledger.put_task(task_id, command, request, "accepted")
            if command == "START":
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
            if command == "START" and not ok:
                self.rescue_mission.fail(message)
            self.ledger.transition(task_id, "running" if ok else "failed", "" if ok else message)
            response = {"ok": ok, "message": message, "state": "running" if ok else "failed",
                        "motion_output_enabled": self.motion_output_enabled, "shadow": not self.motion_output_enabled}
            if not ok and self.motion_output_enabled:
                self._halt("planning_rejected", "failed")
            if command == "GOTO" and message == "shared_core:start_blocked":
                response["start_diagnosis"] = self.nav.last_start_diagnosis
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
                return {"ok": False, "message": fault, "state": "paused"}
            if task["kind"] == "START" and self.rescue_mission.state == "paused":
                self.rescue_mission.resume()
            ok, message = self._start_task(task["kind"], task["request"])
            self.ledger.transition(task_id, "running" if ok else "paused", "" if ok else message)
            return {"ok": ok, "message": message, "state": "running" if ok else "paused"}
        return {"ok": False, "message": "不支持的任务命令", "state": "rejected"}

    def _preflight_fault(self, require_armed=True):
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
        if kind == "START":
            return HostNode.start_exploration(self)
        try:
            goal = tuple(float(request[key]) for key in ("x", "y"))
            yaw = request.get("yaw_deg")
            if yaw is not None:
                yaw = float(yaw)
            if not all(math.isfinite(value) for value in goal) or (yaw is not None and not math.isfinite(yaw)):
                raise ValueError("nonfinite_goal")
        except (KeyError, TypeError, ValueError):
            return False, "目标坐标必须是有限数值"
        return HostNode.set_goal(self, goal[0], goal[1], yaw)

    def _exploration_tick(self, now, pose, link_up, status):
        task = self.ledger.task()
        if task and task["kind"] == "START" and task["state"] == "paused":
            return
        return HostNode._exploration_tick(self, now, pose, link_up, status)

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

    def set_operator(self, client_id):
        if not self.motion_output_enabled:
            return super().set_operator(client_id)
        with self._mission_lock:
            if self.operator_id is not None and self.operator_id != client_id:
                self.stop_all("操控者已变更，需重新使能")
            return super().set_operator(client_id)

    def stop_all(self, reason="操作者立即停车"):
        # HostNode may call this while initializing/shutting down its transport.
        if not hasattr(self, "ledger"):
            return HostNode.stop_all(self, reason)
        with self._mission_lock:
            self._halt(reason, "paused")
        return True, "已撤销任务并请求零速，等待实机停车反馈"

    def tick(self, now=None):
        now = time.monotonic() if now is None else now
        started = time.perf_counter()
        with self._mission_lock:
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
            fault = self._fault(now)
            has_live_lease = (isinstance(self.transport, OnboardExecutionTransport)
                              and self.transport.owns_control())
            if (not fault and self.motion_output_enabled and task and task["state"] == "running"
                    and not self.transport.bridge_armed()):
                fault = "execution_control_lost"
            if fault and (has_live_lease or (task and task["state"] in ("accepted", "running"))):
                self._halt(fault, "paused")
            if fault:
                self.safety.release_teleop()
                self.safety.clear_nav()
            self._tick_observation(now, fault)
            if task and task["state"] in ("running", "paused") and self._vision_clock_anchor:
                source_stamp, captured_at = self._vision_clock_anchor
                for event in self.victim_tracker.expire(source_stamp + max(0., now - captured_at)):
                    self.rescue_mission.handle_target_event(event)
                    self.recorder.write_event(dict(level="info", code="victim_TargetLost", **event))
            try:
                result = HostNode.tick(self, now)
            except Exception:
                self._halt("controller_exception", "failed")
                raise
            task = self.ledger.task()
            self._update_stage_observer(now, task)
            self._sync_rescue_navigation(task)
            task = self.ledger.task()
            if task and task["state"] == "running":
                state = (self.exploration_state.get("state") if task["kind"] == "START" else self.nav.state)
                if state in ("completed", "arrived"):
                    self.ledger.transition(task["task_id"], "succeeded", state)
                    if self.motion_output_enabled:
                        self._halt("goal_reached", "succeeded")
                elif state in ("failed", "blocked", "stuck", "cancelled"):
                    self.ledger.transition(task["task_id"], "failed", state)
                    if self.motion_output_enabled:
                        self._halt(state, "failed")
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
                transport.publish_diagnostic("navigation_status", finite_payload(status))
                transport.publish_diagnostic("navigation_path", dict(
                    frame_id=grid.name if grid is not None else "map",
                    points=self.plan_preview()))
            return result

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
        if exploration == "completed":
            if state != "completed":
                self.rescue_mission.complete("no_reachable_frontiers")
            return
        if exploration in ("failed", "blocked", "stuck", "cancelled"):
            self._halt(exploration, "failed")
            return
        if state in ("perceiving", "recovering") and nav_state in ("following", "aligning"):
            goal = self.nav.snapshot().goal
            if goal:
                self.rescue_mission.select_goal(goal)
        elif state == "navigating" and nav_state == "arrived":
            self.rescue_mission.navigation_result(arrived=True)
        elif state == "navigating" and nav_state in ("blocked", "stuck", "failed"):
            self.rescue_mission.navigation_result(arrived=False, failure=nav_state)
            if self.rescue_mission.state == "failed":
                self._halt("navigation_retries_exhausted", "failed")

    def task_snapshot(self):
        return dict(self.ledger.snapshot(), location="onboard", shadow=not self.motion_output_enabled,
                    motion_output_enabled=self.motion_output_enabled, last_stop=dict(self.last_stop),
                    stage_observer=dict(self.stage_observer),
                    last_reobserve=self.last_reobserve,
                    rescue=self.rescue_mission.snapshot(),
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

    def snapshot(self, now=None):
        result = HostNode.snapshot(self, now)
        if self.map_pose() is None:
            result["pose"] = None
            result["map_pose"] = None
        result["onboard"] = dict(self.task_snapshot(), candidate=dict(getattr(self.transport, "candidate", {})),
                                  control_samples=self._latency[-10:])
        result["onboard_tasks"] = self.ledger.snapshot()
        result["runtime"] = dict(location="onboard", shadow=not self.motion_output_enabled,
                                 motion_output_enabled=self.motion_output_enabled)
        return result

    def shutdown(self):
        with self._detection_ready:
            self._vision_stopping = True
            self._detection_ready.notify_all()
        self._vision_thread.join(timeout=2.)
        super().shutdown()
