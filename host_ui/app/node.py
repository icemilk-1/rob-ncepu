"""上位机节点：把传输层、安全闸门、导航、地图与录制串起来。

``HostNode`` 不依赖 FastAPI，可被单元测试直接驱动（手动调用 ``tick``）。
Web 服务在 asyncio 里以 25 Hz 调 :meth:`HostNode.tick`，以 20 Hz 调
:meth:`HostNode.snapshot` 广播；传输层回调从自己的线程进入，内部加锁。
"""
from __future__ import annotations

import json
import hashlib
import math
import threading
import time
import uuid
import copy
from pathlib import Path
from typing import Any

from .config import Config
from .explore import ExplorationPlanner, create_exploration_planner
from .exploration_completion import CompletionEvidence
from .nav import PointNavigator
from .navigation_backend import LocalNavigationBackend, NavigationBackend
from .exploration_control import EXPLORATION_PLAN_PENDING, ExplorationControl
from .mapping_control import MappingControl
from .paths import data_root, resolve_path
from .operator_lease import OperatorLease
from .posture_control import PostureControl
from .recording_control import RecordingControl, TickRecordContext
from .safety_gate import SafetyGate
from .telemetry import Telemetry
from .recorder import Recorder
from .state import EventLog, RateMeter, SafetyCore, TrailTracker, transform_pose
from .transports import (KINDS, NullTransport, Transport, TransportCallbacks,
                         available_kinds, create_transport)
from .transports.base import TransportError
from .build_identity import source_fingerprint
from .types import Frame, GridMap, wrap_deg

REPO_ROOT = data_root()
HOST_UI_VERSION = "1.4.1"


def _resolve_path(value: str | Path | None) -> Path | None:
    """相对路径按仓库根目录解析，避免受启动目录影响。"""
    return resolve_path(value, REPO_ROOT)


class ControlNode:
    """Shared control loop and state for one robot."""

    complete_exploration_on_map_closure = True
    # Capability defaults for the host/shadow runtime; OnboardNode overrides
    # both. Collaborators must read these instead of assuming a subclass.
    runtime_location = "host"
    motion_output_enabled = False

    def __init__(self, config: Config) -> None:
        self.config = config
        self._lock = threading.RLock()
        self._connection_lock = threading.RLock()
        self.started_at = time.monotonic()
        self._last_control_tick_time = None
        self.safety = SafetyCore(config.get("limits"), config.get("safety"), config.get("nav"))
        self.nav = PointNavigator(self._navigation_config(), config.get("limits"))
        self._nav_backend: NavigationBackend = LocalNavigationBackend()
        from navigation_core import pure_pursuit as pursuit_module
        self.navigation_source_identity = {
            "controller": "pure_pursuit",
            "shared_core_sha256": hashlib.sha256(
                Path(pursuit_module.__file__).read_bytes()).hexdigest(),
            "host_adapter_sha256": hashlib.sha256(Path(__file__).with_name("nav.py").read_bytes()).hexdigest(),
            "model_sha256": None,
        }
        self.events = EventLog()
        self.recorder = Recorder(_resolve_path(config.get("record.dir")))
        self.control_rate = RateMeter()
        self.broadcast_rate = RateMeter()
        self.frame_rate = RateMeter()

        self.frame: Frame | None = None
        self.frame_count = 0
        self.last_frame_wall = 0.0
        # 地图、预编码缓存与建图线程（Phase 1 起由 MappingControl 持有）
        self._mapping = MappingControl(self)
        self.scan: list[tuple[float, float]] = []
        self.scan_stamp = 0.0
        self.trail = TrailTracker()
        self.link_kind = str(config.get("link.kind", "mock"))
        self.link_options: dict = dict(config.get("link.options") or {})
        self.link_started_at = 0.0
        self.link_error = ""
        self.clients = 0
        self._last_nav_state = "idle"
        # 外部规划器（TEB）速度出口：适配器由 OnboardNode 在 execute 模式
        # 按配置创建；这里只持有引用与诊断状态。
        self._nav_message_time = 0.0
        self._last_mode: int | None = None
        self._takeover_reported = False
        self._state_missing_reported = False
        # 录制启停与 tick 行（Phase 1 起由 RecordingControl 持有）
        self._recording = RecordingControl(self)
        # 遥测快照（Phase 1 起由 Telemetry 持有）
        self._telemetry = Telemetry(self)
        self._closed = False
        self._boot_message = ""
        # 操作权 / 操作者心跳（Phase 1 起由 OperatorLease 持有，HostNode 保留同名属性）
        self._operator = OperatorLease(self)
        # 姿态切换状态机（Phase 1 起由 PostureControl 持有，HostNode 保留同名属性）
        self._posture = PostureControl(self)
        # 使能/解除/急停与恢复取消（Phase 1 起由 SafetyGate 持有）
        self._safety_gate = SafetyGate(self)
        self.version = HOST_UI_VERSION
        self.build_identity = source_fingerprint()
        self.robot_version = ""
        # 自主探索（前沿探索建图）：只负责选目标，速度仍由 nav + SafetyCore 下发
        explore_cfg = self._explorer_config(self.config)
        self.explorer = create_exploration_planner(explore_cfg)
        # 探索状态容器（Phase 1 起由 ExplorationControl 持有；tick 编排仍在 Host）
        self._exploration_ctl = ExplorationControl(self)
        self._exploration_preview: list[list[float]] = []
        self._exploration_preview_time = 0.0
        self.navigation_shadow: dict = {}
        self._shadow_lock = threading.Lock()
        self._exploration_goal: tuple[float, float] | None = None
        self._exploration_failures = 0
        self._exploration_retry_at = 0.0
        self._exploration_observe_until = 0.0
        self._exploration_fault_since: float | None = None
        self._exploration_wait_started: float | None = None
        self._exploration_wait_signature = None
        self._exploration_wait_message = ""
        self._completion_evidence = CompletionEvidence()
        self._exploration_last_arrival_pose = None
        self._exploration_no_progress_arrivals = 0
        self._start_clearance_revision = None
        self._start_clearance_attempts = 0
        self._start_escape: dict | None = None
        self._start_escape_attempts = 0

        callbacks = TransportCallbacks(
            on_frame=self._on_frame,
            on_event=self._on_event,
            on_map=self._on_map,
            on_scan=self._on_scan,
        )
        self._transport_token = None
        self._callbacks = callbacks
        self.transport: Transport = NullTransport(None, callbacks)
        # v4：先把 limits（含加速度）推给执行传输，再允许 arm/发速度。
        self._refresh_motion_config()

        self.add_event("info", "host_start",
                       f"上位机启动，链路={self.link_kind}，配置={config.path or '默认'}")
        if config.warnings:
            for warning in config.warnings:
                self.add_event("warn", "config_normalized", warning)
        self._load_initial_map()
        if config.get("record.enabled"):
            self.start_recording(prefix="auto")

    # ------------------------------------------------------------------ 事件与回调
    def add_event(self, level: str, code: str, message: str, **detail: Any) -> None:
        event = self.events.add(level, code, message, **detail)
        if self.recorder.active:
            self.recorder.write_event(event)

    def _on_event(self, level: str, code: str, message: str) -> None:
        self.add_event(level, code, message)

    @staticmethod
    def _explorer_config(config):
        explore_cfg = dict(config.get("explore") or {})
        # 膨胀半径与导航保持一致（配置只维护 nav.inflate_m 一份）
        explore_cfg.setdefault("inflate_m", (config.get("nav") or {}).get("inflate_m", 0.45))
        if (explore_cfg.get("shared_core_enabled", False) or
                explore_cfg.get("exploration_controller") == "sim_ported"):
            explore_cfg["inflate_m"] = config.get("nav.inflate_m", 0.45)
            explore_cfg["arrival_tolerance_m"] = config.get("nav.tolerance_m", 0.30)
        # 未知区可通行语义跟随 nav 唯一开关，三候选（legacy/shared/sim_ported）
        # 的选点与规划据此统一；未接线前 legacy 选点与 nav 规划语义分裂。
        explore_cfg["allow_unknown"] = bool(config.get("nav.allow_unknown", False))
        return explore_cfg

    def _navigation_config(self) -> dict:
        nav = dict(self.config.get("nav") or {})
        nav["shared_exploration_core_enabled"] = bool(self.config.get("explore.shared_core_enabled", True))
        nav["exploration_controller"] = self.config.get("explore.exploration_controller", "legacy")
        nav["start_inflate_m"] = float(self.config.get("explore.start_inflate_m", 0.0) or 0.0)
        nav["start_exit_m"] = float(self.config.get("explore.start_exit_m", 0.0) or 0.0)
        return nav

    def _on_frame(self, frame: Frame) -> None:
        now = time.monotonic()
        with self._lock:
            self.frame = frame
            self.frame_count += 1
            self.last_frame_wall = time.time()
            self._state_missing_reported = False
            localized = self.map_pose()
            if localized is not None:
                self.trail.update(localized[0], localized[1])
            if self._last_mode is not None and frame.basic != self._last_mode:
                self.add_event("info", "mode_change",
                               f"机器人模式 basic: {self._last_mode} -> {frame.basic}",
                               basic=frame.basic)
            self._last_mode = frame.basic
            # 厂商遥控接管只报一次
            threshold = float(self.config.get("safety.joystick_threshold", 0.03))
            if frame.joystick_active(threshold):
                if not self._takeover_reported:
                    self._takeover_reported = True
                    self.add_event("warn", "joystick_takeover",
                                   "检测到厂商遥控器接管，运动指令已被拦截",
                                   joystick=list(frame.joystick))
            else:
                self._takeover_reported = False
        self.frame_rate.tick(now)

    def _on_map(self, grid: GridMap) -> None:
        self._mapping_control().on_map(grid)

    def _on_scan(self, points: list[tuple[float, float]]) -> None:
        with self._lock:
            self.scan = points[:2000]
            self.scan_stamp = time.monotonic()

    def scan_snapshot(self) -> tuple[list[tuple[float, float]], float]:
        with self._lock:
            return list(self.scan), self.scan_stamp

    def _connection_callbacks(self, token):
        def guarded(callback):
            def deliver(*args):
                with self._lock:
                    if self._transport_token is token:
                        callback(*args)
            return deliver

        return TransportCallbacks(
            on_frame=guarded(self._on_frame),
            on_event=guarded(self._on_event),
            on_map=guarded(self._on_map),
            on_scan=guarded(self._on_scan),
        )

    @property
    def workspace_root(self) -> Path:
        """工作区根目录；运行期读取模块级 ``REPO_ROOT``，测试可据此重定向。"""
        return REPO_ROOT

    # ------------------------------------------------------------------ 地图
    # Phase 1：地图状态、预编码缓存与建图线程归 MappingControl；HostNode 保留
    # 同名可读写属性与门面方法，server / runtime / tick / exploration / 测试的
    # 调用点零改动。
    def _mapping_control(self) -> MappingControl:
        mapping = getattr(self, "_mapping", None)
        if mapping is None:
            mapping = MappingControl(self)
            self._mapping = mapping
        return mapping

    @property
    def map(self) -> GridMap | None:
        return self._mapping_control().grid

    @map.setter
    def map(self, value: GridMap | None) -> None:
        self._mapping_control().grid = value

    @property
    def map_revision(self) -> int:
        return self._mapping_control().revision

    @map_revision.setter
    def map_revision(self, value: int) -> None:
        self._mapping_control().revision = value

    @property
    def _map_session(self) -> int:
        return self._mapping_control().session

    @_map_session.setter
    def _map_session(self, value: int) -> None:
        self._mapping_control().session = value

    @property
    def _map_payload_cache(self) -> dict | None:
        return self._mapping_control().payload_cache

    @_map_payload_cache.setter
    def _map_payload_cache(self, value: dict | None) -> None:
        self._mapping_control().payload_cache = value

    @property
    def _map_message_json(self) -> str | None:
        return self._mapping_control().message_text

    @_map_message_json.setter
    def _map_message_json(self, value: str | None) -> None:
        self._mapping_control().message_text = value

    @property
    def _map_cache_revision(self) -> int:
        return self._mapping_control().cache_revision

    @_map_cache_revision.setter
    def _map_cache_revision(self, value: int) -> None:
        self._mapping_control().cache_revision = value

    @property
    def _mapping_thread(self) -> threading.Thread | None:
        return self._mapping_control().thread

    @_mapping_thread.setter
    def _mapping_thread(self, value: threading.Thread | None) -> None:
        self._mapping_control().thread = value

    @property
    def _mapping_request(self) -> dict:
        return self._mapping_control().request

    @_mapping_request.setter
    def _mapping_request(self, value: dict) -> None:
        self._mapping_control().request = value

    @property
    def _saved_map(self):
        return self._mapping_control().saved

    @_saved_map.setter
    def _saved_map(self, value) -> None:
        self._mapping_control().saved = value

    def _load_initial_map(self) -> None:
        self._mapping_control().load_initial()

    def load_map(self, grid: GridMap, source: str = "手动导入") -> None:
        self._mapping_control().load(grid, source)

    def load_map_file(self, path: str) -> tuple[bool, str]:
        return self._mapping_control().load_file(path)

    def set_map_align(self, align: dict) -> None:
        self._mapping_control().set_align(align)

    def _refresh_map_cache(self) -> None:
        self._mapping_control().refresh_cache()

    def map_payload(self) -> dict | None:
        return self._mapping_control().payload()

    def map_message_json(self) -> str | None:
        return self._mapping_control().message_json()

    def map_describe(self) -> dict | None:
        return self._mapping_control().describe()

    # ------------------------------------------------------------------ 链路管理
    def disconnect(self, reason: str = "手动断开", silent: bool = False) -> None:
        with self._connection_lock:
            self._disconnect(reason, silent)

    def _disconnect(self, reason: str, silent: bool) -> None:
        with self._lock:
            self._transport_token = None
            transport = self.transport
            self.transport = NullTransport(None, self._callbacks)
            self.frame = None
            self.scan = []
            self.scan_stamp = 0.0
        self._posture_cancel.set()
        self.safety.end_posture()
        self.release_operator()
        self.stop_all(f"链路断开：{reason}")
        try:
            transport.stop()
        except Exception as error:
            self.add_event("error", "link_stop_failed", f"停止旧链路失败：{error}")
        if transport.kind != "offline":
            if not silent:
                self.add_event("info", "link_down", f"链路已断开：{reason}")

    def link_up(self) -> bool:
        try:
            status = self.transport.status()
        except Exception:
            return False
        return bool(status.get("connected"))

    # ------------------------------------------------------------------ 操作权 / 操作者心跳
    # Phase 1：租约状态与心跳归 OperatorLease；HostNode 保留读写同义属性，
    # runtime.py / server.py / 测试的调用点零改动。
    def _operator_lease(self) -> OperatorLease:
        """Lazily create the lease for tests that build the node via __new__."""
        lease = getattr(self, "_operator", None)
        if lease is None:
            lease = OperatorLease(self)
            self._operator = lease
        return lease

    @property
    def operator_id(self) -> int | None:
        return self._operator_lease().id

    @operator_id.setter
    def operator_id(self, value: int | None) -> None:
        self._operator_lease().id = value

    @property
    def operator_since(self) -> float | None:
        return self._operator_lease().since

    @operator_since.setter
    def operator_since(self, value: float | None) -> None:
        self._operator_lease().since = value

    @property
    def last_operator_activity(self) -> float:
        return self._operator_lease().last_activity

    @last_operator_activity.setter
    def last_operator_activity(self, value: float) -> None:
        self._operator_lease().last_activity = value

    def set_operator(self, client_id: int | None) -> None:
        self._operator_lease().acquire(client_id)

    def release_operator(self, client_id: int | None = None) -> tuple[bool, str]:
        return self._operator_lease().release(client_id)

    def operator_snapshot(self) -> dict:
        return self._operator_lease().snapshot()

    def note_operator_activity(self) -> None:
        self._operator_lease().note_activity()

    def _capability(self, name: str) -> bool:
        try:
            return bool((getattr(self.transport, "capabilities", {}) or {}).get(name))
        except Exception:
            return False

    # ------------------------------------------------------------------ 使能 / 解除
    def _link_status(self) -> dict:
        try:
            return self.transport.status()
        except Exception:
            return {"connected": False}

    def _safety_gate_control(self) -> SafetyGate:
        gate = getattr(self, "_safety_gate", None)
        if gate is None:
            gate = SafetyGate(self)
            self._safety_gate = gate
        return gate

    @property
    def _estop_recovery_lock(self):
        return self._safety_gate_control().estop_recovery_lock

    @property
    def _estop_recovery_cancel(self):
        return self._safety_gate_control().estop_recovery_cancel

    def arm(self) -> tuple[bool, str]:
        return self._safety_gate_control().arm()

    def disarm(self) -> tuple[bool, str]:
        return self._safety_gate_control().disarm()

    # ------------------------------------------------------------------ 姿态切换（纳入安全核心）
    # Phase 1：状态机、取消事件与线程归 PostureControl；HostNode 保留同名门面与
    # property，server / OnboardNode / 测试的调用点零改动。
    @property
    def posture_state(self) -> dict:
        return self._posture.state

    @posture_state.setter
    def posture_state(self, value: dict) -> None:
        self._posture.state = value

    @property
    def _posture_cancel(self) -> threading.Event:
        return self._posture.cancel_event

    @property
    def _posture_thread(self) -> threading.Thread | None:
        return self._posture.thread

    @_posture_thread.setter
    def _posture_thread(self, value: threading.Thread | None) -> None:
        self._posture.thread = value

    @property
    def _posture_lock(self):
        return self._posture.lock

    def posture(self, action: str) -> tuple[bool, str]:
        return self._posture.request(action)

    def _run_posture(self, action: str) -> None:
        self._posture.run(action)

    def cancel_posture(self, reason: str = "操作者取消姿态切换") -> tuple[bool, str]:
        return self._posture.cancel(reason)

    # ------------------------------------------------------------------ 急停
    def engage_estop(self, reason: str = "手动急停") -> tuple[bool, str]:
        return self._safety_gate_control().engage_estop(reason)

    def reset_estop(self, hold_s: float | None = None,
                    recover_protection: bool = False) -> tuple[bool, str]:
        return self._safety_gate_control().reset_estop(hold_s, recover_protection)

    def set_teleop(self, linear: float, angular: float, deadman: bool) -> tuple[bool, str]:
        return self._safety_gate_control().teleop(linear, angular, deadman)

    def stop_all(self, reason: str = "操作者立即停车") -> tuple[bool, str]:
        self.safety.release_teleop()
        self.safety.clear_nav()
        if self.nav.state in ("following", "aligning"):
            self.nav.cancel(reason)
        if (self.exploration_state.get("state") in ("active", "paused")
                and self._stop_cancels_exploration()):
            # Use the caller's reason: a software fault must not be reported as
            # an operator stop, or the field log blames the operator for it.
            message = reason + "，探索已取消"
            self._set_exploration("cancelled", message, time.monotonic())
            self._exploration_preview = []
            self.add_event("warn", "exploration_cancel", message)
        self.add_event("warn", "stop", reason)
        return True, "已发送零速指令"

    def _stop_cancels_exploration(self) -> bool:
        """停车时是否把进行中的探索置为“已取消”。

        机载运行时覆盖为 False：故障或操控端掉线只暂停任务（保留任务与终点），
        恢复后自动续跑；只有人工取消或到达终点区域/标志才结束探索。
        """
        return True

    def clear_trail(self) -> None:
        with self._lock:
            self.trail.reset()
        self.add_event("info", "trail_clear", "轨迹已清除")

    def _refresh_motion_config(self):
        limits = self.config.get("limits")
        self.safety.update_config(limits, self.config.get("safety"), self.config.get("nav"))
        self.nav.update_config(self._navigation_config(), limits)
        # v4：加速度以 limits.* 为唯一来源。执行传输把该值随速度帧送到桥；
        # 其他传输不支持时保持原行为。
        setter = getattr(self.transport, "set_motion_limits", None)
        if callable(setter):
            setter(limits)

    def _config_lock(self):
        """配置与限幅变更使用的序列化锁（子类可收敛到任务锁）。"""
        return self._lock

    def active_task_id(self) -> str | None:
        """当前活跃任务标识（上位机无任务账本时返回 None）。"""
        return None

    def set_limits(self, patch: dict) -> tuple[bool, str]:
        if not isinstance(patch, dict):
            return False, "参数格式错误"
        allowed = {"max_forward_m_s", "max_reverse_m_s", "max_yaw_rad_s",
                   "max_accel_m_s2", "max_yaw_accel_rad_s2",
                   "teleop_linear_m_s", "teleop_angular_rad_s"}
        nav_fields = {"nav_max_speed_m_s": "max_speed_m_s", "nav_max_yaw_rad_s": "max_yaw_rad_s"}
        update = {
            "limits": {key: value for key, value in patch.items() if key in allowed},
            "nav": {nav_fields[key]: value for key, value in patch.items() if key in nav_fields},
        }
        if not any(update.values()):
            return False, "没有可更新的限幅字段"
        with self._config_lock():
            candidate = Config(self.config.to_dict(), path=self.config.path)
            warnings = candidate.update(update)
            if candidate.path:
                try:
                    candidate.save()
                except OSError as error:
                    return False, f"限幅保存失败：{error}"
            self.config.update(update)
            self._refresh_motion_config()
        message = "限幅已更新"
        if warnings:
            message += "（" + "；".join(warnings) + "）"
        self.add_event("info", "limits", message, limits=update["limits"], nav=update["nav"])
        return True, message

    def apply_config_patch(self, payload: dict) -> tuple[bool, str, dict]:
        """原子校验并应用运行期配置补丁（封装锁与探索规划器切换）。"""
        if not isinstance(payload, dict):
            return False, "配置格式错误", {}
        with self._config_lock():
            candidate = Config(self.config.to_dict(), path=self.config.path)
            warnings = candidate.update(payload)
            previous = self.config.get("explore")
            requested = candidate.get("explore")
            planner_changed = previous != requested or any(
                self.config.get("nav." + field) != candidate.get("nav." + field)
                for field in ("inflate_m", "tolerance_m"))
            if (planner_changed and
                    (self.nav.state in ("following", "aligning") or
                     self.exploration_state.get("state") in (
                         "active", "paused", "waiting_for_map_clearance"))):
                return False, "请先停止导航和探索，再修改探索配置", {}
            try:
                planner = (create_exploration_planner(self._explorer_config(candidate))
                           if planner_changed else self.explorer)
                if candidate.path:
                    candidate.save()
            except Exception as error:
                return False, f"配置保存失败：{error}", {}
            self.config.update(payload)
            self._refresh_motion_config()
            self.explorer = planner
            algorithm = self.exploration_snapshot()["algorithm"]
        self.add_event("info", "config", "配置已更新")
        return True, "配置已更新", {"warnings": warnings, "algorithm": algorithm}

    # ------------------------------------------------------------------ 导航
    def _apply_execution_limits(self, status: dict) -> None:
        reported = (status.get("execution") or {}).get("limits") or {}
        current = self.config.get("limits")
        patch = {}
        for key in ("max_forward_m_s", "max_reverse_m_s", "max_yaw_rad_s"):
            value = reported.get(key)
            if isinstance(value, (int, float)) and math.isfinite(value) and value > 0:
                if value < current[key]:
                    patch[key] = value
        if patch:
            self.config.update({"limits": patch})
            self._refresh_motion_config()
            self.add_event("info", "execution_limits", "速度已按机载执行限幅同步", limits=patch)

    def set_mapping(self, running: bool) -> tuple[bool, str]:
        return self._mapping_control().set_mapping(running)

    def save_map(self) -> tuple[bool, str]:
        return self._mapping_control().save_map()

    def map_pose(self, link_status: dict | None = None) -> tuple[float, float, float] | None:
        if self.link_kind == "ssh_ros":
            status = link_status if link_status is not None else self.transport.status()
            localization = status.get("localization") or {}
            if not status.get("connected") or not localization.get("valid"):
                return None
            with self._lock:
                if self.map is None or str(localization.get("frame", "")).lstrip("/") != self.map.name.lstrip("/"):
                    return None
            try:
                pose = tuple(float(localization[key]) for key in ("x", "y", "yaw_deg"))
                return pose if all(math.isfinite(value) for value in pose) else None
            except (KeyError, TypeError, ValueError):
                return None
        with self._lock:
            if self.frame is None:
                return None
            align = self.config.get("map.align")
            return transform_pose(self.frame.position[0], self.frame.position[1],
                                  self.frame.yaw_deg, align)

    def set_goal(self, x: float, y: float, yaw_deg: float | None = None) -> tuple[bool, str]:
        if self.safety.estop:
            return False, "急停锁存中，无法启动导航"
        if not self._navigation_map_ready():
            return False, "实时地图缺失或过期，请等待建图更新"
        pose = self.map_pose()
        if pose is None:
            return False, "地图定位不可用或过期，请先启动建图并等待定位"
        # 手动点选目标：探索转为暂停，避免和操作者抢目标
        if self.exploration_state.get("state") == "active":
            self._exploration_goal = None
            self._set_exploration("paused", "切换手动目标，探索暂停", time.monotonic())
            self.add_event("warn", "exploration_paused", "操作者点选新目标，自主探索已暂停")
        ok, message = self._submit_goal(float(x), float(y), yaw_deg, pose)
        if ok:
            self.note_operator_activity()
            # The planner may have moved the endpoint inside the arrival
            # tolerance; record what is actually being tracked.
            effective = self.nav.snapshot().goal
            self.add_event("info", "nav_start",
                           f"导航目标 ({x:.2f}, {y:.2f})：{message}",
                           effective_goal=effective)
        else:
            self.add_event("warn", "nav_error", f"导航规划失败：{message}",
                           goal_diagnosis=self.nav.last_goal_diagnosis,
                           start_diagnosis=self.nav.last_start_diagnosis)
        return ok, message

    def _submit_goal(self, x: float, y: float, yaw_deg: float | None,
                     pose: tuple[float, float, float] | None = None,
                     ) -> tuple[bool, str]:
        """规划并启动导航（不写事件），供手动导航与自主探索共用。"""
        if not self._navigation_map_ready():
            return False, "实时地图缺失或过期，请等待建图更新"
        if pose is None:
            pose = self.map_pose()
            if pose is None:
                return False, "地图定位不可用或过期，请先启动建图并等待定位"
        with self._lock:
            grid = self.map
        accepted = self.nav.set_goal(float(x), float(y), yaw_deg, grid, pose,
                                     time.monotonic())
        return self._finish_goal_submission(x, y, yaw_deg, accepted)

    def _finish_goal_submission(self, x, y, yaw_deg, accepted):
        return accepted

    def cancel_nav(self, message: str = "导航已取消") -> tuple[bool, str]:
        self.nav.cancel(message)
        self.safety.clear_nav()
        self.add_event("info", "nav_cancel", message)
        return True, message

    def _on_map_correction_replan(self, reason: str, grid: GridMap) -> None:
        """地图回环/重建显著跳变时中止旧路径；子类可保持任务存活并在下一拍重规划。"""
        self.cancel_nav(reason)
        self.add_event("warn", "map_correction_replan",
                       f"地图身份变化：{getattr(grid, 'map_identity', '')} "
                       f"rev={getattr(grid, 'content_revision', 0)}")

    def plan_preview(self) -> list[list[float]]:
        """当前导航路径（给前端画线）。"""
        return [[round(px, 3), round(py, 3)] for px, py in self.nav.snapshot().path]

    # ------------------------------------------------------------------ 自主探索
    def _exploration_state_machine(self) -> ExplorationControl:
        control = getattr(self, "_exploration_ctl", None)
        if control is None:
            control = ExplorationControl(self)
            self._exploration_ctl = control
        return control

    @property
    def exploration_state(self) -> dict:
        return self._exploration_state_machine().state

    @exploration_state.setter
    def exploration_state(self, value: dict) -> None:
        self._exploration_state_machine().state = value

    def _set_exploration(self, state: str, message: str, now: float | None = None) -> None:
        self._exploration_state_machine().set_state(state, message, now)

    def _mapping_unavailable(self, status: dict | None = None) -> bool:
        """建图/定位是否不可用（只对声明了 mapping 能力的链路生效）。"""
        if not self._capability("mapping"):
            return False
        if status is None:
            try:
                status = self.transport.status()
            except Exception:
                return False
        mapping = status.get("mapping") or {}
        if str(mapping.get("state") or "") == "running":
            return False
        localization = status.get("localization") or {}
        if localization.get("valid"):
            return False
        return True

    def _navigation_map_ready(self, status: dict | None = None) -> bool:
        """实机导航必须使用新鲜的机载地图；导入的旧图仅用于查看。"""
        if self.link_kind != "ssh_ros":
            return True
        status = self._link_status() if status is None else status
        return bool((status.get("map_health") or {}).get("valid"))

    def exploration_snapshot(self) -> dict:
        return self._exploration_state_machine().snapshot()

    def evaluate_navigation_shadow(self) -> dict:
        """Compare planners on copied live inputs; never enter the execution chain."""
        from .navigation_shadow import evaluate_shadow
        if not self._shadow_lock.acquire(blocking=False):
            return {"ok": False, "message": "影子规划正在计算", "motion_output_enabled": False}
        try:
            with self._lock:
                grid = copy.deepcopy(self.map)
                frame = copy.deepcopy(self.frame)
                pose = self.map_pose()
                cfg = self.config.to_dict()
                revision = self.map_revision
                status = copy.deepcopy(self._link_status())
                execution = self._execution_summary(status)
                runtime = {
                    "link_up": self.link_up(),
                    "armed": execution.get("armed") is True,
                    "mode_confirmed": execution.get("mode_confirmed") is True,
                    "operator_alive": not self._operator_stale(time.monotonic()),
                    "estop": self.safety.estop,
                    "posture_action": self.posture_state.get("action")
                        if self.posture_state.get("state") == "pending" else None,
                    "localization_valid": pose is not None,
                    "map_valid": self._navigation_map_ready(status),
                }
            result = evaluate_shadow(grid, pose, cfg, frame, time.monotonic(), runtime_state=runtime)
            result["map_revision"] = revision
            result["source_stamp"] = None if grid is None else grid.source_stamp
            result["localization"] = status.get("localization", {})
            result["map_health"] = status.get("map_health", {})
            result["host_wall_s"] = time.time()
            result["ok"] = True
            self.navigation_shadow = result
            self.add_event("info", "navigation_shadow", "只读影子规划完成，未发送运动指令",
                           shadow=result)
            return result
        finally:
            self._shadow_lock.release()

    def start_exploration(self) -> tuple[bool, str]:
        """开始/继续自主探索：由前沿算法选目标，导航链路自动前往。"""
        return self._exploration_state_machine().start()

    def stop_exploration(self, reason: str = "操作者停止探索") -> tuple[bool, str]:
        return self._exploration_state_machine().stop(reason)

    def _emit_exploration_error(self, message: str) -> None:
        """前沿计算异常限频上报（1 次 / 5 s）。"""
        self._exploration_state_machine().emit_error(message)

    def _refresh_exploration_preview(self, now: float, force: bool = False) -> None:
        """前沿预览 1 Hz 刷新（避免每次 tick 都做全图扫描）。"""
        self._exploration_state_machine().refresh_preview(now, force)

    def _exploration_plan(self, grid, pose, now, shared=False):
        if shared:
            return self.explorer.step(grid, pose, now)
        xy = pose if self.config.get("explore.exploration_controller") == "sim_ported" else pose[:2]
        return self.explorer.next_goal(grid, xy, now)

    def _submit_exploration_goal(self, target, pose, yaw_deg=None):
        return self._submit_goal(target[0], target[1], yaw_deg, pose)

    def _defer_frontier_failure(self, goal, now):
        return False

    def _exploration_tick(self, now: float, pose: tuple[float, float, float] | None,
                          link_up: bool, status: dict) -> None:
        """薄适配器：实现已迁入 exploration_control.ExplorationControl。"""
        return self._exploration_state_machine()._exploration_tick(
            now, pose, link_up, status)

    # ------------------------------------------------------------------ 录制
    def _recording_control(self) -> RecordingControl:
        recording = getattr(self, "_recording", None)
        if recording is None:
            recording = RecordingControl(self)
            self._recording = recording
        return recording

    @property
    def _last_recorded_nav_path_version(self):
        return self._recording_control().last_nav_path_version

    @_last_recorded_nav_path_version.setter
    def _last_recorded_nav_path_version(self, value) -> None:
        self._recording_control().last_nav_path_version = value

    @property
    def _last_row_time(self):
        return self._recording_control().last_row_time

    @_last_row_time.setter
    def _last_row_time(self, value) -> None:
        self._recording_control().last_row_time = value

    def start_recording(self, prefix: str = "session") -> tuple[bool, str]:
        return self._recording_control().start(prefix)

    def stop_recording(self) -> tuple[bool, str]:
        return self._recording_control().stop()

    # ------------------------------------------------------------------ 仿真调试
    def simulate(self, joystick: Any = None, link: Any = None) -> tuple[bool, str]:
        simulate = getattr(self.transport, "simulate", None)
        if not callable(simulate):
            return False, "当前链路不支持仿真调试"
        try:
            simulate(joystick=joystick, link=link)
        except Exception as error:
            return False, f"仿真注入失败：{error}"
        detail = []
        if joystick is not None:
            detail.append(f"遥控摇杆={joystick}")
        if link is not None:
            detail.append(f"链路={'恢复' if link else '断开'}")
        message = "仿真注入：" + "，".join(detail)
        self.add_event("warn", "simulate", message)
        return True, message

    def _operator_stale(self, now: float) -> bool:
        """操作者心跳超时（导航/自动运动的安全前提）。"""
        return self._operator_lease().stale(
            now,
            bool(self.config.get("safety.require_operator", True)),
            float(self.config.get("safety.nav_operator_timeout_s", 2.5)))

    # ------------------------------------------------------------------ 控制 tick
    def _shared_frontier_tick(self, now, pose):
        return self._exploration_state_machine()._shared_frontier_tick(now, pose)

    def _maybe_start_escape(self, now, pose, escape):
        return self._exploration_state_machine()._maybe_start_escape(now, pose, escape)

    def _tick_start_escape(self, now, pose):
        return self._exploration_state_machine()._tick_start_escape(now, pose)

    def _navigation_backend(self) -> NavigationBackend:
        backend = getattr(self, "_nav_backend", None)
        if backend is None:
            backend = LocalNavigationBackend()
            self._nav_backend = backend
        return backend

    def _refresh_planner_connection(self):
        """Refresh an optional planner before the control cycle."""
        self._navigation_backend().refresh_connection(self)

    def _update_navigation(self, now, pose, grid, speed_feedback):
        return self.nav.update(now, pose, grid, linear_speed_m_s=speed_feedback)

    def _uses_external_navigation(self) -> bool:
        """True when an external planner owns velocity; skip local tracking."""
        return bool(self._navigation_backend().uses_external)

    def _apply_navigation_suggestion(self, command):
        return self._navigation_backend().apply_suggestion(self, command)

    def _idle_navigation(self):
        self._navigation_backend().idle(self)

    def tick(self, now: float | None = None, *, status=None, hold_navigation=False) -> dict:
        tick_started_perf = time.perf_counter()
        now = time.monotonic() if now is None else now
        tick_interval = (None if self._last_control_tick_time is None
                         else now - self._last_control_tick_time)
        self._last_control_tick_time = now
        self.control_rate.tick(now)
        frame = self.frame
        if status is None:
            status = self._link_status()
        link_up = bool(status.get("connected"))
        obstacles = status.get("obstacles")
        if isinstance(obstacles, dict):
            self.nav.ingest_obstacles(obstacles, now)
        self._apply_execution_limits(status)
        session = ((status.get("control") or {}).get("control_session")
                   or (status.get("execution") or {}).get("control_session") or {})
        if link_up and session.get("paused_reason") == "estop" and not self.safety.estop:
            self.safety.engage_estop("机载急停仍锁存，请完成机载复位")

        # 导航更新（必须在安全闸门之前，让本周期指令进入 safety）
        self._refresh_planner_connection()
        nav_active = self.nav.state in ("following", "aligning")
        navigation_requested = nav_active
        navigation_suggestion = None
        navigation_compute_s = None
        if nav_active and self.safety.posture_active:
            self.nav.cancel("姿态切换，导航取消")
            nav_active = False
        elif nav_active and not self.safety.estop and self._operator_stale(now):
            self.nav.cancel("操作者心跳超时，导航取消")
            nav_active = False
            self.add_event("warn", "nav_operator_timeout",
                           "超过操作者心跳时限，自主导航已取消并零速")
        pose = self.map_pose(status)
        if nav_active and hold_navigation:
            self.safety.clear_nav()
        elif nav_active and pose is None:
            self.nav.cancel("地图定位失效，导航取消")
            self.safety.clear_nav()
            nav_active = False
        if nav_active and not hold_navigation and not self._navigation_map_ready(status):
            self.nav.cancel("实时地图过期，导航取消")
            self.safety.clear_nav()
            nav_active = False
        # 自主探索状态机：先处理上一个目标的结果，再选下一个前沿目标
        self._exploration_tick(now, pose, link_up, status)
        nav_active = self.nav.state in ("following", "aligning")
        if nav_active and not hold_navigation and not self.safety.estop and pose is not None:
            with self._lock:
                grid = self.map
            speed_feedback = None
            feedback_age = status.get("last_frame_age_s")
            if (frame is not None and feedback_age is not None
                    and 0.0 <= float(feedback_age) <= float(self.config.get("safety.state_timeout_s", 1.5))
                    and math.isfinite(frame.velocity_body[0])):
                speed_feedback = frame.velocity_body[0]
            navigation_started = time.perf_counter()
            command = (None if self._uses_external_navigation()
                       else self._update_navigation(now, pose, grid, speed_feedback))
            navigation_compute_s = time.perf_counter() - navigation_started
            navigation_suggestion = self._apply_navigation_suggestion(command)
        elif not nav_active:
            self._idle_navigation()

        decision = self.safety.tick(now, frame, link_up)

        # 厂商遥控接管或急停时，导航任务一并取消，避免恢复后突然继续跑
        if decision.zero_reason in ("joystick_takeover", "estop") and \
                self.nav.state in ("following", "aligning"):
            self.nav.cancel("安全拦截，导航取消")
            self.safety.clear_nav()

        # 导航状态变化 -> 事件
        nav_state = self.nav.state
        if nav_state != self._last_nav_state:
            if nav_state == "arrived":
                self.add_event("info", "nav_arrived", "导航到达目标点")
            elif nav_state == "stuck":
                self.add_event("warn", "nav_stuck", "导航卡死，已中止")
            self._last_nav_state = nav_state

        # 持续输出（含零速），传输层内部还有一层零速看门狗
        send_started_perf = time.perf_counter()
        try:
            # Shutdown can occur while a planning tick is still finishing in
            # the control worker. Serialize its final send with the close flag.
            with self._lock:
                if not self._closed:
                    self.transport.send_velocity(decision.linear_m_s, decision.angular_rad_s)
        except Exception as error:
            self.add_event("error", "link_error", f"速度指令下发失败：{error}")

        cycle_timing = {
            "control_cycle_interval_s": tick_interval,
            "controller_compute_s": navigation_compute_s,
            "send_enqueue_s": time.perf_counter() - send_started_perf,
            "tick_compute_before_record_s": time.perf_counter() - tick_started_perf,
            "send_time_semantics": "host transport call; not onboard receive or one-way network delay",
        }
        self._record_navigation_tick(
            now, navigation_requested, pose, frame, status,
            navigation_suggestion, decision, cycle_timing)
        self._record_tick(now, decision, navigation_suggestion, pose=pose,
                          frame=frame, link_status=status,
                          cycle_timing=cycle_timing)
        return {"decision": decision, "nav": self.nav.snapshot().as_dict(),
                "link": status}

    def _record_navigation_tick(self, now: float, navigation_requested: bool,
                                pose: tuple[float, float, float] | None, frame,
                                link_status: dict, navigation_suggestion,
                                decision, cycle_timing=None) -> None:
        """Write low-volume, per-control-cycle diagnostics during navigation."""
        self._recording_control().record_navigation(TickRecordContext(
            now=now, decision=decision,
            navigation_suggestion=navigation_suggestion, pose=pose, frame=frame,
            link_status=link_status, cycle_timing=cycle_timing,
            navigation_requested=navigation_requested))

    def _record_tick(self, now: float, decision, navigation_suggestion=None,
                     pose: tuple[float, float, float] | None = None, frame=None,
                     link_status: dict | None = None, cycle_timing=None) -> None:
        self._recording_control().record_tick(TickRecordContext(
            now=now, decision=decision,
            navigation_suggestion=navigation_suggestion, pose=pose, frame=frame,
            link_status=link_status, cycle_timing=cycle_timing))

    # ------------------------------------------------------------------ 快照
    @staticmethod
    def _battery_percent(frame: Frame | None) -> float | None:
        """兼容厂商 0.00~1.00 与实测直接给百分数两种固件行为。"""
        if frame is None:
            return None
        raw = frame.raw or {}
        value = raw.get("battery_percent")
        if value is None:
            value = raw.get("battery_level_raw")
        if value is None:
            return None
        try:
            number = float(value)
        except (TypeError, ValueError):
            return None
        if not math.isfinite(number) or number < 0:
            return None
        return round(number if number > 1.5 else number * 100.0, 1)

    @staticmethod
    def _execution_summary(link: dict) -> dict:
        execution = (link or {}).get("execution") or {}
        inner = execution.get("control") or {}
        control = (link or {}).get("control") or {}
        armed = control.get("armed")
        if armed is None:
            armed = inner.get("armed")
        mode_confirmed = control.get("mode_confirmed")
        if mode_confirmed is None:
            mode_confirmed = inner.get("mode_confirmed")
        return {
            "armed": None if armed is None else bool(armed),
            "mode_confirmed": None if mode_confirmed is None else bool(mode_confirmed),
            "reason": execution.get("reason") or control.get("reason") or "",
            # Onboard bridge reports depth on the execution message; the host
            # control dict only exists for ssh_ros. Fall back so the console can
            # show the depth heartbeat in both modes.
            "depth_age_s": (control.get("depth_age_s")
                            if control.get("depth_age_s") is not None
                            else execution.get("depth_age_s")),
            "depth_fresh": (control.get("depth_fresh")
                            if control.get("depth_fresh") is not None
                            else execution.get("depth_fresh")),
            "pending": control.get("pending"),
            "last_error": control.get("last_error") or "",
        }

    def _telemetry_control(self) -> Telemetry:
        telemetry = getattr(self, "_telemetry", None)
        if telemetry is None:
            telemetry = Telemetry(self)
            self._telemetry = telemetry
        return telemetry

    def snapshot(self, now: float | None = None) -> dict:
        return self._telemetry_control().snapshot(now)

    def status_payload(self, now: float | None = None) -> dict:
        """面向 HTTP ``/api/status`` 的统一状态载荷（消除 server 层 runtime_location 特判）。"""
        snapshot = self.snapshot(now)
        if getattr(self, "runtime_location", "host") != "onboard":
            return snapshot
        link = snapshot.get("link") or {}
        health = snapshot.get("health") or {}
        map_health = snapshot.get("map_health") or {}
        localization = snapshot.get("localization") or {}
        execution = snapshot.get("execution") or {}
        reasons = [value for value in (
            link.get("input_error"), map_health.get("reason"),
            localization.get("reason"), execution.get("reason")) if value]
        nav = snapshot.get("nav") or {}
        nav_state = nav.get("state", "idle")
        if nav_state in ("following", "aligning"):
            nav_state = "RUNNING"
        elif nav_state in ("blocked", "stuck", "failed"):
            nav_state = "BLOCKED"
        elif nav_state in ("arrived", "idle", "cancelled") and not map_health.get("valid"):
            nav_state = "NOT_READY"
        else:
            nav_state = "READY"
        pose = snapshot.get("pose")
        pose_object = None
        if isinstance(pose, (list, tuple)) and len(pose) >= 3:
            pose_object = {
                "x": pose[0],
                "y": pose[1],
                "yaw": math.radians(pose[2]),
                "yaw_deg": pose[2],
            }
        safety = snapshot.get("safety") or {}
        motion_enabled = bool(getattr(self, "motion_output_enabled", False)) and not reasons
        return dict(
            snapshot,
            connected=bool(link.get("connected")),
            ros=bool(link.get("connected")),
            bridge=bool(health.get("bridge_ok")),
            navigation=dict(
                snapshot.get("navigation") or {},
                state=nav_state,
                reasons=reasons,
                task_id=(snapshot.get("onboard_tasks") or {}).get("active_task_id"),
            ),
            safety=dict(safety, motion_enabled=motion_enabled, reasons=reasons),
            readiness=(snapshot.get("runtime") or {}).get("readiness"),
            pose=pose_object,
            topics={
                "map": bool(map_health.get("valid")),
                "odom": bool(localization.get("valid")),
                "tf": bool(localization.get("exact_tf")),
                "obstacles": "obstacle" not in " ".join(reasons),
            },
        )

    def hello(self) -> dict:
        """WebSocket 建连时的完整初始化数据。"""
        return self._telemetry_control().hello()

    # ------------------------------------------------------------------ 关闭
    def shutdown(self) -> None:
        with self._lock:
            if self._closed:
                return
            self._closed = True
        self.safety.release_teleop()
        self.disconnect(reason="服务退出", silent=True)
        if self.recorder.active:
            self.recorder.stop()



class HostNode(ControlNode):
    """Windows/host entry point with selectable external transports."""

    def _make_transport(self, kind, options, callbacks):
        return create_transport(kind, options, callbacks)

    def connect(self, kind: str | None = None, options: dict | None = None) -> tuple[bool, str]:
        with self._connection_lock:
            return self._connect(kind, options)

    def _connect(self, kind: str | None, options: dict | None) -> tuple[bool, str]:
        kind = str(kind or self.config.get("link.kind", "mock")).strip().lower()
        if kind == "vendor":
            kind = "udp"
        elif kind == "ros1":
            kind = "ros"
        merged_options = dict(self.config.get(f"link.options") or {})
        merged_options.update(options or {})
        # 重连参数由配置统一注入（传输层不认识 config 对象）
        reconnect = self.config.get("link.reconnect")
        if isinstance(reconnect, dict):
            merged_options.setdefault("reconnect", dict(reconnect))
        if self._closed:
            return False, "上位机已关闭"
        token = object()
        try:
            transport = self._make_transport(kind, merged_options, self._connection_callbacks(token))
        except Exception as error:
            self.link_error = str(error)
            self.add_event("error", "link_error", f"创建链路失败：{error}")
            return False, f"创建链路失败：{error}"

        self.disconnect(reason="切换链路", silent=True)
        with self._lock:
            self._transport_token = token
        try:
            transport.start()
        except TransportError as error:
            with self._lock:
                self._transport_token = None
                self.frame = None
                self.scan = []
                self.scan_stamp = 0.0
            self.link_error = str(error)
            self.add_event("error", "link_error", f"{kind} 连接失败：{error}")
            try:
                transport.stop()
            except Exception:
                pass
            return False, f"连接失败：{error}"
        except Exception as error:
            with self._lock:
                self._transport_token = None
                self.frame = None
                self.scan = []
                self.scan_stamp = 0.0
            self.link_error = str(error)
            self.add_event("error", "link_error", f"{kind} 连接异常：{error}")
            try:
                transport.stop()
            except Exception:
                pass
            return False, f"连接异常：{error}"

        with self._lock:
            self.transport = transport
            self.link_kind = kind
            self.link_options = merged_options
            self.link_started_at = time.monotonic()
            self.link_error = ""
            self.trail.reset()
            if kind != "mock" and self.map is not None and self.map.name == "demo_lab":
                self.map = None
                self.map_revision += 1
        self.config.update({"link": {"kind": kind, "options": merged_options}})
        # 新传输对象需要立即收到当前 limits，否则 arm 后首帧会用默认加速度。
        self._refresh_motion_config()
        self.add_event("info", "link_up", f"已连接链路：{transport.label}")
        return True, f"已连接 {transport.label}"
