"""HostNode 门面契约：Phase 1 拆分期间公共 API 与测试依赖的字段必须保持。

这不是行为测试，而是重构护栏：
* 公共方法名与关键参数名不变；
* 测试直接读写的私有字段仍可访问；
* 机载 OnboardNode 继续暴露 server 需要的完整 Host 门面（组合改造后必须显式转发）。
"""

from __future__ import annotations

import inspect

import pytest

from host_ui.app.config import Config
from host_ui.app.node import (EXPLORATION_PLAN_PENDING, HOST_UI_VERSION,
                              HostNode)
from lite2_sim.onboard.runtime import OnboardNode

#: server / runtime / 现有测试依赖的公共方法。拆分后只能转发，不能改名或删除。
HOST_PUBLIC_API = (
    "add_event",
    "load_map",
    "load_map_file",
    "set_map_align",
    "map_payload",
    "map_describe",
    "connect",
    "disconnect",
    "link_up",
    "set_operator",
    "release_operator",
    "operator_snapshot",
    "note_operator_activity",
    "arm",
    "disarm",
    "posture",
    "cancel_posture",
    "engage_estop",
    "reset_estop",
    "set_teleop",
    "stop_all",
    "clear_trail",
    "set_limits",
    "set_mapping",
    "save_map",
    "map_pose",
    "set_goal",
    "cancel_nav",
    "plan_preview",
    "exploration_snapshot",
    "evaluate_navigation_shadow",
    "start_exploration",
    "stop_exploration",
    "start_recording",
    "stop_recording",
    "simulate",
    "tick",
    "snapshot",
    "hello",
    "shutdown",
)

#: 关键方法的参数名（含 self）。调用方使用关键字参数，改名会静默破坏调用。
REQUIRED_SIGNATURES = {
    "set_goal": ("self", "x", "y", "yaw_deg"),
    # tick 的 status/hold_navigation 为 keyword-only 且带默认值（RACE/escape
    # 接线），对旧调用方兼容；签名护栏跟随。
    "tick": ("self", "now", "status", "hold_navigation"),
    "snapshot": ("self", "now"),
    "set_operator": ("self", "client_id"),
    "release_operator": ("self", "client_id"),
    "set_teleop": ("self", "linear", "angular", "deadman"),
    "stop_all": ("self", "reason"),
    "set_mapping": ("self", "running"),
    "set_limits": ("self", "patch"),
    "load_map_file": ("self", "path"),
    "start_recording": ("self", "prefix"),
    "stop_recording": ("self",),
    "simulate": ("self", "joystick", "link"),
    "plan_preview": ("self",),
    "reset_estop": ("self", "hold_s", "recover_protection"),
}

#: 现有测试直接读写的私有字段。拆分后必须保留为可读写 property 或同名属性。
PRIVATE_FIELDS = (
    "_exploration_goal",
    "_exploration_retry_at",
    "_start_clearance_attempts",
    "_mapping_thread",
    "_posture_thread",
    "_last_row_time",
    "_saved_map",
)

#: server 会调用、但 OnboardNode 目前通过继承获得的方法；组合改造后必须显式转发。
SERVER_FORWARDED = (
    "engage_estop",
    "reset_estop",
    "set_limits",
    "start_recording",
    "stop_recording",
    "simulate",
    "set_mapping",
    "save_map",
    "load_map_file",
    "clear_trail",
    "set_map_align",
    "plan_preview",
    "map_payload",
    "map_describe",
    "hello",
)


#: server 每拍/REST 读取的快照键；拆分 Telemetry 时不得删除或改名。
SNAPSHOT_KEYS = (
    "server_time", "uptime_s", "link", "mapping", "localization", "map_health",
    "frame", "pose", "map_pose", "map", "safety", "battery", "health",
    "execution", "posture", "exploration", "navigation_shadow", "operator",
    "capabilities", "version", "build_identity", "nav", "limits", "nav_config",
    "safety_config", "counters", "recording", "simulation", "events",
)


@pytest.fixture(scope="module")
def host_node():
    node = HostNode(Config())
    try:
        yield node
    finally:
        node.shutdown()


def test_host_public_api_exists():
    missing = [name for name in HOST_PUBLIC_API
               if not callable(getattr(HostNode, name, None))]
    assert not missing, "HostNode 缺少公共方法：" + ", ".join(missing)


def test_host_public_signatures_are_stable():
    mismatched = []
    for name, expected in REQUIRED_SIGNATURES.items():
        method = getattr(HostNode, name, None)
        if method is None:
            mismatched.append(f"{name}: 方法缺失")
            continue
        actual = tuple(inspect.signature(method).parameters)
        if actual != expected:
            mismatched.append(f"{name}: 期望 {expected}，实际 {actual}")
    assert not mismatched, "公共方法参数名变化（调用方使用关键字参数）：\n" + "\n".join(
        f"  - {item}" for item in mismatched
    )


def test_private_fields_stay_accessible(host_node):
    missing = [name for name in PRIVATE_FIELDS if not hasattr(host_node, name)]
    assert not missing, "测试直接读取的私有字段丢失：" + ", ".join(missing)


def test_onboard_node_exposes_full_host_facade():
    """组合改造后 OnboardNode 仍必须转发完整 Host 门面，否则机载控制台 500。"""
    missing = [name for name in SERVER_FORWARDED
               if not callable(getattr(OnboardNode, name, None))]
    assert not missing, "OnboardNode 缺少 server 需要的 Host 方法：" + ", ".join(missing)


def test_module_constants_are_stable():
    assert isinstance(HOST_UI_VERSION, str) and HOST_UI_VERSION
    assert EXPLORATION_PLAN_PENDING is not None


def test_snapshot_key_set_stays_stable(host_node):
    snapshot = host_node.snapshot()
    missing = [key for key in SNAPSHOT_KEYS if key not in snapshot]
    assert not missing, "snapshot 缺少 server 依赖的键：" + ", ".join(missing)