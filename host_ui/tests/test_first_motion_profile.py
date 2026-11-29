"""首次运动 profile：限速收敛、不可抬升、SafetyCore 输出被钳制。"""
import time

import pytest

from host_ui.app.config import Config, normalize
from host_ui.app.state import SafetyCore
from host_ui.app.types import Frame


def test_defaults_disabled_and_backward_compatible():
    data, warnings = normalize({})
    assert data["first_motion"]["enabled"] is False
    assert data["limits"]["max_forward_m_s"] == pytest.approx(3.0)
    assert data["limits"]["max_reverse_m_s"] == pytest.approx(3.0)
    assert data["nav"]["max_speed_m_s"] == pytest.approx(1.0)
    # 唯一允许的是 2026-11-29 起默认窄通道档 inflate_m=0.30 触发的机身外接半径告警；
    # 其它告警仍一律不允许（本测试守的是 first_motion 的向后兼容）。
    assert [w for w in warnings if "机身外接半径" not in w] == []
    assert any("机身外接半径" in w for w in warnings)


def test_enabled_tightens_limits_nav_and_teleop():
    data, warnings = normalize({"first_motion": {"enabled": True}})
    assert data["first_motion"]["max_forward_m_s"] == pytest.approx(0.10)
    assert data["limits"]["max_forward_m_s"] == pytest.approx(0.10)
    assert data["limits"]["max_reverse_m_s"] == pytest.approx(0.10)
    assert data["limits"]["max_yaw_rad_s"] == pytest.approx(0.30)
    assert data["limits"]["teleop_linear_m_s"] == pytest.approx(0.10)
    assert data["limits"]["teleop_angular_rad_s"] == pytest.approx(0.30)
    assert data["nav"]["max_speed_m_s"] == pytest.approx(0.10)
    assert data["nav"]["max_yaw_rad_s"] == pytest.approx(0.30)
    assert any("首次运动" in warning for warning in warnings)


def test_update_cannot_raise_above_profile():
    config = Config({"first_motion": {"enabled": True}})
    config.update({"limits": {"max_forward_m_s": 1.0}, "nav": {"max_speed_m_s": 0.5}})
    assert config.get("limits.max_forward_m_s") == pytest.approx(0.10)
    assert config.get("nav.max_speed_m_s") == pytest.approx(0.10)


def test_profile_never_raises_already_lower_limits():
    data, _ = normalize({
        "first_motion": {"enabled": True, "max_forward_m_s": 0.8, "max_yaw_rad_s": 0.8},
        "limits": {"max_forward_m_s": 0.2, "max_yaw_rad_s": 0.2},
        "nav": {"max_speed_m_s": 0.15}})
    assert data["limits"]["max_forward_m_s"] == pytest.approx(0.2)
    assert data["limits"]["max_yaw_rad_s"] == pytest.approx(0.2)
    assert data["nav"]["max_speed_m_s"] == pytest.approx(0.15)


def test_invalid_profile_values_converge():
    data, _ = normalize({"first_motion": {
        "enabled": True, "max_forward_m_s": float("nan"), "max_yaw_rad_s": -1.0,
        "max_goto_distance_m": 99.0, "min_battery_percent": 150.0, "max_travel_m": -3.0}})
    profile = data["first_motion"]
    assert profile["max_forward_m_s"] == pytest.approx(0.10)
    assert profile["max_yaw_rad_s"] == pytest.approx(0.05)
    assert profile["max_goto_distance_m"] == pytest.approx(5.0)
    assert profile["min_battery_percent"] == pytest.approx(100.0)
    assert profile["max_travel_m"] == pytest.approx(0.0)


def test_safety_core_output_clamped_to_profile():
    data, _ = normalize({"first_motion": {"enabled": True}})
    core = SafetyCore(data["limits"], data["safety"], data["nav"])
    now = time.monotonic()
    frame = Frame("onboard_ros", now, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), basic=6)
    core.set_nav_command(1.0, 1.0, True)
    decision = core.tick(now, frame, True)
    assert decision.source == "nav"
    assert decision.linear_m_s <= 0.10 + 1e-9
    assert abs(decision.angular_rad_s) <= 0.30 + 1e-9


def test_deployed_config_enables_first_motion():
    from pathlib import Path
    config = Config.load(Path(__file__).resolve().parents[2] / "host_ui" / "config.json")
    # 2026-11-22 操作员决定: 线/角速度与加速度硬范围 0–3 可调（上限同步到
    # 桥侧 execution_guard）。现场档位可以在硬上限以下单独调低（八字摆动
    # 试跑把加速度降到 0.6/1.0），所以这里锁“范围与包含关系”，不锁某个
    # 特定现场值。
    assert config.get("first_motion.enabled") is True
    assert config.get("first_motion.max_forward_m_s") == pytest.approx(3.0)
    assert config.get("first_motion.max_yaw_rad_s") == pytest.approx(3.0)
    assert config.get("limits.max_forward_m_s") == pytest.approx(3.0)
    assert config.get("limits.max_reverse_m_s") == pytest.approx(3.0)
    assert config.get("limits.max_yaw_rad_s") == pytest.approx(3.0)
    for key, cap in (("max_accel_m_s2", 3.0), ("max_yaw_accel_rad_s2", 3.0)):
        assert 0.0 < config.get("limits." + key) <= cap + 1e-9, key
    assert 0.0 < config.get("nav.max_speed_m_s") <= config.get("limits.max_forward_m_s")
    assert 0.0 < config.get("nav.max_yaw_rad_s") <= config.get("limits.max_yaw_rad_s")
    assert 0.0 < config.get("nav.lookahead_m") <= 2.0
    # 2026-11-22 操作员决策: 删除阶段限制（距离/电量/里程），保留速度上限。
    assert config.get("first_motion.max_goto_distance_m") == pytest.approx(0.0)
    assert config.get("first_motion.min_battery_percent") == pytest.approx(0.0)
    assert config.get("first_motion.max_travel_m") == pytest.approx(0.0)