"""机载姿态路径的锁序回归：_start_posture 不得在 _posture_lock 内停车。"""
import threading
import time

import pytest

from host_ui.app import node as node_module
from host_ui.app.config import Config
from host_ui.app.types import Frame, GridMap
from lite2_sim.onboard.runtime import OnboardNode
from lite2_sim.onboard.transport import ShadowRosTransport


def refresh(node, now=None):
    now = time.monotonic() if now is None else now
    transport = node.transport
    transport._connected = True
    transport._state_stamp = now
    sensor = dict(valid=True, age_s=0., received_monotonic_s=now)
    transport._data = dict(map=dict(age_s=0., source_stamp_s=100., received_monotonic_s=now),
        localization=dict(valid=True, exact_tf=True, x=0., y=0., yaw_deg=0., frame="map",
            age_s=0., received_monotonic_s=now, map_correction_valid=True,
            map_correction_age_s=0., graph_active=True),
        sensors=dict(lidar=dict(sensor), depth=dict(sensor)),
        execution=dict(received_monotonic_s=now, control=dict(armed=True, mode_confirmed=True),
            state=dict(received=now, command_received=now, basic=6, rpy_deg=[0., 0., 0.],
                       joystick=[0., 0., 0.])))
    node._on_frame(Frame("onboard_ros", now, (0., 0., 0.), (0., 0., 0.), basic=6))
    node.last_operator_activity = now


def prepared(tmp_path):
    config = Config({"map": {"demo": False},
                     "explore": {"exploration_controller": "sim_ported"}})
    node = OnboardNode(config, tmp_path / "tasks.json")
    node.transport = ShadowRosTransport({"limits": node.config.get("limits")},
                                        node._callbacks)
    node.transport.set_posture = lambda action: (True, "ok")
    node.load_map(GridMap(60, 40, .1, (-3., -2., 0.), data=bytes(2400), name="map"))
    refresh(node)
    return node


def test_onboard_start_posture_releases_posture_lock_before_stop_all(
        tmp_path, monkeypatch):
    node = prepared(tmp_path)
    observed = {"lock_free": False}

    def fake_stop_all(host, *args, **kwargs):
        def probe():
            with host._posture_lock:
                observed["lock_free"] = True
        thread = threading.Thread(target=probe, daemon=True)
        thread.start()
        thread.join(timeout=0.5)
        return True, "test stop"

    monkeypatch.setattr(node_module.ControlNode, "stop_all", fake_stop_all)
    ok, message = node._start_posture("lie")
    assert ok, message
    assert observed["lock_free"], \
        "_start_posture held _posture_lock while calling HostNode.stop_all"
    thread = node._posture_thread
    if thread is not None:
        thread.join(timeout=2.0)