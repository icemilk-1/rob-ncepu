"""Exercise production onboard service closures without ROS, sockets or hardware."""
import ast
import json
import math
import struct
import threading
from pathlib import Path
from types import SimpleNamespace

import pytest

from lite2_sim.hardware.execution_guard import (
    DEPTH_TIMEOUT_S, fresh, guarded_velocity, limit_acceleration, onboard_depth_time,
    MAX_FORWARD_ACCEL_M_S2, MAX_YAW_ACCEL_RAD_S2, ONBOARD_MAX_REVERSE_M_S,
)
from lite2_sim.hardware.bridge_runtime import OnboardCommandLease, OnboardStopFeedback
from lite2_sim.hardware.velocity_mux import VelocityMux
from lite2_sim.hardware.vendor_protocol import velocity_packets
from lite2_sim.hardware.obstacle_guard import guard_velocity as obstacle_guard_velocity, decode_observation


BRIDGE = Path(__file__).resolve().parents[2] / "lite2_sim/hardware/lite2_live.py"


def bridge_session(on_sleep=None, on_packet=None, owner_mode="host"):
    """Run actual nested bridge functions with deterministic time and fake UDP."""
    tree = ast.parse(BRIDGE.read_text(encoding="utf-8"))
    function = next(node for node in tree.body
                    if isinstance(node, ast.FunctionDef) and node.name == "bridge")
    definitions = [node for node in function.body if isinstance(node, ast.FunctionDef)]
    constants = {}
    for node in tree.body:
        if isinstance(node, ast.Assign) and len(node.targets) == 1:
            target = node.targets[0]
            if isinstance(target, ast.Name) and target.id in (
                    "POSTURE_TIMEOUT_S", "POSTURE_SETTLE_S", "CONTROL_SESSION_SETTLE_S",
                    "CONTROL_HEARTBEAT_PERIOD_S"):
                constants[target.id] = ast.literal_eval(node.value)
    clock = SimpleNamespace(now=100.0, sleeps=[])
    world = SimpleNamespace(
        clock=clock, packets=[], events=[], shutdown=False, diagnostics=[],
        state={"basic": 1, "received": clock.now},
        feedback={"joystick": [0.0, 0.0, 0.0], "command_received": clock.now},
        control=dict(armed=False, mode_confirmed=False, automatic_ack=0.0,
                     requested_at=0.0, depth_time=clock.now),
        session=dict(active=False, heartbeat_sent=0, started_at=0.0,
                     last_heartbeat=0.0, paused_reason="", generation=0),
        command=[0.0, 0.0, 0.0])
    owner_store = SimpleNamespace(mode=owner_mode)
    owner_store.load = lambda: owner_store.mode
    owner_store.save = lambda mode: setattr(owner_store, "mode", mode)
    world.owner_store = owner_store

    def sleep(seconds):
        clock.now += seconds
        clock.sleeps.append(seconds)
        world.state["received"] = clock.now
        world.feedback["command_received"] = clock.now
        if on_sleep:
            on_sleep(world, seconds)

    def sendto(packet, address):
        code = struct.unpack_from("<i", packet)[0]
        world.packets.append((code, packet, address))
        if on_packet:
            on_packet(world, code)

    def publish(message):
        world.diagnostics.append(json.loads(message.data))

    scope = dict(constants, time=SimpleNamespace(monotonic=lambda: clock.now, sleep=sleep),
                 lock=threading.RLock(), operation_lock=threading.Lock(),
                 command=world.command, velocity_mux=VelocityMux(),
                 state=world.state, feedback=world.feedback,
                 session=world.session, control=world.control,
                 command_accel=[None, None], accel_warned=[False],
                 command_keepalive=[False],
                 owner_store=owner_store,
                 velocity_limits={},
                 obstacles=dict(observation=None, last_source_time=None, error="no_observation"),
                 obstacle_calibration=dict(calibrated=False),
                 OBSTACLE_GATE_ENABLED=True,
                 ros_ready=[True],
                 bridge_stop=threading.Event(),
                 sender=SimpleNamespace(sendto=sendto, getsockname=lambda: ("", 43893)),
                 depth_topic="/camera/depth/image_rect_raw",
                 depth_input={"last_stamp": None, "dropped_timing_frames": 0},
                 onboard_lease=None, threading=threading, math=math,
                 stop_feedback=OnboardStopFeedback(),
                 last_onboard_output=[0.0, 0.0, 0.0], limit_acceleration=limit_acceleration,
                 DEPTH_TIMEOUT_S=DEPTH_TIMEOUT_S, onboard_depth_time=onboard_depth_time,
                 rospy=SimpleNamespace(is_shutdown=lambda: world.shutdown,
                                       Time=SimpleNamespace(now=lambda: SimpleNamespace(to_sec=lambda: 1000.0)),
                                       signal_shutdown=lambda reason: setattr(world, "shutdown", True)),
                 emit=lambda event, **values: world.events.append((event, values)),
                 TriggerResponse=lambda **values: SimpleNamespace(**values),
                 String=lambda **values: SimpleNamespace(**values),
                 struct=struct, json=json, fresh=fresh, guarded_velocity=guarded_velocity,
                 obstacle_guard_velocity=obstacle_guard_velocity, decode_observation=decode_observation,
                 velocity_packets=velocity_packets,
                 diagnostic_pub=SimpleNamespace(publish=publish),
                 motion_recovery=dict(state="idle", message="", started_at=0.0,
                                      finished_at=0.0),
                 MOTION_RECOVERY_ENABLED=True, MOTION_HOST="192.168.1.120",
                 MOTION_HOST_USER="ysc", PROTECTION_BASICS=(8, 9, 11),
                 # Production defaults (env-tunable in lite2_live).
                 ACQUIRE_MAX_LINEAR_M_S=0.08, ACQUIRE_MAX_YAW_RAD_S=0.05,
                 ACQUIRE_MAX_GOAL_M_S=0.02,
                 subprocess=SimpleNamespace(
                     run=lambda *a, **k: SimpleNamespace(returncode=0, stderr=b"")),
                 MAX_FORWARD_M_S=0.05, MAX_REVERSE_M_S=0.05, MAX_YAW_RAD_S=0.1,
                 MAX_FORWARD_ACCEL_M_S2=MAX_FORWARD_ACCEL_M_S2,
                 MAX_YAW_ACCEL_RAD_S2=MAX_YAW_ACCEL_RAD_S2,
                 ONBOARD_MAX_REVERSE_M_S=0.05)
    exec(compile(ast.Module(body=definitions, type_ignores=[]), str(BRIDGE), "exec"), scope)
    world.scope = scope
    world.codes = lambda: [item[0] for item in world.packets]
    world.service = lambda name: scope[name](None)
    world.stand = scope["posture_service"](6, "standing")
    world.lie = scope["posture_service"](1, "lying")
    return world


@pytest.mark.parametrize("stamp,data,dropped", [(999.9, b"12", False), (999.0, b"1234", True),
                                               (1000.1, b"1234", False), (999.8, b"1234", True),
                                               (999.7, b"1234", True)])
def test_onboard_depth_rejects_invalid_frames_and_ages_through_timing_glitches(stamp, data, dropped):
    world = bridge_session()

    def receive(source_time, payload):
        image = SimpleNamespace(
            header=SimpleNamespace(frame_id="camera_depth_optical_frame",
                                   stamp=SimpleNamespace(to_sec=lambda: source_time)),
            width=2, height=1, step=4, encoding="16UC1", data=payload)
        world.scope["onboard_depth_received"](image)

    receive(999.8, b"1234")
    assert world.control["depth_time"] == pytest.approx(world.clock.now - 0.2)
    last_good = world.control["depth_time"]
    for _ in range(3):
        receive(stamp, data)
        assert world.control["depth_time"] == (last_good if dropped else 0.)
        world.clock.now += 0.11
    assert not fresh(world.control["depth_time"], world.clock.now, DEPTH_TIMEOUT_S)
    assert world.scope["depth_input"]["dropped_timing_frames"] == (3 if dropped else 0)
    receive(999.99, b"1234")
    assert world.control["depth_time"] == pytest.approx(world.clock.now - 0.01)


def test_exclusive_local_lease_rejects_host_and_stops_on_timeout():
    world = bridge_session(on_sleep=lambda w, seconds: setattr(w, "shutdown", True),
                           owner_mode="release")
    lease = world.scope["onboard_lease"] = OnboardCommandLease()
    world.session["paused_reason"] = "release"
    world.scope["obstacle_calibration"] = dict(calibrated=True, sensor_timeout_s=0.3,
        max_onboard_forward_accel_m_s2=0.2, max_onboard_yaw_accel_rad_s2=0.4)
    world.scope["obstacles"]["observation"] = {"received": world.clock.now}
    world.state.update(basic=6, velocity_body=[0, 0, 0], angular=[0, 0, 0])
    world.feedback["goal_velocity"] = [0, 0, 0]
    dispatch = world.scope["local_control"]
    assert not world.service("acquire_service").success
    assert not world.service("prepare").success
    assert not world.service("claim_service").success
    token = dispatch({"action": "acquire"})["token"]
    assert not world.control["armed"]
    with pytest.raises(ValueError, match="onboard_acquire_not_ready"):
        dispatch({"action": "acquire"})
    request = dict(action="velocity", token=token, sequence=1, linear_m_s=0.05, angular_rad_s=0,
                   created_monotonic_s=world.clock.now - 0.2)
    with pytest.raises(ValueError, match="stale_local_command"):
        dispatch(request)
    request["created_monotonic_s"] = world.clock.now
    with pytest.raises(ValueError, match="onboard_not_armed"):
        dispatch(request)
    assert world.command[:2] == [0, 0]
    world.control.update(armed=True, mode_confirmed=True)
    request["sequence"] = 2
    assert dispatch(request)["ok"]
    world.scope["velocity"](SimpleNamespace(linear=SimpleNamespace(x=1.0), angular=SimpleNamespace(z=0.5)))
    assert world.command[:2] == [0.05, 0]
    with pytest.raises(ValueError, match="invalid_or_replayed_sequence"):
        dispatch(request)
    world.clock.now += lease.timeout_s + 0.01
    world.scope["watchdog"]()
    assert lease.token is None and not world.control["armed"]
    assert world.command[:2] == [0, 0]
    assert world.diagnostics[0]["sent"] == [0, 0]


def test_expired_velocity_stops_without_releasing_fresh_lease():
    world = bridge_session(on_sleep=lambda w, _: setattr(w, "shutdown", True))
    lease = world.scope["onboard_lease"] = OnboardCommandLease()
    token = lease.acquire(world.clock.now)
    world.session["active"] = True
    world.state.update(basic=6, rpy_deg=[0.0, 0.0, 0.0])
    world.control.update(armed=True, mode_confirmed=True)
    world.command[:] = [0.05, 0.0, world.clock.now - 0.26]
    world.scope["watchdog"]()
    assert world.diagnostics[0]["reason"] == "command_timeout"
    assert world.diagnostics[0]["sent"] == [0.0, 0.0]
    assert lease.token == token and world.control["armed"]


def test_depth_gap_holds_zero_then_recovers_or_releases():
    world = bridge_session()
    lease = world.scope["onboard_lease"] = OnboardCommandLease()
    token = lease.acquire(world.clock.now)
    world.session["active"] = True
    world.state.update(basic=6, rpy_deg=[0.0, 0.0, 0.0])
    world.control.update(armed=True, mode_confirmed=True)
    dispatch = world.scope["local_control"]

    def send(sequence):
        return dispatch(dict(action="velocity", token=token, sequence=sequence,
                             created_monotonic_s=world.clock.now,
                             linear_m_s=0.05, angular_rad_s=0.0))

    assert send(1)["ok"]
    assert world.command[:2] == [0.05, 0.0]
    world.control["depth_time"] = 0.0
    assert send(2)["held"] == "stale_depth"
    assert world.command[:2] == [0.0, 0.0]
    assert lease.token == token and world.control["armed"]
    world.control["depth_time"] = world.clock.now
    assert world.scope["onboard_lease_fault"](world.clock.now) == ""
    assert world.command[:2] == [0.0, 0.0]
    assert send(3)["ok"]
    world.control["depth_time"] = 0.0
    assert send(4)["held"] == "stale_depth"
    world.clock.now += world.scope["DEPTH_TIMEOUT_S"] + 0.01
    world.state["received"] = world.feedback["command_received"] = world.clock.now
    with pytest.raises(ValueError, match="onboard_inputs_invalid"):
        send(5)
    assert lease.token is None
    assert not world.control["armed"]
    assert world.control["last_lease_release"] == "stale_depth"


def test_connection_acquires_heartbeat_without_arming_or_posture():
    world = bridge_session()
    response = world.service("acquire_service")
    assert response.success
    assert world.session["active"]
    assert world.codes().count(0x21040001) == 1
    assert 0x21010202 not in world.codes()
    assert not world.control["armed"] and not world.control["mode_confirmed"]
    assert all(struct.unpack_from("<d", packet, 12)[0] == 0.0
               for code, packet, _ in world.packets if code in (320, 321, 325))


def test_active_acquire_disarms_previous_stream_without_resetting_heartbeat():
    world = bridge_session()
    world.service("acquire_service")
    world.control.update(armed=True, mode_confirmed=True, requested_at=99.0,
                         automatic_ack=99.5)
    world.command[:] = [0.05, 0.1, world.clock.now]
    previous = dict(world.session)
    assert world.service("acquire_service").success
    assert not world.control["armed"] and not world.control["mode_confirmed"]
    assert world.control["requested_at"] == world.control["automatic_ack"] == 0.0
    assert world.command == [0.0, 0.0, 0.0]
    assert world.session["generation"] > previous["generation"]
    for field in ("active", "heartbeat_sent", "started_at", "last_heartbeat"):
        assert world.session[field] == previous[field]
    assert world.codes().count(0x21040001) == 1


def test_standby_heartbeat_continues_for_long_initialization():
    def stop_after_65_seconds(world, seconds):
        if world.clock.now >= 165.0:
            world.shutdown = True

    world = bridge_session(on_sleep=stop_after_65_seconds)
    world.service("acquire_service")
    world.scope["heartbeat_loop"]()
    assert world.session["heartbeat_sent"] >= 325
    assert set(world.clock.sleeps) == {0.2}
    assert not world.control["armed"]
    assert 0x21010202 not in world.codes()


def test_pre_ros_heartbeat_continues_while_is_shutdown_true():
    """Before ros_ready, rospy.is_shutdown() must not stop the UDP keepalive."""
    def stop_after_three_beats(world, seconds):
        if world.session["heartbeat_sent"] >= 4:
            world.scope["bridge_stop"].set()

    world = bridge_session(on_sleep=stop_after_three_beats)
    world.scope["ros_ready"][0] = False
    world.shutdown = True
    world.scope["daemon_standby"]()
    world.scope["heartbeat_loop"]()
    assert world.session["heartbeat_sent"] >= 4
    assert not world.control["armed"]
    assert 0x21010202 not in world.codes()


def test_disarm_invalidates_workers_but_preserves_heartbeat():
    world = bridge_session()
    world.service("acquire_service")
    world.control.update(armed=True, mode_confirmed=True)
    generation = world.session["generation"]
    assert world.service("disarm").success
    assert world.session["active"]
    assert world.session["generation"] > generation
    assert not world.control["armed"]
    assert 0x21010202 not in world.codes()


def test_release_requires_explicit_claim_before_connection_again():
    world = bridge_session()
    world.service("acquire_service")
    assert world.service("release_service").success
    assert not world.session["active"]
    assert not world.control["armed"]
    assert not world.service("acquire_service").success
    assert world.service("claim_service").success
    assert world.service("acquire_service").success
    assert world.session["active"]


@pytest.mark.parametrize("reason", ["estop", "remote_takeover"])
def test_automatic_acquire_cannot_erase_safety_handoff(reason):
    world = bridge_session()
    world.service("acquire_service")
    world.scope["stop_session"](reason)
    world.service("release_service")  # Normal stream exit must retain the latch.
    before = world.codes().count(0x21040001)
    assert not world.service("acquire_service").success
    assert world.codes().count(0x21040001) == before
    assert world.session["paused_reason"] == reason


def test_stand_timeout_keeps_heartbeat_and_sends_one_toggle():
    world = bridge_session()
    response = world.stand(None)
    assert not response.success
    assert world.codes().count(0x21010202) == 1
    assert 20.0 <= world.clock.now - 100.0 < 20.1
    assert world.session["active"]


def test_slow_first_initialization_has_twenty_second_budget():
    def initialization(world, seconds):
        if 0x21010202 in world.codes():
            elapsed = world.clock.now - 100.0
            world.state["basic"] = 17 if elapsed < 12 else 4 if elapsed < 14 else 5 if elapsed < 18 else 6

    world = bridge_session(on_sleep=initialization)
    assert world.stand(None).success
    assert world.clock.now >= 118.0
    assert world.codes().count(0x21010202) == 1


@pytest.mark.parametrize("action", ["disarm", "release_service", "estop_service"])
def test_cancel_during_warmup_prevents_late_toggle(action):
    fired = []

    def cancel(world, seconds):
        if not fired:
            fired.append(True)
            world.service(action)

    world = bridge_session(on_sleep=cancel)
    response = world.stand(None)
    assert not response.success and "cancelled" in response.message
    assert 0x21010202 not in world.codes()


def test_old_posture_worker_cannot_continue_after_release_and_reacquire():
    def reconnect(world, seconds):
        world.service("release_service")
        world.service("claim_service")
        world.service("acquire_service")

    world = bridge_session(on_sleep=reconnect)
    assert not world.stand(None).success
    assert world.session["active"]
    assert 0x21010202 not in world.codes()


def test_new_stream_acquire_cancels_old_posture_without_dropping_heartbeat():
    world = bridge_session(on_sleep=lambda world, seconds: world.service("acquire_service"))
    world.service("acquire_service")
    assert not world.stand(None).success
    assert world.session["active"]
    assert world.codes().count(0x21040001) == 1
    assert 0x21010202 not in world.codes()


def test_prepare_ignores_old_ack_and_keeps_standby_on_failure():
    world = bridge_session()
    world.control["automatic_ack"] = 99.0
    response = world.service("prepare")
    assert not response.success
    assert 0x21010C03 in world.codes()
    assert world.session["active"] and not world.control["armed"]


@pytest.mark.parametrize("action", ["disarm", "release_service", "estop_service"])
def test_cancel_prepare_before_mode_request_cannot_enable(action):
    fired = []

    def cancel(world, seconds):
        if not fired:
            fired.append(True)
            world.service(action)
            world.control["automatic_ack"] = world.clock.now  # A late ACK changes nothing.

    world = bridge_session(on_sleep=cancel)
    assert not world.service("prepare").success
    assert 0x21010C03 not in world.codes()
    assert not world.control["armed"]


def test_late_ack_after_release_cannot_arm_old_prepare():
    def release_after_request(world, code):
        if code == 0x21010C03:
            world.service("release_service")
            world.control["automatic_ack"] = world.clock.now

    world = bridge_session(on_packet=release_after_request)
    assert not world.service("prepare").success
    assert not world.control["armed"] and not world.session["active"]


def test_new_ack_for_current_prepare_can_enable():
    def ack(world, code):
        if code == 0x21010C03:
            world.control["automatic_ack"] = world.clock.now

    world = bridge_session(on_packet=ack)
    assert world.service("prepare").success
    assert world.control["armed"] and world.control["mode_confirmed"]


def test_remote_takeover_cancels_standby_even_when_disarmed():
    def stop(world, seconds):
        world.shutdown = True

    world = bridge_session(on_sleep=stop)
    world.service("acquire_service")
    world.feedback["joystick"] = [0.2, 0.0, 0.0]
    world.scope["watchdog"]()
    assert not world.session["active"]
    assert world.session["paused_reason"] == "remote_takeover"


def test_daemon_starts_standby_without_any_control_stream():
    world = bridge_session()
    world.scope["daemon_standby"]()
    assert world.session["active"]
    assert world.codes().count(0x21040001) == 1
    assert 0x21010202 not in world.codes() and 0x21010C03 not in world.codes()
    assert not world.control["armed"] and world.command == [0.0, 0.0, 0.0]


def test_stream_detach_preserves_heartbeat_and_invalidates_old_motion():
    world = bridge_session()
    world.scope["daemon_standby"]()
    world.control.update(armed=True, mode_confirmed=True)
    world.command[:] = [0.5, 0.1, world.clock.now]
    generation = world.session["generation"]
    assert world.service("detach_service").success
    assert world.session["active"] and world.session["generation"] > generation
    assert not world.control["armed"] and not world.control["mode_confirmed"]
    assert world.command == [0.0, 0.0, 0.0]
    assert world.owner_store.mode == "host"


def test_lost_stream_lease_disarms_without_stopping_daemon_heartbeat():
    world = bridge_session(on_sleep=lambda world, seconds: setattr(world, "shutdown", True))
    world.service("acquire_service")
    generation = world.session["generation"]
    world.control.update(armed=True, mode_confirmed=True)
    world.command[:] = [0.5, 0.1, world.clock.now]
    world.clock.now += 0.36
    world.scope["watchdog"]()
    assert world.session["active"]
    assert not world.control["armed"] and not world.control["mode_confirmed"]
    assert not world.control["stream_attached"]
    assert world.command == [0.0, 0.0, 0.0]
    assert world.session["generation"] > generation
    assert 0x21010202 not in world.codes()


@pytest.mark.parametrize("mode", ["release", "estop", "remote_takeover"])
def test_daemon_restart_and_stream_exit_preserve_explicit_handoff(mode):
    world = bridge_session(owner_mode=mode)
    world.scope["daemon_standby"]()
    assert not world.session["active"] and world.session["paused_reason"] == mode
    assert not world.service("acquire_service").success
    assert world.service("detach_service").success
    assert world.service("disarm").success
    assert not world.stand(None).success
    assert not world.service("prepare").success
    assert world.packets == []
    assert world.owner_store.mode == mode


@pytest.mark.parametrize("mode", ["release", "remote_takeover"])
def test_watchdog_sends_no_packets_after_handoff(mode):
    world = bridge_session(owner_mode=mode,
                           on_sleep=lambda world, seconds: setattr(world, "shutdown", True))
    world.scope["daemon_standby"]()
    world.scope["watchdog"]()
    assert world.packets == []
    assert world.diagnostics[-1]["reason"] == "control_released"


def test_explicit_claim_refuses_protection_and_active_remote():
    world = bridge_session(owner_mode="release")
    world.scope["daemon_standby"]()
    world.state["basic"] = 8
    assert not world.service("claim_service").success
    world.state["basic"] = 1
    world.feedback["joystick"] = [0.1, 0.0, 0.0]
    assert not world.service("claim_service").success
    assert world.packets == [] and world.owner_store.mode == "release"


@pytest.mark.parametrize("basic", [1, 6, 8, 9])
def test_estop_reset_restores_standby_while_disarmed(basic):
    world = bridge_session(owner_mode="estop")
    world.scope["daemon_standby"]()
    world.state["basic"] = basic
    assert world.service("reset_estop_service").success
    assert world.session["active"] and world.session["paused_reason"] == ""
    assert world.owner_store.mode == "host"
    assert world.control["stream_attached"]
    assert not world.control["armed"] and not world.control["mode_confirmed"]
    assert world.command == [0.0, 0.0, 0.0]
    assert 0x21040001 in world.codes()
    assert 0x21010202 not in world.codes()


@pytest.mark.parametrize("reason", ["remote_takeover"])
def test_estop_reset_cannot_override_other_control_owner(reason):
    world = bridge_session(owner_mode=reason)
    world.scope["daemon_standby"]()
    assert not world.service("reset_estop_service").success
    assert world.owner_store.mode == reason and not world.session["active"]
    assert world.packets == []


def test_estop_reset_restores_standby_from_release():
    # A boot/protection cycle leaves owner=release; the console must still be
    # able to restore standby, otherwise reset appears to do nothing.
    world = bridge_session(owner_mode="release")
    world.scope["daemon_standby"]()
    world.state["basic"] = 1
    assert world.service("reset_estop_service").success
    assert world.session["active"] and world.session["paused_reason"] == ""
    assert not world.control["armed"]


def test_emergency_packet_is_sent_even_when_handoff_persistence_fails():
    world = bridge_session()
    world.service("acquire_service")

    def disk_failure(mode):
        raise OSError("disk full")

    world.owner_store.save = disk_failure
    with pytest.raises(OSError, match="disk full"):
        world.service("estop_service")
    assert 0x21010C0E in world.codes()
    assert not world.session["active"] and not world.control["armed"]
