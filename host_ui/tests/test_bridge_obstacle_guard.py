"""Exercise the actual production callbacks/watchdog with fake ROS and UDP."""
import json
from types import SimpleNamespace

import pytest

from host_ui.tests.test_bridge_session import bridge_session
from lite2_sim.hardware.bridge_runtime import OnboardCommandLease


def ready_bridge():
    world = bridge_session(on_sleep=lambda w, seconds: setattr(w, "shutdown", True))
    world.scope["daemon_standby"]()
    world.state.update(basic=6, rpy_deg=[0, 0, 0], velocity_body=[0, 0, 0], angular=[0, 0, 0])
    world.control.update(armed=True, mode_confirmed=True)
    world.command[:] = [0.5, 0.0, world.clock.now]
    return world


def calibrate(world):
    # Synthetic values only; never a real robot's calibration profile.
    world.scope["obstacle_calibration"] = dict(
        calibrated=True, front_m=0.3, rear_m=0.3, half_width_m=0.2,
        margin_m=0.05, reaction_time_s=0.2, linear_decel_m_s2=0.5,
        angular_decel_rad_s2=0.5, max_linear_m_s=1.0, max_angular_rad_s=1.0,
        sensor_timeout_s=0.5, motion_timeout_s=0.3)


def observe(world, **patch):
    observation = dict(valid=True, frame="base_link", received=world.clock.now,
                       points=[], coverage=[[-3, -3], [3, -3], [3, 3], [-3, 3]])
    observation.update(patch)
    world.scope["obstacles_received"](SimpleNamespace(data=json.dumps(observation)))


def tick(world):
    world.scope["watchdog"]()
    assert world.session["active"]  # The near-obstacle gate never drops heartbeat ownership.
    return world.diagnostics[0]


def test_gate_disabled_keeps_only_the_original_execution_gate():
    world = ready_bridge()
    world.scope["OBSTACLE_GATE_ENABLED"] = False
    diagnostic = tick(world)
    assert diagnostic["reason"] == "enabled"
    assert diagnostic["sent"] == [0.5, 0.0]
    assert diagnostic["obstacle_guard"]["reason"] == "gate_disabled"


def test_unknown_calibration_or_missing_producer_blocks_the_production_sender():
    world = ready_bridge()
    diagnostic = tick(world)
    assert diagnostic["sent"] == [0, 0]
    assert diagnostic["reason"] == "obstacle_uncalibrated"
    assert diagnostic["obstacle_guard"]["calibrated"] is False

    world = ready_bridge()
    calibrate(world)
    diagnostic = tick(world)
    assert diagnostic["sent"] == [0, 0]
    assert diagnostic["reason"] == "obstacle_invalid_observation"
    assert diagnostic["obstacle_guard"]["input_error"] == "no_observation"


def test_clear_synthetic_observation_can_reach_sender_after_all_original_gates():
    world = ready_bridge()
    calibrate(world)
    observe(world)
    diagnostic = tick(world)
    assert diagnostic["sent"] == [0.5, 0]
    assert diagnostic["reason"] == "enabled"
    assert diagnostic["obstacle_guard"]["reason"] == "clear"


def test_onboard_command_acceleration_limits_actual_sender_before_geometry_check():
    world = ready_bridge()
    calibrate(world)
    observe(world)
    # Acceleration now comes from the per-command field (UI → host → transport),
    # never from obstacle_calibration (2026-11-22 v4).
    world.scope["command_accel"][:] = [0.2, 0.4]
    lease = world.scope["onboard_lease"] = OnboardCommandLease()
    lease.acquire(world.clock.now)
    world.scope["last_onboard_output"][2] = world.clock.now - 0.1
    world.command[:] = [0.05, 0.1, world.clock.now]
    diagnostic = tick(world)
    assert diagnostic["sent"] == pytest.approx([0.008, 0.016])
    assert diagnostic["obstacle_guard"]["reason"] == "clear"


def _leased_world():
    world = ready_bridge()
    calibrate(world)
    observe(world)
    lease = world.scope["onboard_lease"] = OnboardCommandLease()
    token = lease.acquire(world.clock.now)
    world.control["depth_time"] = world.clock.now
    world.command[:] = [0.0, 0.0, world.clock.now]
    world.scope["last_onboard_output"][:] = [0.0, 0.0, 0.0]
    return world, token


def _velocity(world, token, sequence, **extra):
    request = dict(action="velocity", token=token, sequence=sequence,
                   linear_m_s=0.5, angular_rad_s=0.0,
                   created_monotonic_s=world.clock.now)
    request.update(extra)
    return world.scope["local_control"](request)


def test_per_command_acceleration_reaches_the_sender():
    world, token = _leased_world()
    assert _velocity(world, token, 1, max_accel_m_s2=0.5,
                     max_yaw_accel_rad_s2=0.25)["ok"]
    diagnostic = tick(world)
    assert diagnostic["sent"] == pytest.approx([0.02, 0.0])


def test_obstacle_calibration_cannot_override_per_command_acceleration():
    world, token = _leased_world()
    world.scope["obstacle_calibration"].update(
        max_onboard_forward_accel_m_s2=0.2, max_onboard_yaw_accel_rad_s2=0.4)
    assert _velocity(world, token, 1, max_accel_m_s2=0.5,
                     max_yaw_accel_rad_s2=0.25)["ok"]
    diagnostic = tick(world)
    assert diagnostic["sent"] == pytest.approx([0.02, 0.0])


def test_missing_acceleration_fields_fall_back_to_hard_constants_and_warn_once():
    world, token = _leased_world()
    assert _velocity(world, token, 1)["ok"]
    diagnostic = tick(world)
    # First frame from zero: hard constant 3.0 * 0.04 s = 0.12 m/s.
    assert diagnostic["sent"] == pytest.approx([0.12, 0.0])
    warnings = [event for event in world.events if event[0] == "motion_accel_default"]
    assert len(warnings) == 1
    assert _velocity(world, token, 2)["ok"]
    tick(world)
    assert len([event for event in world.events
                if event[0] == "motion_accel_default"]) == 1


def test_per_command_acceleration_is_clamped_to_the_hard_cap():
    world, token = _leased_world()
    assert _velocity(world, token, 1, max_accel_m_s2=9.0,
                     max_yaw_accel_rad_s2=9.0)["ok"]
    assert world.scope["command_accel"] == [3.0, 3.0]
    diagnostic = tick(world)
    assert diagnostic["sent"] == pytest.approx([0.12, 0.0])


def test_measured_velocity_not_goal_velocity_determines_braking_envelope():
    world = ready_bridge()
    calibrate(world)
    world.command[0] = 0.1
    world.feedback["goal_velocity"] = [0.1, 0, 0]
    world.state["velocity_body"] = [0.5, 0, 0]
    observe(world, points=[[0.65, 0]])
    diagnostic = tick(world)
    assert diagnostic["sent"] == [0, 0]
    assert diagnostic["reason"] == "obstacle_obstacle"


@pytest.mark.parametrize("payload", ["broken JSON", "null", '{"valid":false}',
                                     '{"valid":true,"received":NaN}'])
def test_invalid_callback_immediately_invalidates_old_clear_observation(payload):
    world = ready_bridge()
    calibrate(world)
    observe(world)
    assert world.scope["obstacles"]["observation"] is not None
    world.scope["obstacles_received"](SimpleNamespace(data=payload))
    assert world.scope["obstacles"]["observation"] is None
    assert tick(world)["sent"] == [0, 0]


def test_duplicate_source_frame_cannot_restore_an_invalidated_old_clear():
    world = ready_bridge()
    calibrate(world)
    observe(world)
    observe(world)
    assert world.scope["obstacles"]["error"] == "replayed_source_time"
    assert tick(world)["sent"] == [0, 0]


def test_zero_motion_and_disarmed_standby_are_not_reclassified_as_clear():
    world = ready_bridge()
    world.control["armed"] = False
    diagnostic = tick(world)
    assert diagnostic["sent"] == [0, 0]
    assert diagnostic["reason"] == "disarmed"
    assert diagnostic["obstacle_guard"]["reason"] == "not_evaluated"


def test_cancellation_during_geometry_cannot_send_precomputed_motion():
    world = ready_bridge()
    calibrate(world)
    observe(world)
    original = world.scope["obstacle_guard_velocity"]

    def release(*args):
        computed = original(*args)
        world.service("release_service")
        return computed

    world.scope["obstacle_guard_velocity"] = release
    world.scope["watchdog"]()
    assert world.diagnostics[0]["sent"] == [0, 0]
    assert world.diagnostics[0]["reason"] == "control_released"


def test_slow_geometry_computation_is_discarded_without_sending_nonzero():
    world = ready_bridge()
    calibrate(world)
    observe(world)
    original = world.scope["obstacle_guard_velocity"]

    def slow(*args):
        computed = original(*args)
        world.clock.now += 0.041
        return computed

    world.scope["obstacle_guard_velocity"] = slow
    diagnostic = tick(world)
    assert diagnostic["sent"] == [0, 0]
    assert diagnostic["reason"] == "obstacle_decision_timeout"


def test_production_decision_does_not_hold_heartbeat_or_cancellation_lock():
    world = ready_bridge()
    calibrate(world)
    observe(world)
    original = world.scope["obstacle_guard_velocity"]

    def inspect(*args):
        # RLock.acquire on the same thread would hide accidental locking.
        assert not world.scope["lock"]._is_owned()
        return original(*args)

    world.scope["obstacle_guard_velocity"] = inspect
    assert tick(world)["sent"] == [0.5, 0]


def test_budget_interrupts_geometry_and_replaces_previous_motion_with_zero():
    world = ready_bridge()
    calibrate(world)
    observe(world, points=[[8, 8]] * 2048)
    original_guard = world.scope["obstacle_guard_velocity"]
    original_sender = world.scope["sender"].sendto
    sends = []

    def record_send(packet, address):
        sends.append((world.clock.now, packet))
        original_sender(packet, address)

    world.scope["sender"].sendto = record_send
    world.scope["send"](0.5, 0.0)
    previous_sent_at = world.clock.now

    def work_clock():
        # Deterministic cost per geometry checkpoint. The 2,048-point input
        # would take >1 s to validate without the checks within its loop.
        world.clock.now += 0.0005
        return world.clock.now

    def geometry(request, now, observation, calibration, motion, deadline, clock):
        return original_guard(request, now, observation, calibration, motion,
                              deadline, work_clock)

    world.scope["obstacle_guard_velocity"] = geometry
    diagnostic = tick(world)
    assert diagnostic["reason"] == "obstacle_decision_timeout"
    assert diagnostic["sent"] == [0, 0]
    # The first replacement velocity packet arrives at the in-loop deadline,
    # without traversing the remainder of the large observation.
    first_replacement_at = sends[3][0]
    assert first_replacement_at - previous_sent_at <= 0.02051
    assert not world.scope["lock"]._is_owned()


def test_same_velocity_lease_refresh_during_geometry_preserves_decision():
    world = ready_bridge()
    calibrate(world)
    observe(world)
    original = world.scope["obstacle_guard_velocity"]

    def refresh(*args):
        computed = original(*args)
        world.clock.now += 0.001
        world.command[2] = world.clock.now
        return computed

    world.scope["obstacle_guard_velocity"] = refresh
    assert tick(world)["sent"] == [0.5, 0]


@pytest.mark.parametrize("replacement", [(0.4, 0), (0.5, 0.1), (-0.1, 0)])
def test_changed_motion_request_during_geometry_invalidates_decision(replacement):
    world = ready_bridge()
    calibrate(world)
    observe(world)
    original = world.scope["obstacle_guard_velocity"]

    def change_request(*args):
        computed = original(*args)
        world.command[:] = [*replacement, world.clock.now]
        return computed

    world.scope["obstacle_guard_velocity"] = change_request
    assert tick(world)["reason"] == "decision_invalidated"


def test_calibrated_motion_variation_is_checked_using_bounding_sweeps():
    world = ready_bridge()
    calibrate(world)
    observe(world)
    world.scope["obstacle_calibration"].update(
        motion_linear_error_m_s=0.01, motion_yaw_error_rad_s=0.02)
    original = world.scope["obstacle_guard_velocity"]
    evaluated = []

    def motion_updates(*args):
        evaluated.append(dict(args[4]))
        computed = original(*args)
        world.state["velocity_body"] = [0.000001, 0, 0]
        world.state["angular"] = [0, 0, -0.000001]
        return computed

    world.scope["obstacle_guard_velocity"] = motion_updates
    assert tick(world)["sent"] == [0.5, 0]
    assert [motion["angular_rad_s"] for motion in evaluated] == [-0.02, 0.02]
    assert all(motion["linear_m_s"] == 0.01 for motion in evaluated)


@pytest.mark.parametrize("new_linear,new_yaw", [(0.011, 0), (0, 0.021), (-0.001, 0)])
def test_motion_beyond_calibrated_envelope_during_computation_stops(new_linear, new_yaw):
    world = ready_bridge()
    calibrate(world)
    observe(world)
    world.scope["obstacle_calibration"].update(
        motion_linear_error_m_s=0.01, motion_yaw_error_rad_s=0.02)
    original = world.scope["obstacle_guard_velocity"]

    def change_motion(*args):
        computed = original(*args)
        world.state["velocity_body"] = [new_linear, 0, 0]
        world.state["angular"] = [0, 0, new_yaw]
        return computed

    world.scope["obstacle_guard_velocity"] = change_motion
    assert tick(world)["reason"] == "obstacle_motion_outside_envelope"


def test_new_obstacle_frame_during_computation_invalidates_clear_decision():
    world = ready_bridge()
    calibrate(world)
    observe(world)
    original = world.scope["obstacle_guard_velocity"]

    def new_obstacle(*args):
        computed = original(*args)
        world.clock.now += 0.001
        observe(world, points=[[0.65, 0]])
        return computed

    world.scope["obstacle_guard_velocity"] = new_obstacle
    assert tick(world)["reason"] == "obstacle_input_changed"


@pytest.mark.parametrize("value", [-1, float("nan"), float("inf"), True])
def test_invalid_motion_error_bound_stops(value):
    world = ready_bridge()
    calibrate(world)
    observe(world)
    world.scope["obstacle_calibration"]["motion_linear_error_m_s"] = value
    assert tick(world)["reason"] == "obstacle_invalid_motion_error_bounds"


def test_keepalive_zero_preserves_acceleration_state():
    """A lease-refresh zero must not clear the bridge's slew state."""
    world, _token = _leased_world()
    world.scope["OBSTACLE_GATE_ENABLED"] = False
    world.scope["last_onboard_output"][:] = [0.4, 0.3, world.clock.now - 0.04]
    world.command[:] = [0.0, 0.0, world.clock.now]
    world.scope["command_keepalive"][0] = True

    diagnostic = tick(world)
    assert diagnostic["sent"] == pytest.approx([0.0, 0.0])
    assert world.scope["last_onboard_output"][0] == pytest.approx(0.4)
    assert world.scope["last_onboard_output"][1] == pytest.approx(0.3)

    # The next real frame ramps from the preserved state, not from zero.
    world.shutdown = False
    world.diagnostics.clear()
    world.command[:] = [0.5, 0.5, world.clock.now]
    world.scope["command_keepalive"][0] = False
    diagnostic = tick(world)
    assert abs(diagnostic["sent"][0]) > 0.0
    assert abs(diagnostic["sent"][1]) > 0.0
