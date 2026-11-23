from lite2_sim.onboard.readiness import derive


def status(obstacle_reason="source_missing"):
    return {
        "connected": True,
        "map_health": {"valid": True},
        "localization": {"valid": True},
        "sensors": {"lidar": {"valid": True}, "depth": {"valid": True}},
        "execution": {"obstacle_guard": {"reason": obstacle_reason, "calibrated": True}},
    }


def test_obstacle_source_only_blocks_nonzero_velocity():
    result = derive(status(), "execute", bridge_armed=False, owns_control=False)
    assert result["arm_allowed"] is True
    assert result["velocity_allowed"] is False
    assert result["blocking"]["arm"] is None
    assert result["obstacle_source"] == "missing"
    assert "obstacle_source_missing" in result["velocity_blocking"]


def test_clear_guard_can_reach_motion_guard_stage():
    result = derive(
        status("clear"), "execute", bridge_armed=True, owns_control=True)
    assert result["velocity_allowed"] is True
    assert result["stage"] == "MOTION_GUARD_READY"
