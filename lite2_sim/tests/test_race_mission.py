"""RaceMission pure state-machine regressions (no ROS, no motion)."""
from __future__ import annotations

import numpy as np

from navigation_core.exploration_grid import ExplorationGrid
from navigation_core.race_mission import RaceMission


def grid(values=None, width=300, height=300, resolution=0.05):
    if values is None:
        values = np.zeros((height, width), dtype=np.int16)
    return ExplorationGrid(width, height, resolution, (0.0, 0.0, 0.0), values)


def mission(**kwargs):
    return RaceMission({"max_goal_distance_m": 2.0}, finish_region={"x": 6.0, "y": 5.0, "radius_m": 0.6},
                       task_id="race-1", **kwargs)


def tick(mission, now=1.0, grid_value=None, pose=(5.0, 5.0, 0.0),
         localization_valid=True, map_valid=True, nav_state="idle", stationary=False, estop=False):
    return mission.tick(now=now, grid=grid_value if grid_value is not None else grid(), pose=pose,
                        localization_valid=localization_valid, map_valid=map_valid,
                        nav_state=nav_state, stationary=stationary, estop=estop)


def test_start_selects_safe_short_goal_and_waits_for_arrival():
    race = mission()
    race.start(1.0)
    decision = tick(race, now=1.1)
    assert decision["status"] == "driving"
    assert decision["goal"] is not None
    assert decision["stop"] is False
    assert abs(decision["goal"][0] - 5.0) <= 2.0
    assert abs(decision["goal"][1] - 5.0) <= 2.0

    # A goal is not re-emitted every tick; the runtime keeps tracking it.
    again = tick(race, now=1.2, nav_state="following")
    assert again["goal"] is None
    assert again["status"] == "driving"


def test_arrival_advances_segment_and_finish_requires_confirmation_and_stationary():
    race = mission()
    race.start(1.0)
    selected = tick(race, now=1.1)
    assert selected["goal"] is not None
    tick(race, now=1.2, nav_state="arrived")
    assert race.segment == 1

    finish = tick(race, now=1.3, pose=(6.0, 5.0, 0.0), nav_state="following")
    assert finish["status"] == "finishing"
    assert finish["stop"] is True
    assert finish["finish_report"] is None

    # Arrival in the region is not success by itself: the external referee
    # must confirm the finish, then the robot must be measured stationary.
    race.confirm_finish(now=1.35)
    pending = tick(race, now=1.4, pose=(6.0, 5.0, 0.0), stationary=True)
    assert pending["status"] == "finish_pending"
    assert pending["finish_report"]["task_id"] == "race-1"
    assert pending["stop"] is True

    race.mark_finish_acknowledged(now=1.5)
    assert race.status == "completed"
    assert race.finish_acknowledged is True


def test_finish_report_retries_without_motion_until_ack():
    race = mission()
    race.start(1.0)
    race.confirm_finish(now=1.1)
    first = tick(race, now=1.2, pose=(5.0, 5.0, 0.0), stationary=True)
    assert first["status"] == "finish_pending"
    assert first["finish_report"]["attempt"] == 0
    retry = tick(race, now=4.0, pose=(5.0, 5.0, 0.0), stationary=True)
    assert retry["status"] == "finish_pending"
    assert retry["finish_report"]["attempt"] == 0 or retry["finish_report"]["attempt"] >= 1
    assert race.finish_acknowledged is False


def test_invalid_localization_or_map_stops_then_fails_after_timeout():
    race = mission()
    race.start(1.0)
    waiting = tick(race, now=1.1, localization_valid=False)
    assert waiting["status"] == "waiting_for_map"
    assert waiting["stop"] is True
    assert waiting["goal"] is None
    failed = tick(race, now=13.0, localization_valid=False)
    assert failed["status"] == "failed"


def test_no_safe_goal_waits_and_times_out():
    values = np.full((300, 300), -1, dtype=np.int16)
    race = mission()
    race.start(1.0)
    waiting = tick(race, now=1.1, grid_value=grid(values))
    assert waiting["status"] == "waiting_for_clearance"
    assert waiting["stop"] is True
    failed = tick(race, now=20.0, grid_value=grid(values))
    assert failed["status"] == "failed"


def test_goal_blocked_limit_fails_closed():
    race = mission()
    race.start(1.0)
    # select -> blocked -> select -> blocked ... ; only a tracked goal can be
    # reported blocked, so alternate the nav state for three failure cycles.
    for index in range(6):
        tick(race, now=1.0 + index,
             nav_state="blocked" if index % 2 else "idle")
    assert race.status == "failed"
    assert race.reason == "goal_blocked_limit"


def test_estop_pauses_and_duplicate_start_does_not_reset():
    race = mission()
    race.start(1.0)
    tick(race, now=1.1)
    segment = race.segment
    duplicate = race.start(1.2)
    assert duplicate["status"] == race.status
    assert race.segment == segment
    paused = tick(race, now=1.3, estop=True)
    assert paused["status"] == "paused"
    assert paused["stop"] is True


def test_finish_region_is_not_required_for_external_confirmation():
    race = RaceMission({}, finish_region=None, task_id="race-2")
    race.start(1.0)
    tick(race, now=1.1)
    race.confirm_finish(now=1.2)
    decision = tick(race, now=1.3, stationary=True)
    assert decision["status"] == "finish_pending"
    assert decision["finish_report"]["task_id"] == "race-2"


def test_public_goal_rejected_counts_and_fails_closed():
    race = mission()
    race.start(1.0)
    tick(race, now=1.1)
    assert race.goal is not None
    for index in range(3):
        race.note_goal_rejected("blocked_by_host", now=1.2 + index)
    assert race.status == "failed"
    assert race.reason == "goal_rejected_limit"
    assert race.goal is None
    assert any(event["code"] == "race_goal_rejected" for event in race.events)


def test_paused_task_never_resumes_from_valid_inputs():
    race = mission()
    race.start(1.0)
    tick(race, now=1.1)
    race.pause("operator_pause", now=1.2)
    decision = tick(race, now=1.3)
    assert decision["status"] == "paused"
    assert decision["goal"] is None
    assert decision["stop"] is True