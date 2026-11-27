"""Offline end-to-end rescue task checks using synthetic, labeled inputs.

Run from the repository root with ``python lite2_sim/tools/verify_rescue_replay.py``.
Optional public RGB frames run through the detector. Navigation, depth and TF
remain synthetic. No Windows UI, ROS master or robot SDK is required.
"""
from __future__ import annotations

import json
import math
import sys
import argparse
from pathlib import Path
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "lite2_sim/controllers/sensor_capture"))

from host_ui.app.nav import PointNavigator
from host_ui.app.types import GridMap
from navigation_core.pure_pursuit import PurePursuitController
from navigation_core.rescue import RescueMission, RescueTargetTracker
from navigation_core.soccer_vision import localize_detections


def drive_to_goal(navigator, grid, pose, start_s, step_s=.1):
    traversed = 0.
    for step in range(1, 1601):
        suggestion = navigator.update(start_s + step * step_s, pose, grid)
        if navigator.state == "arrived":
            return dict(steps=step, step_s=step_s, distance_m=traversed,
                        final_pose=list(pose), model="kinematic_point")
        assert suggestion is not None, navigator.state
        linear, angular = suggestion
        x, y, heading_deg = pose
        midpoint = math.radians(heading_deg) + angular * step_s / 2.
        distance = linear * step_s
        pose = (x + distance * math.cos(midpoint), y + distance * math.sin(midpoint),
                heading_deg + math.degrees(angular * step_s))
        assert grid.at(*grid.world_to_index(*pose[:2])) == 0
        traversed += abs(distance)
    raise AssertionError((navigator.state, pose))


def run(weights=None, images=(), device=None):
    # Synthetic 12x10 m map. Two vertical walls with alternating openings force
    # an S-shaped route. The planner receives only this observed grid.
    width, height, resolution = 120, 100, .1
    grid = GridMap(width, height, resolution, (-6., -5., 0.),
                   data=bytes(width * height), name="synthetic_rescue_map")
    for x, opening in ((48, range(18, 36)), (76, range(64, 82))):
        for y in range(height):
            if y not in opening:
                grid.set(x, y, 100)
    start, goal = (-4.5, 0., 0.), (4.5, 0.)
    navigator = PointNavigator(dict(shared_exploration_core_enabled=True,
        inflate_m=.2, allow_unknown=False, max_speed_m_s=.2,
        max_yaw_rad_s=.7, lookahead_m=.35, tolerance_m=.1, stuck_timeout_s=12.),
        dict(max_forward_m_s=.25, max_yaw_rad_s=.8))
    ok, message = navigator.set_goal(*goal, None, grid, start, 1.)
    assert ok, message
    path = navigator.snapshot().path
    assert len(path) >= 4, "S-shaped obstacle course did not produce a detour"
    command = navigator.update(1.04, start, grid)
    assert command and (abs(command[0]) > 1e-6 or abs(command[1]) > 1e-6)

    # A newly observed fixed obstacle on the route makes the immediate update
    # stop while the shared navigator rechecks/replans.
    obstacle = path[min(2, len(path) - 1)]
    cell = grid.world_to_index(obstacle[0], obstacle[1])
    grid.set(*cell, 100)
    blocked_command = navigator.update(1.08, start, grid)
    assert blocked_command == (0.0, 0.0), "newly blocked route must stop before replanning"

    grid.set(*cell, 0)
    assert navigator.set_goal(*goal, None, grid, start, 10.)[0]
    s_curve_replay = drive_to_goal(navigator, grid, start, 10.)

    # Task-level dead-end: failed navigation enters recovery, then a reachable
    # alternate frontier resumes navigation. Continue on a fresh route after
    # the blocked route is rejected.
    mission = RescueMission(max_retries=2)
    mission.start()
    continue_nav = PointNavigator(dict(shared_exploration_core_enabled=True,
        inflate_m=.2, allow_unknown=False, max_speed_m_s=.2,
        max_yaw_rad_s=.7, lookahead_m=.35, tolerance_m=.1),
        dict(max_forward_m_s=.25, max_yaw_rad_s=.8))
    for row in range(18, 36):
        grid.set(48, row, 100)
    unreachable_goal = (1., 1.)
    mission.select_goal(unreachable_goal)
    reachable, planning_reason = continue_nav.set_goal(*unreachable_goal, None, grid, start, 2.)
    assert not reachable and planning_reason
    assert continue_nav.update(2.02, start, grid) in (None, (0., 0.))
    assert mission.navigation_result(arrived=False, failure=planning_reason)["state"] == "recovering"
    continue_goal = (-3.5, 4.)
    assert continue_nav.set_goal(*continue_goal, None, grid, start, 2.)[0]
    mission.select_goal(continue_goal)
    before_vision = continue_nav.update(2.04, start, grid)
    assert before_vision and (abs(before_vision[0]) > 1e-6 or abs(before_vision[1]) > 1e-6)

    # Synthetic RGB-D and observation-time TF; three frames produce a lifecycle
    # of candidate, verification, located, confirmed and one report.
    import numpy as np
    from navigation_core.soccer_vision import robust_bbox_depth
    intrinsics = dict(fx=500., fy=500., cx=320., cy=240.)
    identity = [[1., 0., 0., 0.], [0., 1., 0., 0.], [0., 0., 1., 0.], [0., 0., 0., 1.]]
    depth = np.full((480, 640), 2., dtype=float)
    detector = None
    if weights:
        import cv2
        from navigation_core.soccer_vision import UltralyticsSoccerDetector
        if len(images) != 3 or len({Path(path).resolve() for path in images}) != 3:
            raise ValueError("provide three distinct ordered RGB frames")
        detector = UltralyticsSoccerDetector(weights, device=device)
    tracker = RescueTargetTracker(min_frames=3)
    target_events = []
    detection_frames = []
    for index in range(3):
        stamp = 3. + index * .1
        detector_frame = dict(schema="lite2-target-detection-v1", timestamp_s=stamp,
            source_camera="d435_color_optical_frame", frame_id="color", image_valid=True,
            detections=[dict(label="sports_ball", confidence=.91, track_id="synthetic-track-1",
                bbox_xyxy=[310., 230., 330., 250.], pixel=[320., 240.])])
        if detector:
            image = cv2.imread(images[index])
            if image is None:
                raise ValueError("cannot decode " + images[index])
            height, width = image.shape[:2]
            depth = np.full((height, width), 2., dtype=float)
            intrinsics = dict(fx=500., fy=500., cx=width / 2, cy=height / 2)
            detector_frame = detector.detect(image, stamp_s=stamp, now_s=stamp,
                frame_id=Path(images[index]).name)
        rgbd = localize_detections(detector_frame, depth, intrinsics,
            tf_camera_to_map=identity, depth_stamp_s=stamp, tf_stamp_s=stamp,
            now_s=stamp, map_frame="map")
        assert rgbd["localization_valid"]
        detection_frames.append(rgbd)
        target_events.extend(tracker.update(rgbd))
    confirmation = next((event for event in target_events if event["type"] == "TargetConfirmed"), None)
    assert confirmation, "three observations did not confirm one target: %r" % tracker.snapshot()
    located = next(event for event in target_events if event["type"] == "TargetLocated")
    assert located["xyz_map"][2] == 2.
    report = tracker.mark_reported(confirmation["target_id"], confirmation["timestamp_s"])
    assert report is not None
    target_events.append(report)
    target_events.extend(tracker.update(rgbd))
    target_events.extend(tracker.update(dict(rgbd, timestamp_s=3.3, source_camera="replay_second_view")))
    assert len(tracker.snapshot()) == 1
    assert sum(event["type"] == "TargetConfirmed" for event in target_events) == 1
    mission.target_confirmed(dict(confirmation, localization_status="LOCATED", xyz_map=located["xyz_map"]))
    mission.target_reported(report)
    assert mission.snapshot()["targets"][0]["status"] == "REPORTED"
    assert mission.resume_search()["state"] == "perceiving"
    assert continue_nav.state == "following", "visual confirmation must not cancel active navigation"
    after_vision = continue_nav.update(2.08, start, grid)
    assert after_vision == before_vision, "target events must not inject an unapproved turn"
    assert tracker.mark_reported(confirmation["target_id"], 3.4) is None
    mission.select_goal(continue_goal)
    after_report_replay = drive_to_goal(continue_nav, grid, start, 2.08)
    assert mission.navigation_result(arrived=True)["state"] == "perceiving"

    # Missing depth and stale observation-time TF preserve only an unlocated
    # candidate; they never produce a fabricated map point.
    no_depth = dict(schema="lite2-target-detection-v1", timestamp_s=4.,
        source_camera="d435_color_optical_frame", image_valid=True, detections=[dict(
            label="sports_ball", confidence=.9, track_id="no-depth", bbox_xyxy=[1., 1., 11., 11.],
            pixel=[6., 6.])])
    unlocated = localize_detections(no_depth, None, intrinsics, tf_camera_to_map=identity,
        depth_stamp_s=4., tf_stamp_s=4., now_s=4.)
    assert not unlocated["depth_valid"] and "xyz_map" not in unlocated["detections"][0]
    stale_tf = localize_detections(no_depth, depth, intrinsics, tf_camera_to_map=identity,
        depth_stamp_s=4., tf_stamp_s=2., now_s=4.)
    assert stale_tf["depth_valid"] and not stale_tf["localization_valid"]
    # An empty frontier list is an explicit task end.
    assert mission.select_goal(None)["state"] == "completed"

    # Depth loss / stale pose returns a zero velocity suggestion.
    now = 5.
    observation = SimpleNamespace(timestamp_s=now, pose_map=(0., 0., 0.),
        pose_map_valid=True, validity={"pose_map": True}, pose_map_timestamp_s=now - 2.,
        path=((0., 0.), (1., 0.)), path_frame_id="map", map_frame_id="map",
        velocity_body=(0., 0.), goal=(1., 0.), map_version="synthetic")
    stopped = PurePursuitController({"observation_timeout_s": .3}).step(observation)
    assert stopped.command.is_zero and stopped.status == "stale_observation"

    return dict(schema="lite2-rescue-offline-v1",
        source="public_rgb_with_synthetic_navigation_depth_tf" if detector else "synthetic_inputs_only",
        windows_ui_required=False, motion_output_enabled=False,
        detector_executed=detector is not None, weights=weights, rgb_frames=list(images),
        detection_fixture="model boxes + synthetic aligned depth + identity TF" if detector else
            "synthetic boxes + synthetic aligned depth + identity TF",
        checks=dict(base_route=True, s_curve_nonzero_suggestion=True, s_curve_arrived=True,
            newly_blocked_route_stops=True, dead_end_recovery=True,
            football_depth_localization=True, multi_frame_confirmation=True,
            duplicate_target_merge=True, result_recorded_and_search_resumed=True,
            navigation_continues_after_target=True, no_unapproved_vision_turn=True,
            missing_depth_unlocated=True, stale_tf_unlocated=True,
            task_end_condition=True, stale_sensor_pose_zero_suggestion=True),
        planned_path_points=len(path), path_length_m=round(sum(math.dist(a, b)
            for a, b in zip(path, path[1:])), 3), initial_command=list(command),
        blocked_command=list(blocked_command), confirmed_target=mission.snapshot()["targets"][0],
        navigation_before_report=list(before_vision), navigation_after_report=list(after_vision),
        s_curve_replay=s_curve_replay, after_report_replay=after_report_replay,
        dead_end_replay=dict(unreachable_goal=list(unreachable_goal), planner_reason=planning_reason,
                             alternate_goal=list(continue_goal)),
        target_events=target_events, detection_frames=detection_frames,
        rescue_final_state=mission.snapshot()["state"],
        claims="software replay only; no real-image detection accuracy or robot acceptance")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--out", default=None, help="optional JSON acceptance artifact")
    parser.add_argument("--weights")
    parser.add_argument("--images", nargs=3, default=())
    parser.add_argument("--device")
    args = parser.parse_args()
    result = run(args.weights, args.images, args.device)
    serialized = json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False)
    if args.out:
        target = Path(args.out)
        if not target.is_absolute():
            target = ROOT / target
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_text(serialized, encoding="utf-8")
    print(serialized)
