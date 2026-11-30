"""Offline rescue mission, target localization and ingress integration tests."""
import subprocess
import sys
from pathlib import Path
import types

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "lite2_sim/controllers/sensor_capture"))

from navigation_core.rescue import RescueMission, RescueTargetTracker, project_depth_pixel
from navigation_core.soccer_vision import (UltralyticsSoccerDetector, localize_detections,
                                           robust_bbox_depth)


@pytest.fixture
def fake_cv2(monkeypatch):
    """Stand in for opencv so the capture policy is testable without cv2 installed.

    ``.venv-host-tests`` has no opencv; ``EvidenceCapture.save()`` imports ``cv2``
    lazily, so a stub in ``sys.modules`` exercises the real ball-filter/rotation
    logic while skipping actual JPEG encoding.
    """
    class Encoded:
        def tobytes(self):
            return b"fake-jpeg-bytes"

    class Fake:
        IMWRITE_JPEG_QUALITY = 1

        @staticmethod
        def imencode(extension, image, params):
            return True, Encoded()

    monkeypatch.setitem(sys.modules, "cv2", Fake())
    return Fake


def test_ros_evidence_capture_writes_decodable_jpeg(tmp_path):
    cv2 = pytest.importorskip("cv2")
    from lite2_sim.scripts.run_rescue_vision import EvidenceCapture

    capture = EvidenceCapture(tmp_path, limit=10)
    image = np.zeros((32, 48, 3), dtype=np.uint8)
    path = capture.save(image, {"detections": [{"label": "sports_ball"}]})
    assert cv2.imread(path).shape == image.shape


def test_ros_evidence_capture_saves_every_ball_frame(tmp_path, fake_cv2):
    from lite2_sim.scripts.run_rescue_vision import EvidenceCapture

    capture = EvidenceCapture(tmp_path, limit=10)
    image = np.zeros((16, 16, 3), dtype=np.uint8)
    event = {"detections": [{"label": "sports_ball", "confidence": .9,
                              "bbox_xyxy": [0., 0., 8., 8.]}]}
    first = capture.save(image, event)
    # Consecutive ball frames are no longer throttled by a time interval.
    second = capture.save(image, event)
    third = capture.save(image, event)
    assert len({first, second, third}) == 3
    assert {Path(p).name for p in (first, second, third)} == {
        p.name for p in tmp_path.glob("rescue-*.jpg")}


def test_ros_evidence_capture_skips_frames_without_a_ball(tmp_path, fake_cv2):
    from lite2_sim.scripts.run_rescue_vision import EvidenceCapture

    capture = EvidenceCapture(tmp_path, limit=10)
    image = np.zeros((16, 16, 3), dtype=np.uint8)
    assert capture.save(image, {"detections": []}) is None
    assert capture.save(image, {"detections": [{"label": "h"}]}) is None
    assert capture.save(image, {"detections": [{"label": "person", "confidence": .8}]}) is None
    assert capture.save(image, {}) is None
    assert not list(tmp_path.glob("rescue-*.jpg"))


def test_ros_evidence_capture_rotates_oldest_past_the_disk_limit(tmp_path, fake_cv2):
    from lite2_sim.scripts.run_rescue_vision import EvidenceCapture

    capture = EvidenceCapture(tmp_path, limit=3)
    image = np.zeros((16, 16, 3), dtype=np.uint8)
    event = {"detections": [{"label": "sports_ball"}]}
    saved = [capture.save(image, event) for _ in range(6)]
    assert all(saved)
    remaining = {p.name for p in tmp_path.glob("rescue-*.jpg")}
    assert remaining == {Path(p).name for p in saved[-3:]}
    assert len(remaining) == 3


def test_ros_evidence_capture_bounds_preexisting_files_on_restart(tmp_path, fake_cv2):
    from lite2_sim.scripts.run_rescue_vision import EvidenceCapture

    for index in range(5):
        (tmp_path / f"rescue-{index:08d}-legacy{index}.jpg").write_bytes(b"not a real jpeg")
    capture = EvidenceCapture(tmp_path, limit=2)
    assert {p.name for p in tmp_path.glob("rescue-*.jpg")} == {
        "rescue-00000003-legacy3.jpg", "rescue-00000004-legacy4.jpg"}
    image = np.zeros((16, 16, 3), dtype=np.uint8)
    saved = capture.save(image, {"detections": [{"label": "sports_ball"}]})
    assert saved is not None
    remaining = sorted(tmp_path.glob("rescue-*.jpg"), key=lambda p: p.name)
    assert len(remaining) == 2
    assert remaining[-1].name == Path(saved).name


def test_ros_transform_rejects_zero_quaternion_before_conversion():
    import pytest
    from lite2_sim.scripts.run_rescue_vision import camera_transform_matrix

    transform = types.SimpleNamespace(
        rotation=types.SimpleNamespace(x=0., y=0., z=0., w=0.),
        translation=types.SimpleNamespace(x=1., y=2., z=3.))
    with pytest.raises(ValueError, match="quaternion"):
        camera_transform_matrix(transform, lambda q: pytest.fail("invalid rotation converted"))
    transform.rotation.w = 1.
    matrix = camera_transform_matrix(transform, lambda q: np.eye(4))
    np.testing.assert_allclose(matrix[:3, 3], [1., 2., 3.])


def test_nonrigid_transform_preserves_only_2d_detection():
    for index, value in (((0, 0), -1.), ((1, 1), 2.), ((3, 0), .1)):
        transform = np.eye(4)
        transform[index] = value
        result = localize_detections(dict(timestamp_s=1., image_valid=True, detections=[
            dict(pixel=[40, 40], bbox_xyxy=[30, 30, 50, 50])]), np.full((80, 80), 2.),
            dict(fx=100., fy=100., cx=40., cy=40.), tf_camera_to_map=transform,
            depth_stamp_s=1., tf_stamp_s=1., now_s=1.)
        assert result["image_valid"] and not result["localization_valid"]
        assert "xyz_map" not in result["detections"][0]


def test_turning_robot_deduplicates_only_with_observation_time_transform():
    tracker = RescueTargetTracker()
    depth = np.full((80, 80), 2.)
    intrinsics = dict(fx=100., fy=100., cx=40., cy=40.)
    north = np.eye(4)
    north[:3, :3] = [[0, -1, 0], [1, 0, 0], [0, 0, 1]]

    def observation(stamp, pixel, transform, tf_stamp):
        u, v = pixel
        return localize_detections(dict(timestamp_s=stamp, image_valid=True,
            source_camera="front", detections=[dict(label="ball", confidence=.9, pixel=pixel,
                bbox_xyxy=[u-5, v-5, u+5, v+5])]), depth, intrinsics,
            tf_camera_to_map=transform, depth_stamp_s=stamp, tf_stamp_s=tf_stamp, now_s=stamp)

    first = observation(1., [60, 40], np.eye(4), 1.)
    turned = observation(1.2, [40, 20], north, 1.2)
    stale_transform = observation(1.2, [40, 20], np.eye(4), 1.)
    np.testing.assert_allclose(first["detections"][0]["xyz_map"],
                               turned["detections"][0]["xyz_map"])
    assert not stale_transform["localization_valid"]
    assert "xyz_map" not in stale_transform["detections"][0]
    tracker.update(first)
    tracker.update(turned)
    assert len(tracker.snapshot()) == 1
    assert tracker.snapshot()[0]["hits"] == 2


def test_ball_center_offset_follows_viewing_ray_before_map_transform():
    transform = np.eye(4)
    transform[0, 3] = 5.
    result = localize_detections(dict(timestamp_s=1., detections=[
        dict(pixel=[60, 40], bbox_xyxy=[50, 30, 70, 50])]), np.full((80, 80), 2.),
        dict(fx=100., fy=100., cx=40., cy=40.), tf_camera_to_map=transform,
        depth_stamp_s=1., tf_stamp_s=1., now_s=1., ball_radius_m=.11)
    item = result["detections"][0]
    np.testing.assert_allclose(item["xyz_map"], [5.4, 0., 2.])
    ray = np.array([.4, 0., 2.])
    np.testing.assert_allclose(item["ball_center_estimate_xyz_map"],
        np.array(item["xyz_map"]) + .11 * ray / np.linalg.norm(ray))
    assert item["uncertainty_status"] == "not_calibrated"


def test_depth_uses_center_layer_despite_background_majority():
    depth = np.full((80, 80), 3.)
    depth[36:45, 36:45] = 1.2
    bounds = [20, 20, 60, 60]
    assert robust_bbox_depth(depth, bounds) == 1.2
    depth[36:45, 36:45] = 0.
    assert robust_bbox_depth(depth, bounds) is None


def test_partial_depth_localizes_only_the_supported_ball():
    depth = np.zeros((80, 80))
    depth[:40, :40] = 2.
    frame = dict(timestamp_s=1., image_valid=True, detections=[
        dict(label="ball", confidence=.9, bbox_xyxy=[10, 10, 30, 30], pixel=[20, 20]),
        dict(label="ball", confidence=.9, bbox_xyxy=[50, 50, 70, 70], pixel=[60, 60],
             xyz_map=[9., 9., 9.])])
    result = localize_detections(frame, depth, dict(fx=100., fy=100., cx=40., cy=40.),
        tf_camera_to_map=np.eye(4), depth_stamp_s=1., tf_stamp_s=1., now_s=1.)
    assert result["localization_valid"]
    assert "xyz_map" not in result["detections"][1]
    events = RescueTargetTracker().update(result)
    located = [event for event in events if event["type"] == "TargetLocated"]
    assert len(located) == 1 and located[0]["target_id"] == "target-001"


def test_rgb_only_confirmation_preserves_original_location_provenance():
    tracker = RescueTargetTracker()
    candidate = dict(label="ball", confidence=.9, track_id="one", pixel=[10., 10.])
    for stamp in (1., 1.1, 1.2):
        valid = stamp == 1.
        events = tracker.update(dict(timestamp_s=stamp, image_valid=True,
            source_camera="front", map_frame="survey_map", localization_valid=valid,
            detections=[dict(candidate, xyz_map=[1., 2., 0.] if valid else None)]))
        assert any(event["type"] == "TargetLocated" for event in events) == valid
    record = tracker.mark_reported("target-001", 1.2)
    assert record["map_frame"] == "survey_map"
    assert record["location_timestamp_s"] == 1.
    assert record["location_camera"] == "front"


def test_duplicate_camera_stamp_cannot_create_new_candidate_with_changed_boxes():
    tracker = RescueTargetTracker()
    frame = dict(timestamp_s=1., image_valid=True, localization_valid=True,
                 source_camera="camera", detections=[
                     dict(label="ball", confidence=.9, track_id="a", xyz_map=[1., 0., 0.])])
    assert tracker.update(frame)
    changed = dict(frame, detections=[
        dict(label="ball", confidence=.9, track_id="b", xyz_map=[2., 0., 0.])])
    assert tracker.update(changed) == []
    assert tracker.update(dict(changed, timestamp_s=.9)) == []
    assert len(tracker.snapshot()) == 1
    assert len(tracker.update(dict(changed, source_camera="other"))) == 2


def test_calibrated_uncertainty_can_only_narrow_cross_view_merge():
    for sigma, expected_count in ((.01, 2), (.5, 1), (None, 1)):
        tracker = RescueTargetTracker(merge_radius_m=.16)
        for index in range(2):
            tracker.update(dict(timestamp_s=1. + .1*index, image_valid=True,
                source_camera=str(index), localization_valid=True, detections=[dict(
                    label="ball", confidence=.9, xyz_map=[1. + .1*index, 0., 0.],
                    localization_uncertainty_m=sigma)]))
        assert len(tracker.snapshot()) == expected_count
        assert tracker._merge_limit(sigma, sigma) <= .16


def test_reused_visual_id_cannot_move_a_reported_target_to_another_location():
    tracker = RescueTargetTracker()
    for stamp, position in ((1., 1.), (1.1, 1.), (1.2, 1.), (1.3, 2.)):
        events = tracker.update(dict(timestamp_s=stamp, image_valid=True,
            source_camera="front", localization_valid=True, detections=[dict(
                label="ball", confidence=.9, track_id="reused", pixel=[20., 20.],
                xyz_map=[position, 0., 0.])]))
        if stamp == 1.2:
            assert tracker.mark_reported("target-001", stamp)
    assert any(event["type"] == "TargetCandidate" and event["target_id"] == "target-002"
               for event in events)
    original, new = tracker.snapshot()
    assert original["state"] == "REPORTED" and original["xyz_map"] == (1., 0., 0.)
    assert new["xyz_map"] == (2., 0., 0.)


def test_nearby_alternating_balls_with_distinct_track_ids_stay_separate():
    tracker = RescueTargetTracker()
    confirmed = []
    for i in range(6):
        name = "left" if i % 2 == 0 else "right"
        events = tracker.update(dict(timestamp_s=1. + .1*i, image_valid=True,
            source_camera="front", localization_valid=True, detections=[dict(
                label="ball", confidence=.9, track_id=name, xyz_map=[1. + .1*(i % 2), 2., 0.])]))
        confirmed.extend(event["target_id"] for event in events if event["type"] == "TargetConfirmed")
    assert confirmed == ["target-001", "target-002"]


def test_reported_ball_reacquires_same_id_without_a_second_report():
    tracker = RescueTargetTracker()
    mission = RescueMission()
    for stamp in (1., 1.1, 1.2, 4.):
        if stamp == 4.:
            lost = tracker.expire(3.5)
            assert len(lost) == 1
            assert mission.handle_target_event(lost[0])["state"] == "LOST"
        events = tracker.update(dict(timestamp_s=stamp, image_valid=True, localization_valid=True,
            detections=[dict(label="ball", confidence=.9, xyz_map=[1., 2., 0.])]))
        for event in events:
            mission.handle_target_event(event)
        if stamp == 1.2:
            assert tracker.mark_reported("target-001", stamp)
    assert [event["type"] for event in events] == ["TargetLocated", "TargetReacquired"]
    assert mission.target_states["target-001"]["state"] == "REPORTED"
    assert tracker.mark_reported("target-001", 4.) is None


def test_confirmation_uses_recent_unique_frames_and_expires_spatial_candidate():
    tracker = RescueTargetTracker(candidate_timeout_s=1.)

    def frame(stamp):
        return tracker.update(dict(timestamp_s=stamp, image_valid=True,
            localization_valid=True, detections=[
                dict(label="ball", confidence=.9, xyz_map=[1., 2., 0.])]))

    for stamp in (1., 1., 1.7, 2.4):
        assert all(event["type"] != "TargetConfirmed" for event in frame(stamp))
    expired = frame(4.)
    assert any(event["type"] == "TargetLost" for event in expired)
    assert any(event["type"] == "TargetCandidate" for event in expired)
    frame(4.1)
    assert any(event["type"] == "TargetConfirmed" for event in frame(4.2))


def test_mission_navigation_recovery_confirmation_resume_and_completion():
    mission = RescueMission(max_retries=1)
    assert mission.start()["state"] == "perceiving"
    assert mission.select_goal((1., 2.))["state"] == "navigating"
    assert mission.navigation_result(arrived=False, failure="dead_end")["state"] == "recovering"
    assert mission.select_goal((1., -2.))["state"] == "navigating"
    mission.navigation_result(arrived=True)
    target = dict(target_id="victim-001", xyz_map=[2., 0., 0.])
    mission.target_confirmed(target)
    assert mission.snapshot()["targets"] == [target]
    assert mission.resume_search()["state"] == "perceiving"
    assert mission.select_goal(None)["state"] == "completed"


def test_depth_projection_and_multi_frame_duplicate_merge():
    identity = [[1., 0., 0., 0.], [0., 1., 0., 0.],
                [0., 0., 1., 0.], [0., 0., 0., 1.]]
    xyz = project_depth_pixel(320, 240, 2., dict(fx=500., fy=500., cx=320., cy=240.), identity)
    assert xyz == (0., 0., 2.)
    tracker = RescueTargetTracker(min_frames=3)
    candidate = dict(label="football", confidence=.8, track_id="cam-track-1",
        bbox_xyxy=[310., 230., 330., 250.], pixel=[320., 240.])
    events = []
    for index, stamp in enumerate((1.1, 1.2, 1.3)):
        events.extend(tracker.update(dict(timestamp_s=stamp, source_camera="cam", image_valid=True,
            depth_valid=index > 0, localization_valid=index > 0,
            detections=[dict(candidate, xyz_map=xyz if index > 0 else None)])))
    assert any(event["type"] == "TargetConfirmed" for event in events)
    assert any(event["type"] == "TargetLocated" for event in events)
    duplicate_events = tracker.update(dict(timestamp_s=1.4, source_camera="other", image_valid=True,
        depth_valid=True, localization_valid=True,
        detections=[dict(candidate, track_id="other-track", xyz_map=(.1, 0., 2.))]))
    assert not any(event["type"] in ("TargetCandidate", "TargetConfirmed") for event in duplicate_events)
    assert len(tracker.snapshot()) == 1
    distinct = tracker.update(dict(timestamp_s=1.5, source_camera="other", image_valid=True,
        depth_valid=True, localization_valid=True,
        detections=[dict(candidate, track_id="third-track", xyz_map=(.3, 0., 2.))]))
    assert len(tracker.snapshot()) == 2, "spatially separate nearby balls must remain distinct"


def test_importing_base_navigation_does_not_load_scan_adapter():
    core = Path(__file__).resolve().parents[1] / "controllers" / "sensor_capture"
    code = ("import sys; sys.path.insert(0, %r); "
            "from navigation_core.pure_pursuit import tracking_command; "
            "assert 'navigation_core.scan_adapter' not in sys.modules") % str(core)
    subprocess.run([sys.executable, "-c", code], check=True)


def test_labeled_detection_metric_counts_false_positives_and_misses():
    import importlib.util
    metrics_path = Path(__file__).resolve().parents[1] / "tools" / "vision" / "evaluate_soccer_labels.py"
    spec = importlib.util.spec_from_file_location("evaluate_soccer_labels", metrics_path)
    evaluator = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(evaluator)
    score = evaluator.score_frame(
        [dict(bbox_xyxy=[0., 0., 10., 10.], confidence=.9),
         dict(bbox_xyxy=[30., 30., 40., 40.], confidence=.8)],
        [(0., 0., 10., 10.), (20., 20., 25., 25.)])
    assert score["tp"] == 1 and score["fp"] == 1 and score["fn"] == 1


@pytest.mark.parametrize("ball_label, other_label", [("ball", "rock"), ("soccer_ball", "finish_h")])
def test_detector_adapter_routes_classes_and_skips_stale_frame(monkeypatch, ball_label, other_label):
    class Value:
        def __init__(self, value): self.value = value
        def item(self): return self.value
        def tolist(self): return self.value

    class Box:
        def __init__(self, class_id, confidence, bbox):
            self.cls = Value(class_id)
            self.conf = Value(confidence)
            self.xyxy = [Value(bbox)]

    class Model:
        def __init__(self, path, task):
            assert task == "detect"
            self.overrides = {}

        @property
        def names(self):
            assert self.overrides["device"] == "cpu"
            return {0: ball_label, 1: other_label}

        def predict(self, **kwargs): return [types.SimpleNamespace(boxes=[
            Box(0, .82, [10., 20., 50., 60.]), Box(1, .44, [5., 6., 70., 80.])])]

    monkeypatch.setitem(sys.modules, "ultralytics", types.SimpleNamespace(YOLO=Model))
    detector = UltralyticsSoccerDetector("model.onnx", device="cpu")
    frame = np.zeros((100, 100, 3), dtype=np.uint8)
    event = detector.detect(frame, stamp_s=5., now_s=5.05, frame_id="camera_color_optical_frame")
    assert event["image_valid"]
    assert [item["label"] for item in event["detections"]] == ["sports_ball"]
    assert event["detections"][0]["track_id"]
    assert [item["label"] for item in event["other_detections"]] == [other_label]
    assert detector.class_policy == f"trained ball category: {ball_label}"
    stale = detector.detect(frame, stamp_s=4., now_s=5., frame_id="camera_color_optical_frame")
    assert not stale["image_valid"] and stale["detections"] == []
    assert stale.get("other_detections", []) == []


def test_robust_rgbd_localization_and_observation_time_tf_rejection():
    depth = np.full((80, 80), 2., dtype=float)
    depth[:10, :] = 0.
    assert robust_bbox_depth(depth, (20, 20, 60, 60)) == 2.
    identity = [[1., 0., 0., 0.], [0., 1., 0., 0.],
                [0., 0., 1., 0.], [0., 0., 0., 1.]]
    frame = dict(timestamp_s=10., source_camera="d435_color_optical_frame", frame_id="color",
        image_valid=True, detections=[dict(label="sports_ball", confidence=.9,
            bbox_xyxy=[20., 20., 60., 60.], pixel=[40., 40.])])
    localized = localize_detections(frame, depth, dict(fx=100., fy=100., cx=40., cy=40.),
        tf_camera_to_map=identity, depth_stamp_s=10., tf_stamp_s=10., now_s=10.1)
    assert localized["localization_valid"]
    assert localized["detections"][0]["xyz_map"] == [0., 0., 2.]
    stale_tf = localize_detections(frame, depth, dict(fx=100., fy=100., cx=40., cy=40.),
        tf_camera_to_map=identity, depth_stamp_s=10., tf_stamp_s=9., now_s=10.1)
    assert stale_tf["depth_valid"] and not stale_tf["localization_valid"]
    assert "xyz_map" not in stale_tf["detections"][0]
    stale_depth = localize_detections(frame, depth, dict(fx=100., fy=100., cx=40., cy=40.),
        tf_camera_to_map=identity, depth_stamp_s=9., tf_stamp_s=10., now_s=10.1)
    assert not stale_depth["depth_valid"] and not stale_depth["localization_valid"]


def test_target_lifecycle_keeps_unlocated_candidate_and_deduplicates_cross_view():
    tracker = RescueTargetTracker(min_frames=3)
    events = []
    for index in range(3):
        events.extend(tracker.update(dict(timestamp_s=20.+index*.1,
            source_camera="front_rgb", image_valid=True, depth_valid=False,
            localization_valid=False, detections=[dict(label="sports_ball", confidence=.8,
                track_id="temp-1", bbox_xyxy=[1., 1., 11., 11.])])))
    assert [event["type"] for event in events].count("TargetCandidate") == 1
    assert any(event["type"] == "VerificationRequested" for event in events)
    assert any(event["type"] == "TargetConfirmed" for event in events)
    reported = tracker.mark_reported("target-001", 20.3)
    assert reported["localization_status"] == "UNLOCATED"
    events = tracker.update(dict(timestamp_s=21., source_camera="rear_rgb", image_valid=True,
        depth_valid=True, localization_valid=True, map_frame="map", detections=[dict(
            label="football", confidence=.9, track_id="other-camera-id", xyz_map=[1., 2., 0.])]))
    assert len(tracker.snapshot()) == 2


def _stamped_depth(value, frame="color", width=320, height=240, encoding="16UC1"):
    class Stamp:
        def __init__(self, seconds): self.seconds = seconds
        def __sub__(self, other): return Delta(self.seconds - other.seconds)
        def to_sec(self): return self.seconds
    class Delta:
        def __init__(self, seconds): self.seconds = seconds
        def to_sec(self): return self.seconds
    return types.SimpleNamespace(
        header=types.SimpleNamespace(stamp=Stamp(value), frame_id=frame),
        width=width, height=height, encoding=encoding)


def test_aligned_depth_frame_requires_matching_frame_size_stamp_and_encoding():
    from navigation_core.soccer_vision import aligned_depth_frame

    stamp = _stamped_depth(10.).header.stamp
    info = types.SimpleNamespace(header=types.SimpleNamespace(frame_id="color"),
                                 width=320, height=240)
    good = _stamped_depth(10.02)
    assert aligned_depth_frame([good], stamp, frame="color", width=320, height=240,
                               camera_info=info) is good
    assert aligned_depth_frame([], stamp, frame="color", width=320, height=240,
                               camera_info=info) is None
    assert aligned_depth_frame([_stamped_depth(10.5)], stamp, frame="color", width=320,
                               height=240, camera_info=info) is None
    assert aligned_depth_frame([_stamped_depth(10.02, frame="depth")], stamp,
                               frame="color", width=320, height=240,
                               camera_info=info) is None
    assert aligned_depth_frame([_stamped_depth(10.02, width=640)], stamp, frame="color",
                               width=320, height=240, camera_info=info) is None
    assert aligned_depth_frame([_stamped_depth(10.02, encoding="8UC1")], stamp,
                               frame="color", width=320, height=240,
                               camera_info=info) is None
    assert aligned_depth_frame([good], stamp, frame="color", width=320, height=240,
                               camera_info=None) is None
