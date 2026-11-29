"""Letter-H finish-marker detector, training tool and ROS node contract tests."""
import json
import sys
from pathlib import Path

import numpy as np
import pytest

cv2 = pytest.importorskip("cv2")

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "lite2_sim/controllers/sensor_capture"))

from navigation_core.h_marker import (LABEL, SCHEMA, HMarkerDetector, candidate_boxes,
                                      extract_patch, hog_descriptor, load_model)
from navigation_core.rescue import RescueTargetTracker
from navigation_core.soccer_vision import localize_detections


def letter_frame(letter, scale=2.2, size=(240, 320), background=225):
    width, height = size[1], size[0]
    image = np.full((height, width, 3), background, np.uint8)
    thickness = max(3, int(scale * 3))
    (text_width, text_height), _ = cv2.getTextSize(
        letter, cv2.FONT_HERSHEY_SIMPLEX, scale, thickness)
    x = max(2, (width - text_width) // 2)
    y = min(height - 6, 40 + text_height)
    cv2.putText(image, letter, (x, y), cv2.FONT_HERSHEY_SIMPLEX, scale,
                (18, 18, 18), thickness, cv2.LINE_AA)
    return image, (float(x), float(y - text_height), float(x + text_width), float(y))


def test_candidate_boxes_locates_letter_and_restores_original_scale():
    image, gt = letter_frame("H", scale=2.2, size=(240, 320))
    scaled = cv2.resize(image, (640, 480), interpolation=cv2.INTER_NEAREST)
    boxes = candidate_boxes(scaled, max_width=320)
    assert boxes
    best = max(boxes, key=lambda box: _iou(box, tuple(value * 2 for value in gt[:4])))
    assert _iou(best, tuple(value * 2 for value in gt[:4])) > .5
    assert boxes[0][0] >= 0 and boxes[0][1] >= 0
    assert all(box[2] <= 640 + 1 and box[3] <= 480 + 1 for box in boxes)


def _iou(first, second):
    x1, y1 = max(first[0], second[0]), max(first[1], second[1])
    x2, y2 = min(first[2], second[2]), min(first[3], second[3])
    if x2 <= x1 or y2 <= y1:
        return 0.
    inter = (x2 - x1) * (y2 - y1)
    union = ((first[2] - first[0]) * (first[3] - first[1])
             + (second[2] - second[0]) * (second[3] - second[1]) - inter)
    return inter / union if union > 0 else 0.


def test_patch_and_descriptor_are_fixed_size():
    image, gt = letter_frame("H")
    patch = extract_patch(image, gt)
    assert patch is not None and patch.shape == (64, 64)
    descriptor = hog_descriptor(patch)
    assert descriptor.shape == (1764,)
    assert abs(float(np.linalg.norm(descriptor)) - 1.) < 1e-5
    assert extract_patch(image, (0, 0, 1, 1)) is None


def test_detector_contract_with_injected_scorer():
    image, gt = letter_frame("H")
    detector = HMarkerDetector(score_fn=lambda patch: .91)
    event = detector.detect(image, stamp_s=10., now_s=10.1)
    assert event["schema"] == SCHEMA and event["image_valid"]
    assert event["detections"][0]["label"] == LABEL
    assert abs(event["detections"][0]["confidence"] - .91) < 1e-6
    assert event["detections"][0]["detector"] == "h_marker"
    assert event["proposed_candidates"] >= 1
    stale = detector.detect(image, stamp_s=9., now_s=10.1)
    assert not stale["image_valid"] and stale["detections"] == []
    strict = HMarkerDetector(score_fn=lambda patch: .49, confidence=.5)
    assert strict.detect(image, stamp_s=11., now_s=11.05)["detections"] == []


def test_training_roundtrip_writes_loadable_model(tmp_path, monkeypatch, capsys):
    from lite2_sim.tools.vision import train_h_marker

    frames = tmp_path / "frames"
    frames.mkdir()
    labels = {"frames": {}}
    for index in range(8):
        image, gt = letter_frame("H", scale=1.4 + .2 * index)
        name = "h_%02d.png" % index
        cv2.imwrite(str(frames / name), image)
        labels["frames"][name] = [list(gt)]
    for index, letter in enumerate("BEKMTXAB"):
        image, _ = letter_frame(letter, scale=1.4 + .2 * index)
        cv2.imwrite(str(frames / ("n_%02d.png" % index)), image)
    label_path = tmp_path / "labels.json"
    label_path.write_text(json.dumps(labels), encoding="utf-8")
    output = tmp_path / "model"
    monkeypatch.setattr(sys, "argv", [
        "train_h_marker", "--frames", str(frames), "--labels", str(label_path),
        "--output", str(output), "--val-fraction", ".25", "--seed", "0"])
    assert train_h_marker.main() == 0
    capsys.readouterr()

    meta = json.loads((output / "h_marker.json").read_text(encoding="utf-8"))
    assert meta["schema"] == "lite2-h-marker-model-v1"
    assert meta["score_sign"] in (1., -1.)
    assert (output / meta["svm_file"]).is_file()
    svm, loaded = load_model(output / "h_marker.json")
    assert not svm.empty() and loaded["positives"] >= 2

    detector = HMarkerDetector(output / "h_marker.json")
    fresh, _ = letter_frame("H", scale=2.2)
    event = detector.detect(fresh, stamp_s=3., now_s=3.1)
    assert event["image_valid"] and candidate_boxes(fresh)


def test_h_detection_localizes_and_is_not_a_victim_target():
    image, gt = letter_frame("H")
    detector = HMarkerDetector(score_fn=lambda patch: .9)
    event = detector.detect(image, stamp_s=20., now_s=20.05)
    depth = np.full((240, 320), 2., dtype=float)
    identity = [[1., 0., 0., 0.], [0., 1., 0., 0.],
                [0., 0., 1., 0.], [0., 0., 0., 1.]]
    localized = localize_detections(
        event, depth, dict(fx=200., fy=200., cx=160., cy=120.),
        tf_camera_to_map=identity, depth_stamp_s=20., tf_stamp_s=20., now_s=20.05)
    assert localized["localization_valid"]
    assert localized["detections"][0]["label"] == "h"
    assert len(localized["detections"][0]["xyz_map"]) == 3

    tracker = RescueTargetTracker()
    assert tracker.update(localized, now_s=20.05) == []


def test_finish_marker_node_imports_without_ros():
    from lite2_sim.scripts import run_finish_marker

    assert callable(run_finish_marker.preflight)
    core = run_finish_marker._core_directory()
    assert core.name == "sensor_capture" and core.parent.name == "controllers"