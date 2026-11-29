"""OpenCV-DNN ONNX backend: letterbox, decoding, NMS and event contract."""
import sys
from pathlib import Path

import numpy as np
import pytest

cv2 = pytest.importorskip("cv2")

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "lite2_sim/controllers/sensor_capture"))

from navigation_core.soccer_vision import (OnnxSoccerDetector, decode_yolov8,
                                           letterbox_bgr, runtime_label)

MODEL = ROOT / "research/rescue_vision/weights/yolov8n_ball_h_public1k_20261127.onnx"
requires_model = pytest.mark.skipif(not MODEL.is_file(), reason="ONNX weights not present")


def yolo_output(anchors):
    array = np.zeros((1, 6, len(anchors)), np.float32)
    for index, values in enumerate(anchors):
        array[0, :4, index] = values[:4]
        array[0, 4:, index] = values[4:]
    return array


def test_letterbox_keeps_aspect_and_reports_offsets():
    canvas, scale, pad_x, pad_y = letterbox_bgr(np.zeros((240, 320, 3), np.uint8), 640)
    assert canvas.shape == (640, 640, 3)
    assert scale == 2. and pad_x == 0 and pad_y == 80
    assert canvas[0, 0].tolist() == [114, 114, 114]
    assert canvas[100, 100].tolist() == [0, 0, 0]


def test_decode_maps_classes_and_suppresses_overlaps():
    output = yolo_output([
        (320., 320., 40., 40., .9, .1),
        (322., 320., 40., 40., .8, .1),
        (500., 300., 60., 30., .05, .7),
    ])
    boxes, scores, class_ids = decode_yolov8(output, confidence=.5, iou=.45,
                                             class_names=("soccer_ball", "finish_h"))
    assert class_ids.tolist() == [0, 1]
    assert float(scores[0]) > .89 and float(scores[1]) > .69
    assert boxes[0].tolist() == pytest.approx([300., 300., 340., 340.])
    assert boxes[1].tolist() == pytest.approx([470., 285., 530., 315.])


def test_decode_rejects_mismatched_class_names():
    with pytest.raises(ValueError):
        decode_yolov8(yolo_output([(1., 1., 1., 1., .9)]), class_names=("a", "b", "c"))


def test_runtime_label_mapping():
    assert runtime_label("soccer_ball") == "sports_ball"
    assert runtime_label("finish_h") == "h"
    assert runtime_label("ball") == "sports_ball"


class StubNet:
    def __init__(self, output):
        self.output = output
        self.blob = None

    def setInput(self, blob):
        self.blob = blob

    def forward(self):
        return self.output


@requires_model
def test_detector_routes_h_into_detections():
    detector = OnnxSoccerDetector(MODEL, confidence=.5, device="cpu")
    detector.net = StubNet(yolo_output([
        (320., 320., 40., 40., .9, .1),
        (500., 300., 60., 30., .05, .7),
    ]))
    event = detector.detect(np.zeros((240, 320, 3), np.uint8), stamp_s=5., now_s=5.05)
    assert event["schema"] == "lite2-target-detection-v1" and event["image_valid"]
    assert [item["label"] for item in event["detections"]] == ["sports_ball", "h"]
    assert event["other_detections"] == []
    assert event["proposed_candidates"] == 2
    assert detector.class_policy == "trained ball category: soccer_ball"


@requires_model
def test_detector_stale_frame_and_repository_model_smoke():
    detector = OnnxSoccerDetector(MODEL, confidence=.5, device="cpu")
    stale = detector.detect(np.zeros((240, 320, 3), np.uint8), stamp_s=1., now_s=2.)
    assert not stale["image_valid"] and stale["detections"] == []
    event = detector.detect(np.zeros((240, 320, 3), np.uint8), stamp_s=1., now_s=1.02)
    assert event["image_valid"] and isinstance(event["detections"], list)
    assert event["inference_ms"] > 0


@requires_model
def test_detector_rejects_unknown_device():
    with pytest.raises(ValueError):
        OnnxSoccerDetector(MODEL, device="tpu")