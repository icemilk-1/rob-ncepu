"""Classical-vision detector for the letter-H finish marker.

The module deliberately avoids Torch, Ultralytics and ONNX: candidate glyphs
come from adaptive thresholding plus contour filtering, and each candidate is
scored by an HOG + OpenCV-SVM model trained on site frames. The output mirrors
the ``lite2-target-detection-v1`` event produced by
``navigation_core.soccer_vision`` so ``OnboardNode`` can consume it unchanged.

Evidence level: OFFLINE-ONLY. No field frames or trained model ship with the
repository; recall and false-positive numbers must be measured on site data.

The module keeps Python 3.6-compatible syntax so the ROS1 worker can run under
the system ``python3`` that already owns the Melodic bindings and OpenCV; unlike
``soccer_vision`` it does not need the Torch/Ultralytics interpreter.
"""
import json
import math
import time
from pathlib import Path

SCHEMA = "lite2-target-detection-v1"
LABEL = "h"
PATCH_SIZE = 64
HOG_WINDOW = (64, 64)
HOG_BLOCK = (16, 16)
HOG_STRIDE = (8, 8)
HOG_CELL = (8, 8)
HOG_BINS = 9


def _cv2():
    """Import OpenCV lazily so importing the core package stays light."""
    import cv2
    return cv2


def candidate_boxes(image, *, max_width=480, max_boxes=8, min_edge_px=8,
                    min_area_fraction=2e-4, max_area_fraction=.25,
                    aspect_range=(.25, 3.), fill_range=(.12, .92),
                    block_fraction=.08, offset=8.):
    """Return candidate glyph boxes in original image coordinates.

    Both polarities are searched because the marker may be dark on light or
    light on dark. Each box is ``(x1, y1, x2, y2, prior)``; ``prior`` is a
    heuristic ordering score, never a probability. The list is non-maximal
    suppressed and capped at ``max_boxes``.
    """
    cv2 = _cv2()
    import numpy as np

    pixels = np.asarray(image)
    if pixels.ndim != 3 or pixels.shape[2] != 3:
        raise ValueError("candidate_boxes expects a BGR image")
    height, width = pixels.shape[:2]
    if height < min_edge_px or width < min_edge_px:
        return []
    scale = min(1., float(max_width) / float(width))
    if scale < 1.:
        pixels = cv2.resize(pixels, (max(1, int(round(width * scale))),
                                     max(1, int(round(height * scale)))),
                            interpolation=cv2.INTER_AREA)
    gray = cv2.cvtColor(pixels, cv2.COLOR_BGR2GRAY)
    gray = cv2.GaussianBlur(gray, (3, 3), 0.)
    block = int(round(min(gray.shape) * float(block_fraction))) | 1
    limit = min(gray.shape) - 1 if min(gray.shape) % 2 == 0 else min(gray.shape)
    block = max(11, min(block, limit))
    kernel = np.ones((3, 3), np.uint8)
    boxes = []
    for polarity in (cv2.THRESH_BINARY, cv2.THRESH_BINARY_INV):
        binary = cv2.adaptiveThreshold(gray, 255, cv2.ADAPTIVE_THRESH_MEAN_C,
                                       polarity, block, offset)
        binary = cv2.morphologyEx(binary, cv2.MORPH_CLOSE, kernel, iterations=1)
        contours, _ = cv2.findContours(binary, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for contour in contours:
            x, y, box_width, box_height = cv2.boundingRect(contour)
            if min(box_width, box_height) < min_edge_px:
                continue
            area = box_width * box_height
            if area < min_area_fraction * gray.size or area > max_area_fraction * gray.size:
                continue
            ratio = box_width / float(box_height)
            if not aspect_range[0] <= ratio <= aspect_range[1]:
                continue
            filled = cv2.contourArea(contour) / float(area)
            if not fill_range[0] <= filled <= fill_range[1]:
                continue
            prior = (1. - min(1., abs(math.log(ratio)) / math.log(4.))
                     * min(1., filled / .45) * min(1., .45 / max(filled, 1e-6)))
            boxes.append((x / scale, y / scale, (x + box_width) / scale,
                          (y + box_height) / scale, prior))
    return _suppress(boxes, max_boxes)


def _iou(first, second):
    x1 = max(first[0], second[0])
    y1 = max(first[1], second[1])
    x2 = min(first[2], second[2])
    y2 = min(first[3], second[3])
    if x2 <= x1 or y2 <= y1:
        return 0.
    intersection = (x2 - x1) * (y2 - y1)
    union = ((first[2] - first[0]) * (first[3] - first[1])
             + (second[2] - second[0]) * (second[3] - second[1]) - intersection)
    return intersection / union if union > 0 else 0.


def _suppress(boxes, limit):
    kept = []
    for box in sorted(boxes, key=lambda item: item[4], reverse=True):
        if all(_iou(box, other) <= .5 for other in kept):
            kept.append(box)
        if len(kept) >= limit:
            break
    return kept


def extract_patch(image, bbox, size=PATCH_SIZE):
    """Crop a candidate and normalise it to a square grey patch.

    Stretching to a square removes the aspect change caused by the ground
    plane being viewed at a grazing angle; histogram equalisation reduces
    lighting differences. Returns ``None`` for a degenerate box.
    """
    cv2 = _cv2()
    import numpy as np

    pixels = np.asarray(image)
    if pixels.ndim != 3 or pixels.shape[2] != 3:
        raise ValueError("extract_patch expects a BGR image")
    height, width = pixels.shape[:2]
    x1, y1, x2, y2 = (float(value) for value in bbox[:4])
    if not all(math.isfinite(value) for value in (x1, y1, x2, y2)):
        return None
    x1 = max(0, min(width - 1, int(math.floor(x1))))
    y1 = max(0, min(height - 1, int(math.floor(y1))))
    x2 = max(x1 + 1, min(width, int(math.ceil(x2))))
    y2 = max(y1 + 1, min(height, int(math.ceil(y2))))
    if x2 - x1 < 2 or y2 - y1 < 2:
        return None
    crop = cv2.cvtColor(pixels[y1:y2, x1:x2], cv2.COLOR_BGR2GRAY)
    crop = cv2.equalizeHist(crop)
    patch = cv2.resize(crop, (size, size), interpolation=cv2.INTER_AREA)
    return np.ascontiguousarray(patch, dtype=np.uint8)


def hog_descriptor(patch):
    """Return the L2-normalised HOG descriptor of a square grey patch."""
    cv2 = _cv2()
    import numpy as np

    pixels = np.asarray(patch)
    if pixels.ndim != 2:
        raise ValueError("hog_descriptor expects a grey patch")
    hog = cv2.HOGDescriptor(HOG_WINDOW, HOG_BLOCK, HOG_STRIDE, HOG_CELL, HOG_BINS)
    values = np.asarray(hog.compute(np.ascontiguousarray(pixels, dtype=np.uint8)),
                        dtype=np.float32).reshape(-1)
    norm = float(np.linalg.norm(values))
    if norm > 0:
        values = values / norm
    return values


def load_model(model_path):
    """Load the SVM plus its JSON sidecar written by ``train_h_marker``."""
    path = Path(model_path)
    meta = json.loads(path.read_text(encoding="utf-8"))
    svm_path = path.parent / str(meta["svm_file"])
    if not svm_path.is_file():
        raise ValueError("SVM file referenced by model metadata is missing: " + str(svm_path))
    svm = _cv2().ml.SVM_load(str(svm_path))
    if svm.empty():
        raise ValueError("failed to load SVM model: " + str(svm_path))
    return svm, meta


def _sigmoid(value):
    if value >= 0:
        return 1. / (1. + math.exp(-value))
    exponent = math.exp(value)
    return exponent / (1. + exponent)


class HMarkerDetector:
    """Adapt candidate glyphs to the ``lite2-target-detection-v1`` schema."""

    def __init__(self, model_path=None, *, confidence=.5, max_candidates=8,
                 max_width=480, score_fn=None):
        if model_path is None and score_fn is None:
            raise ValueError("HMarkerDetector needs a model path or a score_fn")
        self.model_path = None if model_path is None else Path(model_path)
        self.confidence = float(confidence)
        self.max_candidates = int(max_candidates)
        self.max_width = int(max_width)
        self._score_fn = score_fn
        self._svm = None
        self._score_bias = 0.
        self._score_scale = 1.
        self._score_sign = 1.
        self.model_checksum = None
        if score_fn is None:
            self._svm, meta = load_model(self.model_path)
            self._score_bias = float(meta.get("score_bias", 0.))
            self._score_scale = max(1e-3, float(meta.get("score_scale", 1.)))
            # OpenCV's raw SVM output for the positive class has an
            # implementation-defined sign; the training tool records the one
            # that makes positive margins mean "marker present".
            self._score_sign = float(meta.get("score_sign", 1.))
            self.model_checksum = meta.get("sha256")

    def score(self, patch):
        """Return a monotone confidence in (0, 1); not a calibrated probability."""
        if self._score_fn is not None:
            return float(self._score_fn(patch))
        import numpy as np
        cv2 = _cv2()
        descriptor = hog_descriptor(patch).reshape(1, -1).astype(np.float32)
        _, values = self._svm.predict(descriptor, flags=cv2.ml.STAT_MODEL_RAW_OUTPUT)
        margin = self._score_sign * float(np.asarray(values).reshape(-1)[0])
        return _sigmoid((margin - self._score_bias) / self._score_scale)

    def detect(self, bgr_image, *, stamp_s, now_s, max_age_s=.5,
               camera="camera_color_optical_frame", frame_id=None):
        started = time.perf_counter()
        stamp_s, now_s = float(stamp_s), float(now_s)
        if (not math.isfinite(stamp_s) or not math.isfinite(now_s)
                or not 0 <= now_s - stamp_s <= max_age_s):
            return dict(schema=SCHEMA, timestamp_s=stamp_s, source_camera=camera,
                        frame_id=frame_id or camera, image_valid=False, depth_valid=False,
                        localization_valid=False, reason="stale_or_invalid_image",
                        detections=[], other_detections=[], proposed_candidates=0,
                        inference_ms=0.)
        detections = []
        proposed = 0
        for bbox in candidate_boxes(bgr_image, max_width=self.max_width,
                                     max_boxes=self.max_candidates):
            proposed += 1
            patch = extract_patch(bgr_image, bbox)
            if patch is None:
                continue
            confidence = self.score(patch)
            if not math.isfinite(confidence) or confidence < self.confidence:
                continue
            x1, y1, x2, y2 = bbox[:4]
            detections.append(dict(label=LABEL, confidence=confidence,
                                   bbox_xyxy=[x1, y1, x2, y2],
                                   pixel=[(x1 + x2) / 2., (y1 + y2) / 2.],
                                   model_class_id=0, detector="h_marker"))
        return dict(schema=SCHEMA, timestamp_s=stamp_s, source_camera=camera,
                    frame_id=frame_id or camera, image_valid=True, depth_valid=False,
                    localization_valid=False, reason="", detections=detections,
                    other_detections=[], proposed_candidates=proposed,
                    inference_ms=(time.perf_counter() - started) * 1000.)