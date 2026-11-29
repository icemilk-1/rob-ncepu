"""Optional Ultralytics detector and timestamp-checked RGB-D localization.

The navigation package imports neither Ultralytics nor OpenCV at module load.
Deployments can run this adapter in a bounded, independent perception worker.
"""
from __future__ import annotations

import math
import threading
import time

from navigation_core.rescue import project_depth_pixel


class LatestFrameQueue:
    """Single-slot queue: new camera input replaces stale, unprocessed frames."""

    def __init__(self):
        self._condition = threading.Condition()
        self._frame = None
        self.dropped = 0
        self.closed = False

    def put(self, frame):
        with self._condition:
            if self.closed:
                return False
            if self._frame is not None:
                self.dropped += 1
            self._frame = frame
            self._condition.notify()
            return True

    def get(self, timeout=None):
        with self._condition:
            self._condition.wait_for(lambda: self._frame is not None or self.closed, timeout)
            frame, self._frame = self._frame, None
            return frame

    def close(self):
        with self._condition:
            self.closed = True
            self._condition.notify_all()


def robust_bbox_depth(depth_image_m, bbox_xyxy, min_depth_m=.15, max_depth_m=4.0,
                      center_fraction=.5, min_samples=5):
    """Estimate depth from the layer supported near the detection center."""
    import numpy as np
    depth = np.asarray(depth_image_m, dtype=float)
    if depth.ndim != 2:
        return None
    x1, y1, x2, y2 = (float(value) for value in bbox_xyxy)
    if not all(math.isfinite(value) for value in (x1, y1, x2, y2)) or x2 <= x1 or y2 <= y1:
        return None
    half = min(1., max(.1, float(center_fraction))) / 2
    cx, cy = (x1+x2)/2, (y1+y2)/2
    left, right = max(0, int(math.floor(cx-(x2-x1)*half))), min(depth.shape[1], int(math.ceil(cx+(x2-x1)*half)))
    top, bottom = max(0, int(math.floor(cy-(y2-y1)*half))), min(depth.shape[0], int(math.ceil(cy+(y2-y1)*half)))
    if left >= right or top >= bottom:
        return None
    values = depth[top:bottom, left:right].reshape(-1)
    values = values[np.isfinite(values) & (values >= min_depth_m) & (values <= max_depth_m)]
    if len(values) < min_samples:
        return None
    seed_x = max(1, (right - left) // 6)
    seed_y = max(1, (bottom - top) // 6)
    center_x, center_y = int(cx), int(cy)
    seed = depth[max(top, center_y-seed_y):min(bottom, center_y+seed_y+1),
                 max(left, center_x-seed_x):min(right, center_x+seed_x+1)]
    seed = seed[np.isfinite(seed) & (seed >= min_depth_m) & (seed <= max_depth_m)]
    if len(seed) < max(1, min(3, min_samples)):
        return None
    estimate = float(np.median(seed))
    tolerance = max(.08, estimate * .08)
    if np.count_nonzero(np.abs(seed - estimate) <= tolerance) * 3 < len(seed) * 2:
        return None
    inliers = values[np.abs(values - estimate) <= tolerance]
    return float(np.median(inliers)) if len(inliers) >= min_samples else None


class UltralyticsSoccerDetector:
    """Adapt ball-only and multi-class YOLO models to the rescue event schema."""

    def __init__(self, weights="yolov8n.pt", confidence=.25, device=None):
        try:
            from ultralytics import YOLO
        except Exception as error:
            raise RuntimeError("Ultralytics/PyTorch is unavailable: " + str(error))
        self.model = YOLO(str(weights), task="detect")
        if device is not None:
            # Exported models may initialize their backend when reading class names.
            self.model.overrides["device"] = device
        names = self.model.names
        named_classes = list(names.items() if isinstance(names, dict) else enumerate(names))
        self.ball_class_ids = {int(index) for index, name in named_classes
            if str(name).strip().lower().replace("_", " ") in (
                "sports ball", "soccer ball", "football", "ball")}
        self.class_policy = ("COCO sports ball; not soccer-specific" if any(
            str(name).strip().lower() == "sports ball" for _, name in named_classes)
            else "trained ball category: " + ", ".join(str(name) for index, name in named_classes
                if int(index) in self.ball_class_ids))
        if not self.ball_class_ids:
            raise ValueError("model has no sports-ball or soccer-ball class")
        self.confidence = float(confidence)
        self.device = device
        self._tracks = []
        self._next_track_id = 1

    def _track_id(self, bbox, stamp_s, used):
        x1, y1, x2, y2 = bbox
        center = ((x1+x2)/2, (y1+y2)/2)
        matches = [(math.dist(center, track["center"]), track) for track in self._tracks
                   if track["track_id"] not in used and 0 <= stamp_s-track["stamp_s"] <= .75]
        matches = [item for item in matches if item[0] <= max(40., (x2-x1)*.75)]
        if matches:
            _, selected = min(matches, key=lambda item: item[0])
            selected.update(center=center, stamp_s=stamp_s)
            used.add(selected["track_id"])
            return selected["track_id"]
        track_id = "ball-track-%04d" % self._next_track_id
        self._next_track_id += 1
        self._tracks.append(dict(track_id=track_id, center=center, stamp_s=stamp_s))
        used.add(track_id)
        self._tracks = [item for item in self._tracks if stamp_s-item["stamp_s"] <= 1.5][-64:]
        return track_id

    def detect(self, bgr_image, *, stamp_s, now_s, max_age_s=.5,
               camera="camera_color_optical_frame", frame_id=None):
        started = time.perf_counter()
        stamp_s, now_s = float(stamp_s), float(now_s)
        if (not math.isfinite(stamp_s) or not math.isfinite(now_s)
                or not 0 <= now_s-stamp_s <= max_age_s):
            return dict(schema="lite2-target-detection-v1", timestamp_s=stamp_s,
                source_camera=camera, frame_id=frame_id or camera, image_valid=False, depth_valid=False,
                localization_valid=False, reason="stale_or_invalid_image", detections=[], inference_ms=0.)
        results = self.model.predict(source=bgr_image, conf=self.confidence, device=self.device, verbose=False)
        detections = []
        other_detections = []
        used_track_ids = set()
        for result in results:
            boxes = getattr(result, "boxes", None)
            if boxes is None:
                continue
            for box in boxes:
                class_id = int(box.cls.item())
                x1, y1, x2, y2 = (float(value) for value in box.xyxy[0].tolist())
                confidence = float(box.conf.item())
                if class_id not in self.ball_class_ids:
                    other_detections.append(dict(label=str(self.model.names[class_id]),
                        confidence=confidence, bbox_xyxy=[x1, y1, x2, y2],
                        model_class_id=class_id))
                    continue
                detections.append(dict(label="sports_ball", confidence=float(box.conf.item()),
                    bbox_xyxy=[x1, y1, x2, y2], pixel=[(x1+x2)/2, (y1+y2)/2],
                    track_id=self._track_id((x1, y1, x2, y2), stamp_s, used_track_ids),
                    model_class_id=class_id, detector="ultralytics"))
        return dict(schema="lite2-target-detection-v1", timestamp_s=stamp_s,
            source_camera=camera, frame_id=frame_id or camera, image_valid=True, depth_valid=False,
            localization_valid=False, detections=detections,
            other_detections=other_detections,
            inference_ms=(time.perf_counter()-started)*1000.)


def letterbox_bgr(image, size=640, pad_value=114):
    """Resize a BGR image keeping aspect and pad it to a square.

    Returns ``(canvas, scale, pad_x, pad_y)``; ``scale`` and the pads invert the
    transform for boxes produced by the exported network.
    """
    import numpy as np
    cv2 = _cv2()
    pixels = np.asarray(image)
    if pixels.ndim != 3 or pixels.shape[2] != 3:
        raise ValueError("letterbox_bgr expects a BGR image")
    height, width = pixels.shape[:2]
    if height < 1 or width < 1:
        raise ValueError("letterbox_bgr expects a non-empty image")
    scale = min(float(size) / width, float(size) / height)
    new_width = max(1, int(round(width * scale)))
    new_height = max(1, int(round(height * scale)))
    resized = cv2.resize(pixels, (new_width, new_height), interpolation=cv2.INTER_LINEAR)
    canvas = np.full((size, size, 3), pad_value, np.uint8)
    pad_x = (size - new_width) // 2
    pad_y = (size - new_height) // 2
    canvas[pad_y:pad_y + new_height, pad_x:pad_x + new_width] = resized
    return canvas, scale, pad_x, pad_y


def _nms(boxes, scores, iou_threshold):
    import numpy as np
    order = np.asarray(scores).argsort()[::-1]
    keep = []
    while order.size:
        current = int(order[0])
        keep.append(current)
        if order.size == 1:
            break
        rest = order[1:]
        x1 = np.maximum(boxes[current, 0], boxes[rest, 0])
        y1 = np.maximum(boxes[current, 1], boxes[rest, 1])
        x2 = np.minimum(boxes[current, 2], boxes[rest, 2])
        y2 = np.minimum(boxes[current, 3], boxes[rest, 3])
        intersection = np.clip(x2 - x1, 0, None) * np.clip(y2 - y1, 0, None)
        area_current = ((boxes[current, 2] - boxes[current, 0])
                        * (boxes[current, 3] - boxes[current, 1]))
        area_rest = ((boxes[rest, 2] - boxes[rest, 0]) * (boxes[rest, 3] - boxes[rest, 1]))
        union = area_current + area_rest - intersection
        overlap = np.divide(intersection, union, out=np.zeros_like(intersection),
                            where=union > 0)
        order = rest[overlap <= iou_threshold]
    return keep


def decode_yolov8(output, *, confidence=.25, iou=.45, max_det=50, class_names=(),
                  scale=1., pad_x=0., pad_y=0., image_size=None):
    """Decode a YOLOv8 export ``(1, 4+nc, anchors)`` tensor.

    Class scores are already sigmoided by the export head. Boxes are returned
    as ``(x1, y1, x2, y2)`` in original image pixels after per-class NMS.
    Returns ``(boxes, scores, class_ids)`` as numpy arrays.
    """
    import numpy as np
    array = np.asarray(output, dtype=np.float32)
    if array.ndim == 3:
        array = array[0]
    if array.ndim != 2 or array.shape[0] < 5:
        raise ValueError("unexpected YOLO output shape: " + str(array.shape))
    classes = array.shape[0] - 4
    if class_names and len(class_names) != classes:
        raise ValueError("class names %d != model classes %d" % (len(class_names), classes))
    if not 0 <= float(confidence) <= 1:
        raise ValueError("confidence must be within [0, 1]")
    scores_all = array[4:]
    best_scores = scores_all.max(axis=0)
    best_classes = scores_all.argmax(axis=0)
    selected = np.nonzero(best_scores >= float(confidence))[0]
    boxes, scores, class_ids = [], [], []
    for class_id in (np.unique(best_classes[selected]) if selected.size else ()):
        members = selected[best_classes[selected] == class_id]
        cx, cy, width, height = (array[value, members] for value in range(4))
        candidates = np.stack([(cx - width / 2. - pad_x) / scale,
                               (cy - height / 2. - pad_y) / scale,
                               (cx + width / 2. - pad_x) / scale,
                               (cy + height / 2. - pad_y) / scale], axis=1)
        if image_size is not None:
            image_width, image_height = float(image_size[0]), float(image_size[1])
            candidates[:, 0] = np.clip(candidates[:, 0], 0, image_width)
            candidates[:, 1] = np.clip(candidates[:, 1], 0, image_height)
            candidates[:, 2] = np.clip(candidates[:, 2], 0, image_width)
            candidates[:, 3] = np.clip(candidates[:, 3], 0, image_height)
        member_scores = best_scores[members]
        for index in _nms(candidates, member_scores, float(iou)):
            boxes.append(candidates[index])
            scores.append(float(member_scores[index]))
            class_ids.append(int(class_id))
    if not boxes:
        return np.zeros((0, 4), np.float32), np.zeros((0,), np.float32), np.zeros((0,), np.int32)
    boxes = np.asarray(boxes, np.float32)
    scores = np.asarray(scores, np.float32)
    class_ids = np.asarray(class_ids, np.int32)
    order = scores.argsort()[::-1][:max(1, int(max_det))]
    return boxes[order], scores[order], class_ids[order]


def runtime_label(name):
    """Map a model class name to the rescue event label."""
    normalized = str(name).strip().lower().replace("_", " ")
    if normalized in ("sports ball", "soccer ball", "football", "ball"):
        return "sports_ball"
    if normalized in ("h", "finish h", "finish marker"):
        return "h"
    return normalized


class OnnxSoccerDetector:
    """Run a YOLOv8 ONNX export with OpenCV DNN; no Torch or Ultralytics.

    The export contract is ultralytics' ``format=onnx, opset=12, dynamic=False``
    output: one tensor ``(1, 4+nc, anchors)`` with sigmoided class scores and no
    built-in NMS. ``finish_h`` detections are emitted as ``label="h"`` in
    ``detections`` so the shared RGB-D localisation and the finish-marker gate
    apply; the rescue tracker ignores non-ball labels.
    """

    def __init__(self, weights, *, confidence=.25, device=None, imgsz=640,
                 class_names=("soccer_ball", "finish_h"), nms_iou=.45, max_det=50):
        cv2 = _cv2()
        self.weights = str(weights)
        self.net = cv2.dnn.readNetFromONNX(self.weights)
        backend = None if device is None else str(device).strip().lower()
        if backend in ("cuda", "gpu"):
            self.net.setPreferableBackend(cv2.dnn.DNN_BACKEND_CUDA)
            self.net.setPreferableTarget(cv2.dnn.DNN_TARGET_CUDA)
        elif backend not in (None, "", "cpu"):
            raise ValueError("ONNX backend supports device 'cpu' or 'cuda', got " + str(device))
        self.device = backend or "cpu"
        self.imgsz = int(imgsz)
        self.class_names = tuple(str(name) for name in class_names)
        self.confidence = float(confidence)
        self.nms_iou = float(nms_iou)
        self.max_det = int(max_det)
        self.ball_class_ids = {index for index, name in enumerate(self.class_names)
                               if runtime_label(name) == "sports_ball"}
        if not self.ball_class_ids:
            raise ValueError("model has no sports-ball or soccer-ball class")
        self.class_policy = "trained ball category: " + ", ".join(
            self.class_names[index] for index in sorted(self.ball_class_ids))

    def detect(self, bgr_image, *, stamp_s, now_s, max_age_s=.5,
               camera="camera_color_optical_frame", frame_id=None):
        started = time.perf_counter()
        stamp_s, now_s = float(stamp_s), float(now_s)
        if (not math.isfinite(stamp_s) or not math.isfinite(now_s)
                or not 0 <= now_s - stamp_s <= max_age_s):
            return dict(schema="lite2-target-detection-v1", timestamp_s=stamp_s,
                source_camera=camera, frame_id=frame_id or camera, image_valid=False,
                depth_valid=False, localization_valid=False,
                reason="stale_or_invalid_image", detections=[], other_detections=[],
                inference_ms=0.)
        import numpy as np
        cv2 = _cv2()
        height, width = bgr_image.shape[:2]
        canvas, scale, pad_x, pad_y = letterbox_bgr(bgr_image, self.imgsz)
        blob = cv2.dnn.blobFromImage(canvas, 1. / 255., (self.imgsz, self.imgsz),
                                     swapRB=True, crop=False)
        self.net.setInput(blob)
        output = self.net.forward()
        boxes, scores, class_ids = decode_yolov8(
            output, confidence=self.confidence, iou=self.nms_iou,
            max_det=self.max_det, class_names=self.class_names,
            scale=scale, pad_x=pad_x, pad_y=pad_y, image_size=(width, height))
        detections, other_detections = [], []
        for box, score, class_id in zip(boxes, scores, class_ids):
            name = self.class_names[int(class_id)]
            label = runtime_label(name)
            x1, y1, x2, y2 = (float(value) for value in box)
            item = dict(label=label, confidence=float(score),
                        bbox_xyxy=[x1, y1, x2, y2],
                        pixel=[(x1 + x2) / 2., (y1 + y2) / 2.],
                        model_class_id=int(class_id), detector="opencv_dnn_onnx")
            if label in ("sports_ball", "h"):
                detections.append(item)
            else:
                other_detections.append(item)
        return dict(schema="lite2-target-detection-v1", timestamp_s=stamp_s,
            source_camera=camera, frame_id=frame_id or camera, image_valid=True,
            depth_valid=False, localization_valid=False, reason="",
            detections=detections, other_detections=other_detections,
            proposed_candidates=len(boxes),
            inference_ms=(time.perf_counter() - started) * 1000.)


def _cv2():
    import cv2
    return cv2


def aligned_depth_frame(depths, stamp, *, frame, width, height, camera_info,
                        max_delta_s=.03):
    """Return the buffered depth message aligned with one RGB frame, else None.

    The depth message must match the RGB frame id and size, carry a supported
    encoding, and be within ``max_delta_s`` of the image stamp. Missing or
    ambiguous inputs return ``None`` instead of a guessed depth frame.
    """
    depth = min(depths, key=lambda msg: abs((msg.header.stamp - stamp).to_sec()),
                default=None)
    if depth is None or camera_info is None:
        return None
    expected = (frame, width, height)
    if ((depth.header.frame_id, depth.width, depth.height) != expected
            or (camera_info.header.frame_id, camera_info.width, camera_info.height) != expected
            or abs((depth.header.stamp - stamp).to_sec()) > max_delta_s
            or depth.encoding not in ("16UC1", "32FC1")):
        return None
    return depth


def localize_detections(frame_event, depth_image_m, intrinsics, *, tf_camera_to_map,
                        depth_stamp_s, tf_stamp_s, now_s, max_age_s=.5,
                        max_depth_delta_s=.03, max_tf_delta_s=.03,
                        map_frame="map", ball_radius_m=None):
    """Attach 3-D/map points using synchronized depth and observation-time TF.

    On failure the 2-D candidate remains available, with no fabricated map xyz.
    """
    import numpy as np
    if ball_radius_m is not None:
        ball_radius_m = float(ball_radius_m)
        if not math.isfinite(ball_radius_m) or ball_radius_m <= 0:
            raise ValueError("ball_radius_m must be positive and finite")
    output = dict(frame_event)
    location_fields = {"xyz_map", "camera_xyz_m", "depth_m", "localization_status",
                       "map_frame", "localization_uncertainty_m", "uncertainty_status", "point_semantics",
                       "ball_center_estimate_xyz_map", "ball_center_estimate_method", "ball_radius_m"}
    output["detections"] = [
        {key: value for key, value in item.items() if key not in location_fields}
        for item in frame_event.get("detections", ())]
    stamp = float(output["timestamp_s"])
    output.update(depth_valid=False, localization_valid=False, map_frame=map_frame)
    if depth_image_m is None:
        output["reason"] = "depth_missing"
        return output
    depth = np.asarray(depth_image_m, dtype=float)
    if depth.ndim != 2:
        output["reason"] = "depth_invalid_shape"
        return output
    depth_stamp = float(depth_stamp_s)
    now_s = float(now_s)
    if (not math.isfinite(depth_stamp) or not math.isfinite(now_s)
            or not 0 <= now_s-depth_stamp <= max_age_s
            or abs(depth_stamp-stamp) > max_depth_delta_s):
        output["reason"] = "stale_or_unmatched_depth"
        return output
    output["depth_valid"] = True
    transform_time = float(tf_stamp_s)
    if (not math.isfinite(transform_time) or not math.isfinite(now_s)
            or not 0 <= now_s-stamp <= max_age_s
            or abs(transform_time-stamp) > max_tf_delta_s):
        output["reason"] = "stale_or_unmatched_observation_tf"
        return output
    localized = []
    for item in output.get("detections", ()):
        point = item.get("pixel")
        if not isinstance(point, (list, tuple)) or len(point) != 2:
            localized.append(dict(item, localization_status="unlocated", reason="pixel_missing"))
            continue
        bbox = item.get("bbox_xyxy")
        z = robust_bbox_depth(depth, bbox) if isinstance(bbox, (list, tuple)) and len(bbox) == 4 else None
        if z is None:
            localized.append(dict(item, localization_status="unlocated", reason="depth_invalid"))
            continue
        try:
            camera_xyz = project_depth_pixel(point[0], point[1], z, intrinsics, _identity())
            map_xyz = project_depth_pixel(point[0], point[1], z, intrinsics, tf_camera_to_map)
        except (TypeError, ValueError, KeyError, OverflowError) as error:
            localized.append(dict(item, localization_status="unlocated",
                                  reason="invalid_camera_or_tf_transform: " + str(error)))
            continue
        observation = dict(item, depth_m=z, camera_xyz_m=list(camera_xyz),
            xyz_map=list(map_xyz), map_frame=map_frame, localization_status="located",
            localization_uncertainty_m=None, uncertainty_status="not_calibrated",
            point_semantics="visible_surface_projection_not_ball_center")
        if ball_radius_m is not None:
            # Offset along the viewing ray, assuming the sampled surface point
            # lies directly in front of the center on that ray.
            center_depth = z * (1. + ball_radius_m / math.dist(camera_xyz, (0., 0., 0.)))
            observation.update(ball_center_estimate_xyz_map=list(project_depth_pixel(
                point[0], point[1], center_depth, intrinsics, tf_camera_to_map)),
                ball_center_estimate_method="uncalibrated_view_ray_offset",
                ball_radius_m=ball_radius_m)
        localized.append(observation)
    output.update(detections=localized, localization_valid=any(
        item.get("localization_status") == "located" for item in localized),
        depth_stamp_s=depth_stamp, tf_stamp_s=transform_time, reason="" if localized and all(
            item.get("localization_status") == "located" for item in localized) else "one_or_more_targets_unlocated")
    return output


def _identity():
    return ((1., 0., 0., 0.), (0., 1., 0., 0.),
            (0., 0., 1., 0.), (0., 0., 0., 1.))
