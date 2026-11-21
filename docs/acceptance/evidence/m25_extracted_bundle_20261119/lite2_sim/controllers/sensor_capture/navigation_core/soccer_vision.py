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
    """COCO sports-ball baseline; not a soccer-specific classifier."""

    def __init__(self, weights="yolov8n.pt", confidence=.25, device=None):
        try:
            from ultralytics import YOLO
        except Exception as error:
            raise RuntimeError("Ultralytics/PyTorch is unavailable: " + str(error))
        self.model = YOLO(str(weights))
        names = self.model.names
        named_classes = list(names.items() if isinstance(names, dict) else enumerate(names))
        self.ball_class_ids = {int(index) for index, name in named_classes
            if str(name).strip().lower() in ("sports ball", "soccer ball", "football", "ball")}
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
