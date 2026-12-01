#!/usr/bin/env python3
"""ROS1 camera adapter for the independent rescue detector."""
import argparse
import base64
import os
import importlib
import json
from collections import Counter, deque
from pathlib import Path
import sys
from threading import Lock
import time
import uuid


def camera_transform_matrix(transform, quaternion_matrix):
    """Delegate to the shared core helper after ``main`` sets up sys.path."""
    from navigation_core.rescue import camera_transform_matrix as build
    return build(transform, quaternion_matrix)


BALL_LABELS = ("ball", "soccer_ball", "football", "sports_ball")


def _sequence_of(filename):
    """Recover the capture order from ``rescue-<seq>-<uuid>.jpg``."""
    try:
        return int(filename.split("-")[1])
    except (IndexError, ValueError):
        return -1


class EvidenceCapture:
    """Save every ball-candidate frame, evicting the oldest past a file-count cap.

    Downstream ``RescueTargetTracker.evidence_for()`` only has same-frame JPEG
    when the capture actually happened for that exact detection, so the old
    time-throttled sampling left confirmed targets without evidence. Instead of
    throttling by time, this keeps the last ``limit`` frames: every ball-class
    detection frame gets written, and writing a new one past the cap deletes
    the oldest file, so the directory stays bounded without ever refusing a
    fresh capture (unlike a hard stop-when-full, which would silently re-open
    the same gap once the cap was reached).
    """

    def __init__(self, directory, limit=300):
        self.directory = Path(directory).resolve()
        self.directory.mkdir(parents=True, exist_ok=True)
        self.limit = max(0, int(limit))
        existing = sorted(self.directory.glob("rescue-*.jpg"),
                          key=lambda path: _sequence_of(path.name))
        self._files = deque(existing)
        self._sequence = max((_sequence_of(path.name) for path in existing), default=-1) + 1
        self._evict_to_limit()

    def _evict_to_limit(self):
        while self.limit and len(self._files) > self.limit:
            self._files.popleft().unlink(missing_ok=True)

    @staticmethod
    def _has_ball(event):
        return any(str(item.get("label", "")).lower() in BALL_LABELS
                   for item in event.get("detections") or ())

    def save(self, image, event):
        if not self.limit or not self._has_ball(event):
            return None
        import cv2

        path = self.directory / ("rescue-%08d-%s.jpg" % (self._sequence, uuid.uuid4().hex))
        self._sequence += 1
        ok, encoded = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 85])
        if not ok:
            return None
        temp = path.with_suffix(".tmp")
        try:
            temp.write_bytes(encoded.tobytes())
            temp.replace(path)
        finally:
            temp.unlink(missing_ok=True)
        self._files.append(path)
        self._evict_to_limit()
        return str(path)


class DetectionPreview:
    """Latest annotated color frame for the onboard console, capped at 2 Hz."""

    def __init__(self):
        self.directory = Path("/dev/shm") / ("airace-vision-%d" % os.getuid())
        self.next_frame = 0.

    def update(self, color, event, age_s):
        now = time.monotonic()
        if now < self.next_frame:
            return
        self.next_frame = now + .5
        import cv2

        image = color.copy()
        for item in event["detections"]:
            label = item["label"]
            if label not in ("h", "sports_ball"):
                continue
            x1, y1, x2, y2 = (int(round(v)) for v in item["bbox_xyxy"])
            ink = (30, 220, 255) if label == "h" else (70, 235, 100)
            title = "%s %.0f%%" % ("H" if label == "h" else "Ball", 100 * item["confidence"])
            cv2.rectangle(image, (x1, y1), (x2, y2), ink, 2)
            origin = (max(0, min(x1, image.shape[1] - 95)), max(16, y1 - 4))
            cv2.putText(image, title, origin, cv2.FONT_HERSHEY_SIMPLEX, .5, (0, 0, 0), 3)
            cv2.putText(image, title, origin, cv2.FONT_HERSHEY_SIMPLEX, .5, ink, 1)
        ok, encoded = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 80])
        if not ok:
            return
        frame = dict(width=image.shape[1], height=image.shape[0], annotated=True,
                     frame_sequence=event["frame_sequence"], timestamp_s=event["timestamp_s"],
                     captured_monotonic_s=now-age_s,
                     jpeg=base64.b64encode(encoded).decode("ascii"))
        self.directory.mkdir(mode=0o700, exist_ok=True)
        temp = self.directory / ("color-%d.tmp" % os.getpid())
        temp.write_text(json.dumps(frame))
        temp.replace(self.directory / "color.json")


def main():
    import cv_bridge
    import rospy
    import tf2_ros
    from sensor_msgs.msg import CameraInfo, Image
    from std_msgs.msg import String
    from tf.transformations import quaternion_matrix

    root = Path(rospy.get_param("~source_root"))
    sys.path.insert(0, str(root / "lite2_sim/controllers/sensor_capture"))
    from navigation_core.soccer_vision import (
        LatestFrameQueue, OnnxSoccerDetector, UltralyticsSoccerDetector,
        aligned_depth_frame, localize_detections)

    queue = LatestFrameQueue()
    rospy.on_shutdown(queue.close)
    lock = Lock()
    depths = deque(maxlen=4)
    camera_info = None
    max_age = float(rospy.get_param("~max_age_s", .5))
    max_delta = float(rospy.get_param("~max_depth_delta_s", .03))
    map_frame = rospy.get_param("~map_frame", "map")
    ball_radius = rospy.get_param("~ball_radius_m", 0.)
    evidence_dir = rospy.get_param("~evidence_dir", "")
    capture = (EvidenceCapture(evidence_dir, limit=int(rospy.get_param("~evidence_limit", 300)))
               if evidence_dir else None)
    bridge = cv_bridge.CvBridge()
    transforms = tf2_ros.Buffer()
    listener = tf2_ros.TransformListener(transforms)
    publisher = rospy.Publisher("/rescue/detections", String, queue_size=1)
    diagnostics = rospy.Publisher("~status", String, queue_size=1)
    weights = rospy.get_param("~weights")
    detector_class = (OnnxSoccerDetector if str(weights).lower().endswith(".onnx")
                      else UltralyticsSoccerDetector)
    detector = detector_class(weights, device=rospy.get_param("~device", "cpu"))

    def save_info(message):
        nonlocal camera_info
        with lock:
            camera_info = message

    def save_depth(message):
        with lock:
            depths.append(message)

    subscriptions = [
        rospy.Subscriber(rospy.get_param("~color_topic"), Image, queue.put, queue_size=1),
        rospy.Subscriber(rospy.get_param("~depth_topic"), Image, save_depth, queue_size=1),
        rospy.Subscriber(rospy.get_param("~info_topic"), CameraInfo, save_info, queue_size=1),
    ]
    preview = DetectionPreview()
    counts = Counter()
    inference_samples = deque(maxlen=128)
    next_status = 0.
    while not rospy.is_shutdown():
        monotonic_now = time.monotonic()
        if monotonic_now >= next_status:
            samples = sorted(inference_samples)
            p95 = samples[(95 * len(samples) - 1) // 100] if samples else None
            diagnostics.publish(String(data=json.dumps(dict(
                counters=dict(counts), pending_frames_replaced=queue.dropped,
                inference_samples=len(samples), inference_p95_ms=p95))))
            next_status = monotonic_now + 1.
        rgb = queue.get(timeout=.2)
        if rgb is None:
            continue
        counts["rgb_dequeued"] += 1
        try:
            stamp = rgb.header.stamp
            frame = rgb.header.frame_id
            now = rospy.Time.now().to_sec
            if not frame or stamp.is_zero() or not 0 <= now() - stamp.to_sec() <= max_age:
                counts["rgb_rejected_before_inference"] += 1
                continue
            color = bridge.imgmsg_to_cv2(rgb, "bgr8")
            event = detector.detect(color, stamp_s=stamp.to_sec(),
                                    now_s=now(), camera=frame, max_age_s=max_age)
            event.update(source="ros1_aligned_rgbd", frame_id=frame, frame_sequence=rgb.header.seq,
                         pending_frames_replaced=queue.dropped)
            if event["image_valid"]:
                inference_samples.append(event["inference_ms"])
            if not event["image_valid"] or not 0 <= now() - stamp.to_sec() <= max_age:
                counts["rgb_rejected_after_inference"] += 1
                continue
            with lock:
                info = camera_info
                depth = aligned_depth_frame(depths, stamp, frame=frame, width=rgb.width,
                                            height=rgb.height, camera_info=info,
                                            max_delta_s=max_delta)
            if depth is not None:
                try:
                    tf = transforms.lookup_transform(map_frame, frame, stamp).transform
                    matrix = camera_transform_matrix(tf, quaternion_matrix)
                    depth_m = bridge.imgmsg_to_cv2(depth, "passthrough").astype("float32")
                    if depth.encoding == "16UC1":
                        depth_m *= .001
                    event = localize_detections(event, depth_m,
                        dict(zip(("fx", "fy", "cx", "cy"), (info.K[0], info.K[4], info.K[2], info.K[5]))),
                        tf_camera_to_map=matrix, depth_stamp_s=depth.header.stamp.to_sec(),
                        tf_stamp_s=stamp.to_sec(), now_s=now(), max_age_s=max_age,
                        max_depth_delta_s=max_delta, map_frame=map_frame,
                        ball_radius_m=ball_radius or None)
                except (tf2_ros.LookupException, tf2_ros.ConnectivityException,
                        tf2_ros.ExtrapolationException):
                    event["reason"] = "image_time_tf_unavailable"
                except ValueError:
                    event["reason"] = "invalid_rgbd_or_image_time_tf"
            else:
                event["reason"] = "aligned_depth_or_intrinsics_unavailable"
            if capture and 0 <= now() - stamp.to_sec() <= max_age:
                try:
                    reference = capture.save(color, event)
                    if reference:
                        event["image_reference"] = reference
                except Exception as error:
                    rospy.logwarn_throttle(5., "Rescue screenshot unavailable: %s", error)
            if 0 <= now() - stamp.to_sec() <= max_age:
                publisher.publish(String(data=json.dumps(event, allow_nan=False)))
                counts["events_published"] += 1
                try:
                    preview.update(color, event, now() - stamp.to_sec())
                except Exception as error:
                    rospy.logwarn_throttle(10., "Detection preview unavailable: %s", error)
                counts["frames_with_candidates"] += bool(event["detections"])
                counts["frames_with_locations"] += event["localization_valid"]
                if event.get("reason"):
                    counts["location:" + event["reason"]] += 1
            else:
                counts["rgb_rejected_before_publish"] += 1
        except Exception as error:
            counts["frame_errors"] += 1
            rospy.logwarn_throttle(5., "Rescue frame rejected: %s", error)


def preflight():
    parser = argparse.ArgumentParser(description="Check the vision environment without starting ROS.")
    parser.add_argument("--preflight", action="store_true", required=True)
    parser.add_argument("--weights", type=Path, required=True)
    parser.add_argument("--device", default="cpu")
    args = parser.parse_args()
    if not args.weights.is_file():
        parser.error("checkpoint file does not exist: " + str(args.weights))
    onnx = args.weights.suffix.lower() == ".onnx"
    modules = ("rospy", "sensor_msgs.msg", "std_msgs.msg", "cv_bridge", "tf2_ros",
               "tf.transformations", "numpy", "cv2")
    if not onnx:
        modules += ("torch", "ultralytics")
    missing = {}
    for name in modules:
        try:
            importlib.import_module(name)
        except Exception as error:
            missing[name] = str(error)
    if missing:
        print(json.dumps(dict(ok=False, import_errors=missing)), file=sys.stderr)
        return 1
    import cv_bridge
    import numpy as np

    core_parent = Path(__file__).resolve().parents[1] / "controllers" / "sensor_capture"
    sys.path.insert(0, str(core_parent))
    from navigation_core.soccer_vision import (OnnxSoccerDetector,
                                               UltralyticsSoccerDetector)

    bridge = cv_bridge.CvBridge()
    detector_class = OnnxSoccerDetector if onnx else UltralyticsSoccerDetector
    try:
        image = np.zeros((320, 320, 3), dtype=np.uint8)
        color = bridge.imgmsg_to_cv2(bridge.cv2_to_imgmsg(image, "bgr8"), "bgr8")
        detector = detector_class(args.weights.resolve(), device=args.device)
        result = detector.detect(color, stamp_s=1., now_s=1.)
    except Exception as error:
        print(json.dumps(dict(ok=False, smoke_error=str(error))), file=sys.stderr)
        return 1
    print(json.dumps(dict(ok=result["image_valid"], backend=detector_class.__name__,
                          device=args.device,
                          synthetic_inference_ms=result["inference_ms"])))
    return 0 if result["image_valid"] else 1


if __name__ == "__main__":
    if "--preflight" in sys.argv:
        raise SystemExit(preflight())
    import rospy
    rospy.init_node("airace_rescue_vision")
    main()
