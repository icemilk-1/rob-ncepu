#!/usr/bin/env python3
"""ROS1 camera adapter for the independent rescue detector."""
import argparse
import importlib
import json
import math
from collections import Counter, deque
from pathlib import Path
import sys
from threading import Lock
import time
import uuid


def camera_transform_matrix(transform, quaternion_matrix):
    q, t = transform.rotation, transform.translation
    rotation = (q.x, q.y, q.z, q.w)
    translation = (t.x, t.y, t.z)
    if (not all(math.isfinite(value) for value in rotation + translation)
            or abs(math.hypot(*rotation) - 1.) > .01):
        raise ValueError("invalid image-time TF quaternion or translation")
    matrix = quaternion_matrix(rotation)
    matrix[:3, 3] = translation
    return matrix


class EvidenceCapture:
    """Store a bounded number of candidate frames without rotating old evidence."""

    def __init__(self, directory, limit=300, interval_s=1.):
        self.directory = Path(directory).resolve()
        self.directory.mkdir(parents=True, exist_ok=True)
        self.remaining = max(0, limit - sum(1 for _ in self.directory.glob("rescue-*.jpg")))
        self.interval_s = interval_s
        self.next_capture = 0.

    def save(self, image, event, now):
        if not event["detections"] or not self.remaining or now < self.next_capture:
            return None
        import cv2

        self.next_capture = now + self.interval_s
        path = self.directory / ("rescue-" + uuid.uuid4().hex + ".jpg")
        ok, encoded = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 85])
        if not ok:
            return None
        temp = path.with_suffix(".tmp")
        try:
            temp.write_bytes(encoded.tobytes())
            temp.replace(path)
        finally:
            temp.unlink(missing_ok=True)
        self.remaining -= 1
        return str(path)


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
        LatestFrameQueue, UltralyticsSoccerDetector, localize_detections)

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
    capture = EvidenceCapture(evidence_dir) if evidence_dir else None
    bridge = cv_bridge.CvBridge()
    transforms = tf2_ros.Buffer()
    listener = tf2_ros.TransformListener(transforms)
    publisher = rospy.Publisher("/rescue/detections", String, queue_size=1)
    diagnostics = rospy.Publisher("~status", String, queue_size=1)
    detector = UltralyticsSoccerDetector(rospy.get_param("~weights"),
                                        device=rospy.get_param("~device", "cpu"))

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
                depth = min(depths, key=lambda msg: abs((msg.header.stamp - stamp).to_sec()),
                            default=None)
            expected = (frame, rgb.width, rgb.height)
            if (depth is not None and info is not None
                    and (depth.header.frame_id, depth.width, depth.height) == expected
                    and (info.header.frame_id, info.width, info.height) == expected
                    and abs((depth.header.stamp - stamp).to_sec()) <= max_delta
                    and depth.encoding in ("16UC1", "32FC1")):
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
                    reference = capture.save(color, event, time.monotonic())
                    if reference:
                        event["image_reference"] = reference
                except Exception as error:
                    rospy.logwarn_throttle(5., "Rescue screenshot unavailable: %s", error)
            if 0 <= now() - stamp.to_sec() <= max_age:
                publisher.publish(String(data=json.dumps(event, allow_nan=False)))
                counts["events_published"] += 1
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
    modules = ("rospy", "sensor_msgs.msg", "std_msgs.msg", "cv_bridge", "tf2_ros",
               "tf.transformations", "numpy", "cv2", "torch", "ultralytics")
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
    from navigation_core.soccer_vision import UltralyticsSoccerDetector

    bridge = cv_bridge.CvBridge()
    try:
        image = np.zeros((320, 320, 3), dtype=np.uint8)
        color = bridge.imgmsg_to_cv2(bridge.cv2_to_imgmsg(image, "bgr8"), "bgr8")
        detector = UltralyticsSoccerDetector(args.weights.resolve(), device=args.device)
        result = detector.detect(color, stamp_s=1., now_s=1.)
    except Exception as error:
        print(json.dumps(dict(ok=False, smoke_error=str(error))), file=sys.stderr)
        return 1
    print(json.dumps(dict(ok=result["image_valid"], device=args.device,
                          synthetic_inference_ms=result["inference_ms"])))
    return 0 if result["image_valid"] else 1


if __name__ == "__main__":
    if "--preflight" in sys.argv:
        raise SystemExit(preflight())
    import rospy
    rospy.init_node("airace_rescue_vision")
    main()
