#!/usr/bin/env python3
"""ROS1 adapter for the independent letter-H finish-marker detector.

Runs without Ultralytics, Torch or ONNX: candidates come from
``navigation_core.h_marker`` and are scored by an OpenCV HOG/SVM model trained
with ``lite2_sim/tools/vision/train_h_marker.py``. Aligned depth, intrinsics
and image-time TF reuse the shared RGB-D helpers, so ``OnboardNode`` receives
the usual ``lite2-target-detection-v1`` event on ``/rescue/detections``.

Only frames with at least one candidate are published; ``~status`` reports
frame counters so an idle detector is still observable.
"""
import argparse
import importlib
import json
from collections import Counter, deque
from pathlib import Path
import sys
from threading import Lock
import time


def _core_directory():
    return Path(__file__).resolve().parents[1] / "controllers" / "sensor_capture"


def main():
    import cv_bridge
    import rospy
    import tf2_ros
    from sensor_msgs.msg import CameraInfo, Image
    from std_msgs.msg import String
    from tf.transformations import quaternion_matrix

    root = Path(rospy.get_param("~source_root"))
    sys.path.insert(0, str(root / "lite2_sim/controllers/sensor_capture"))
    from navigation_core.h_marker import HMarkerDetector
    from navigation_core.rescue import camera_transform_matrix
    from navigation_core.soccer_vision import (
        LatestFrameQueue, aligned_depth_frame, localize_detections)

    queue = LatestFrameQueue()
    rospy.on_shutdown(queue.close)
    lock = Lock()
    depths = deque(maxlen=4)
    camera_info = None
    max_age = float(rospy.get_param("~max_age_s", .5))
    max_delta = float(rospy.get_param("~max_depth_delta_s", .03))
    map_frame = rospy.get_param("~map_frame", "map")
    max_rate = max(.5, float(rospy.get_param("~max_rate_hz", 5.)))
    interval = 1. / max_rate
    bridge = cv_bridge.CvBridge()
    transforms = tf2_ros.Buffer()
    tf2_ros.TransformListener(transforms)
    publisher = rospy.Publisher("/rescue/detections", String, queue_size=1)
    diagnostics = rospy.Publisher("~status", String, queue_size=1)
    detector = HMarkerDetector(rospy.get_param("~model"),
                               confidence=float(rospy.get_param("~confidence", .5)),
                               max_candidates=int(rospy.get_param("~max_candidates", 8)),
                               max_width=int(rospy.get_param("~max_width", 480)))

    def save_info(message):
        nonlocal camera_info
        with lock:
            camera_info = message

    def save_depth(message):
        with lock:
            depths.append(message)

    rospy.Subscriber(rospy.get_param("~color_topic"), Image, queue.put, queue_size=1)
    rospy.Subscriber(rospy.get_param("~depth_topic"), Image, save_depth, queue_size=1)
    rospy.Subscriber(rospy.get_param("~info_topic"), CameraInfo, save_info, queue_size=1)

    counts = Counter()
    inference_samples = deque(maxlen=128)
    next_status = 0.
    next_frame = 0.
    while not rospy.is_shutdown():
        monotonic_now = time.monotonic()
        if monotonic_now >= next_status:
            samples = sorted(inference_samples)
            p95 = samples[(95 * len(samples) - 1) // 100] if samples else None
            diagnostics.publish(String(data=json.dumps(dict(
                counters=dict(counts), pending_frames_replaced=queue.dropped,
                inference_samples=len(samples), inference_p95_ms=p95,
                model_checksum=detector.model_checksum,
                confidence=detector.confidence, max_rate_hz=max_rate))))
            next_status = monotonic_now + 1.
        rgb = queue.get(timeout=.2)
        if rgb is None:
            continue
        monotonic_now = time.monotonic()
        if monotonic_now < next_frame:
            counts["rgb_throttled"] += 1
            continue
        next_frame = monotonic_now + interval
        counts["rgb_dequeued"] += 1
        try:
            stamp = rgb.header.stamp
            frame = rgb.header.frame_id
            now = rospy.Time.now().to_sec
            if not frame or stamp.is_zero() or not 0 <= now() - stamp.to_sec() <= max_age:
                counts["rgb_rejected_before_inference"] += 1
                continue
            color = bridge.imgmsg_to_cv2(rgb, "bgr8")
            event = detector.detect(color, stamp_s=stamp.to_sec(), now_s=now(),
                                    camera=frame, max_age_s=max_age)
            event.update(source="ros1_aligned_rgbd", frame_id=frame,
                         frame_sequence=rgb.header.seq,
                         pending_frames_replaced=queue.dropped)
            if event["image_valid"]:
                inference_samples.append(event["inference_ms"])
                counts["frames_with_proposals"] += bool(event.get("proposed_candidates"))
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
                        dict(zip(("fx", "fy", "cx", "cy"),
                                 (info.K[0], info.K[4], info.K[2], info.K[5]))),
                        tf_camera_to_map=matrix, depth_stamp_s=depth.header.stamp.to_sec(),
                        tf_stamp_s=stamp.to_sec(), now_s=now(), max_age_s=max_age,
                        max_depth_delta_s=max_delta, map_frame=map_frame)
                except (tf2_ros.LookupException, tf2_ros.ConnectivityException,
                        tf2_ros.ExtrapolationException):
                    event["reason"] = "image_time_tf_unavailable"
                except ValueError:
                    event["reason"] = "invalid_rgbd_or_image_time_tf"
            else:
                event["reason"] = "aligned_depth_or_intrinsics_unavailable"
            counts["frames_with_candidates"] += bool(event["detections"])
            counts["frames_with_locations"] += bool(event["localization_valid"])
            if event.get("reason"):
                counts["location:" + event["reason"]] += 1
            if event["detections"]:
                publisher.publish(String(data=json.dumps(event, allow_nan=False)))
                counts["events_published"] += 1
            else:
                counts["frames_without_candidate"] += 1
        except Exception as error:
            counts["frame_errors"] += 1
            rospy.logwarn_throttle(5., "Finish marker frame rejected: %s", error)


def preflight():
    parser = argparse.ArgumentParser(
        description="Check the finish-marker environment without starting ROS.")
    parser.add_argument("--preflight", action="store_true", required=True)
    parser.add_argument("--model", type=Path, required=True)
    args = parser.parse_args()
    if not args.model.is_file():
        parser.error("model file does not exist: " + str(args.model))
    modules = ("rospy", "sensor_msgs.msg", "std_msgs.msg", "cv_bridge", "tf2_ros",
               "tf.transformations", "numpy", "cv2")
    missing = {}
    for name in modules:
        try:
            importlib.import_module(name)
        except Exception as error:
            missing[name] = str(error)
    if missing:
        print(json.dumps(dict(ok=False, import_errors=missing)), file=sys.stderr)
        return 1
    import cv2
    import numpy as np

    sys.path.insert(0, str(_core_directory()))
    from navigation_core.h_marker import HMarkerDetector

    try:
        image = np.full((240, 320, 3), 220, np.uint8)
        cv2.putText(image, "H", (120, 170), cv2.FONT_HERSHEY_SIMPLEX, 2.2,
                    (15, 15, 15), 7, cv2.LINE_AA)
        detector = HMarkerDetector(args.model.resolve(), confidence=0.)
        result = detector.detect(image, stamp_s=1., now_s=1.)
    except Exception as error:
        print(json.dumps(dict(ok=False, smoke_error=str(error))), file=sys.stderr)
        return 1
    print(json.dumps(dict(ok=result["image_valid"],
                          model_checksum=detector.model_checksum,
                          synthetic_detections=len(result["detections"]),
                          synthetic_inference_ms=result["inference_ms"])))
    return 0 if result["image_valid"] else 1


if __name__ == "__main__":
    if "--preflight" in sys.argv:
        raise SystemExit(preflight())
    import rospy
    rospy.init_node("airace_finish_marker")
    main()