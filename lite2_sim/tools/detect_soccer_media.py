"""Run the COCO sports-ball YOLO baseline on an image, image folder, or video.

Example: python lite2_sim/tools/detect_soccer_media.py --input test.mp4 --output out
This emits detection demonstrations and timing only; it computes no accuracy
metrics without labels. Ultralytics downloads the official YOLOv8n weights when
the selected environment is configured for it and the weight file is absent.
"""
from __future__ import annotations

import argparse
import json
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "lite2_sim/controllers/sensor_capture"))

from navigation_core.soccer_vision import UltralyticsSoccerDetector
from navigation_core.rescue import RescueTargetTracker


def image_paths(source):
    path = Path(source)
    if path.is_dir():
        return sorted(item for item in path.rglob("*")
                      if item.suffix.lower() in (".jpg", ".jpeg", ".png", ".bmp"))
    return [path]


def run(source, output, weights="yolov8n.pt", confidence=.25, device=None, save_images=True):
    try:
        import cv2
    except Exception as error:
        raise RuntimeError("OpenCV is required for image/video input: " + str(error))
    detector = UltralyticsSoccerDetector(weights, confidence, device)
    target_tracker = RescueTargetTracker()
    source_path = Path(source)
    output_path = Path(output)
    output_path.mkdir(parents=True, exist_ok=True)
    rows = []

    def consume(frame, stamp_s, frame_id, source_name):
        event = detector.detect(frame, stamp_s=stamp_s, now_s=stamp_s,
            camera="offline_camera", frame_id=frame_id)
        event["source"] = "offline_image_or_video"
        event["source_path"] = str(source_name)
        event["target_events"] = target_tracker.update(event)
        states = {item["track_id"]: item for item in target_tracker.snapshot()}
        for detection in event["detections"]:
            state = states.get(detection.get("track_id"))
            if state:
                detection["target_id"] = state["target_id"]
                detection["candidate_state"] = state["state"]
        if (event["detections"] or event.get("other_detections")) and save_images:
            marked = frame.copy()
            for item in event["detections"]:
                x1, y1, x2, y2 = (int(round(v)) for v in item["bbox_xyxy"])
                cv2.rectangle(marked, (x1, y1), (x2, y2), (30, 220, 30), 2)
                cv2.putText(marked, "sports ball %.2f" % item["confidence"], (x1, max(18, y1-6)),
                    cv2.FONT_HERSHEY_SIMPLEX, .55, (30, 220, 30), 2)
            for item in event.get("other_detections", ()):
                x1, y1, x2, y2 = (int(round(v)) for v in item["bbox_xyxy"])
                cv2.rectangle(marked, (x1, y1), (x2, y2), (20, 20, 240), 2)
                cv2.putText(marked, "%s %.2f" % (item["label"], item["confidence"]),
                    (x1, min(marked.shape[0]-6, y2+18)), cv2.FONT_HERSHEY_SIMPLEX,
                    .55, (20, 20, 240), 2)
            stem = re.sub(r"[^A-Za-z0-9_.-]+", "_", Path(frame_id).stem)
            name = "%s_%06d.jpg" % (stem, len(rows))
            event["image_reference"] = name
            cv2.imwrite(str(output_path / name), marked)
        rows.append(event)

    suffix = source_path.suffix.lower()
    if source_path.is_file() and suffix in (".mp4", ".avi", ".mov", ".mkv", ".webm"):
        capture = cv2.VideoCapture(str(source_path))
        if not capture.isOpened():
            raise ValueError("cannot open video: " + str(source_path))
        fps = capture.get(cv2.CAP_PROP_FPS) or 30.
        frame_number = 0
        while True:
            ok, frame = capture.read()
            if not ok:
                break
            stamp = capture.get(cv2.CAP_PROP_POS_MSEC) / 1000.
            if stamp <= 0:
                stamp = frame_number / fps
            consume(frame, stamp, "%s:%d" % (source_path.name, frame_number), source_path)
            frame_number += 1
        capture.release()
    else:
        for index, path in enumerate(image_paths(source)):
            frame = cv2.imread(str(path))
            if frame is None:
                rows.append(dict(source_path=str(path), image_valid=False,
                                 reason="image_decode_failed", detections=[]))
                continue
            consume(frame, float(index), path.name, path)
    report = dict(schema="lite2-soccer-detection-demo-v1", weights=str(weights),
        class_policy=detector.class_policy, input=str(source_path),
        frames=len(rows), frames_with_detections=sum(bool(row.get("detections")) for row in rows),
        mean_inference_ms=(sum(row.get("inference_ms", 0.) for row in rows) / max(1, len(rows))),
        accuracy_metrics=None, metrics_reason="No independent labeled soccer validation set supplied.",
        results=rows)
    (output_path / "detections.json").write_text(
        json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False), encoding="utf-8")
    return report


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--input", required=True, help="image, video, or directory of images")
    parser.add_argument("--output", required=True)
    parser.add_argument("--weights", default="yolov8n.pt")
    parser.add_argument("--confidence", type=float, default=.25)
    parser.add_argument("--device", default=None)
    parser.add_argument("--no-save-images", action="store_true")
    args = parser.parse_args()
    result = run(args.input, args.output, args.weights, args.confidence,
                 args.device, not args.no_save_images)
    print(json.dumps({key: result[key] for key in (
        "frames", "frames_with_detections", "mean_inference_ms", "accuracy_metrics")},
        ensure_ascii=False))


if __name__ == "__main__":
    main()
