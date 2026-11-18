"""Evaluate a separate one-class YOLO-format validation/test split at IoU .5.

Labels use class 0 for soccer-ball positives; images without label files are
treated as invalid input rather than silently considered negatives.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path


def iou_xyxy(a, b):
    left, top = max(a[0], b[0]), max(a[1], b[1])
    right, bottom = min(a[2], b[2]), min(a[3], b[3])
    intersection = max(0., right-left) * max(0., bottom-top)
    area_a = max(0., a[2]-a[0]) * max(0., a[3]-a[1])
    area_b = max(0., b[2]-b[0]) * max(0., b[3]-b[1])
    return intersection / max(1e-12, area_a+area_b-intersection)


def score_frame(predictions, ground_truth, threshold=.5):
    candidates = [(float(pred["confidence"]), iou_xyxy(pred["bbox_xyxy"], truth), pi, gi)
                  for pi, pred in enumerate(predictions) for gi, truth in enumerate(ground_truth)]
    candidates.sort(key=lambda candidate: (-candidate[0], -candidate[1], candidate[2], candidate[3]))
    matched_predictions, matched_truth = set(), set()
    matched = []
    for _, overlap, pi, gi in candidates:
        if overlap >= threshold and pi not in matched_predictions and gi not in matched_truth:
            matched_predictions.add(pi)
            matched_truth.add(gi)
            matched.append((pi, gi))
    tp = len(matched_predictions)
    return dict(tp=tp, fp=len(predictions)-tp, fn=len(ground_truth)-tp,
        matched=sorted(matched))


def load_labels(path, width, height):
    boxes = []
    for line_number, line in enumerate(path.read_text(encoding="utf-8").splitlines(), 1):
        columns = line.split()
        if not columns:
            continue
        if len(columns) != 5:
            raise ValueError("invalid YOLO label at %s:%d" % (path, line_number))
        class_id, cx, cy, box_width, box_height = map(float, columns)
        if int(class_id) != 0:
            continue
        boxes.append(((cx-box_width/2)*width, (cy-box_height/2)*height,
                      (cx+box_width/2)*width, (cy+box_height/2)*height))
    return boxes


def run(image_dir, labels_dir, weights="yolov8n.pt", iou_threshold=.5):
    import cv2
    from ultralytics import YOLO
    model = YOLO(weights)
    names = model.names
    ball_ids = {int(i) for i, name in (names.items() if isinstance(names, dict) else enumerate(names))
                if str(name).lower() in ("sports ball", "soccer ball", "football", "ball")}
    if not ball_ids:
        raise ValueError("weights have no COCO sports-ball class")
    image_dir, labels_dir = Path(image_dir), Path(labels_dir)
    images = sorted(path for path in image_dir.rglob("*")
                    if path.suffix.lower() in (".jpg", ".jpeg", ".png", ".bmp"))
    if not images:
        raise ValueError("no evaluation images found in " + str(image_dir))
    counts = dict(tp=0, fp=0, fn=0)
    errors = []
    for image_path in images:
        label_path = labels_dir / (image_path.stem + ".txt")
        if not label_path.is_file():
            raise ValueError("missing label file for %s" % image_path)
        image = cv2.imread(str(image_path))
        if image is None:
            raise ValueError("cannot decode %s" % image_path)
        height, width = image.shape[:2]
        gt = load_labels(label_path, width, height)
        result = model.predict(source=image, verbose=False)[0]
        predictions = []
        for box in result.boxes:
            if int(box.cls.item()) in ball_ids:
                predictions.append(dict(bbox_xyxy=[float(v) for v in box.xyxy[0].tolist()],
                                        confidence=float(box.conf.item())))
        score = score_frame(predictions, gt, iou_threshold)
        for key in counts:
            counts[key] += score[key]
        errors.append(dict(image=str(image_path), **score,
            prediction_count=len(predictions), ground_truth_count=len(gt)))
    tp, fp, fn = counts["tp"], counts["fp"], counts["fn"]
    precision = tp / (tp+fp) if tp+fp else None
    recall = tp / (tp+fn) if tp+fn else None
    report = dict(schema="lite2-soccer-labeled-eval-v1", weights=weights,
        class_policy="detector ball class", iou_threshold=iou_threshold,
        images=len(images), **counts, precision=precision, recall=recall,
        f1=(2*tp/(2*tp+fp+fn) if tp+fp+fn else None),
        negative_images=sum(row["ground_truth_count"] == 0 for row in errors),
        negative_images_with_fp=sum(row["ground_truth_count"] == 0 and row["fp"] > 0 for row in errors),
        error_cases=errors, split_note="Caller must provide a session-separated validation/test split.")
    return report


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--images", required=True)
    parser.add_argument("--labels", required=True)
    parser.add_argument("--weights", default="yolov8n.pt")
    parser.add_argument("--iou", type=float, default=.5)
    parser.add_argument("--output", required=True)
    args = parser.parse_args()
    report = run(args.images, args.labels, args.weights, args.iou)
    target = Path(args.output)
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps({key: report[key] for key in ("images", "tp", "fp", "fn", "precision", "recall", "f1")}))


if __name__ == "__main__":
    main()
