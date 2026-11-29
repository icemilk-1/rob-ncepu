#!/usr/bin/env python3
"""Train the classical letter-H classifier from site camera frames.

The classifier is HOG + an OpenCV SVM over candidate patches produced by
``navigation_core.h_marker.candidate_boxes``. Training on the same candidates
the node proposes at run time keeps train/inference consistent and reports the
candidate generator's own recall separately.

Labels file (JSON)::

    {
      "frames": {"subdir/frame_0001.jpg": [[x1, y1, x2, y2], ...], ...},
      "sessions": {"subdir/frame_0001.jpg": "site-a"}          # optional
    }

Paths are relative to the ``--frames`` root. Frames without an entry are
treated as H-free; every frame that contains the marker must be listed. The
split is by session when ``sessions`` is present, otherwise random by frame
with a fixed seed.

Evidence level: OFFLINE-ONLY until trained and evaluated on site frames.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import random
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO_ROOT / "lite2_sim" / "controllers" / "sensor_capture"))

from navigation_core.h_marker import (PATCH_SIZE, candidate_boxes,  # noqa: E402
                                      extract_patch, hog_descriptor)

IMAGE_SUFFIXES = {".jpg", ".jpeg", ".png", ".bmp"}
MATCH_IOU = .4


def load_labels(path):
    payload = json.loads(Path(path).read_text(encoding="utf-8"))
    return payload.get("frames", {}), payload.get("sessions", {})


def list_frames(directory):
    root = Path(directory)
    return sorted(path for path in root.rglob("*")
                  if path.is_file() and path.suffix.lower() in IMAGE_SUFFIXES)


def relative_name(path, root):
    return path.relative_to(root).as_posix()


def split_frames(frames, sessions, root, val_fraction, seed):
    if val_fraction <= 0:
        return frames, []
    if sessions:
        names = sorted(set(sessions.get(relative_name(path, root), "") for path in frames))
        names = [name for name in names if name]
        if len(names) < 2:
            raise SystemExit("need at least two named sessions to split by session")
        count = max(1, min(len(names) - 1, int(round(len(names) * val_fraction))))
        held = set(names[-count:])
        train = [path for path in frames
                 if sessions.get(relative_name(path, root), "") not in held]
        val = [path for path in frames
               if sessions.get(relative_name(path, root), "") in held]
        return train, val
    rng = random.Random(seed)
    shuffled = list(frames)
    rng.shuffle(shuffled)
    count = max(1, int(round(len(shuffled) * val_fraction)))
    return sorted(shuffled[count:]), sorted(shuffled[:count])


def iou(first, second):
    x1, y1 = max(first[0], second[0]), max(first[1], second[1])
    x2, y2 = min(first[2], second[2]), min(first[3], second[3])
    if x2 <= x1 or y2 <= y1:
        return 0.
    inter = (x2 - x1) * (y2 - y1)
    union = ((first[2] - first[0]) * (first[3] - first[1])
             + (second[2] - second[0]) * (second[3] - second[1]) - inter)
    return inter / union if union > 0 else 0.


def match_boxes(gt_boxes, candidates):
    """Return ``(pairs, unmatched_candidates)`` by greedy maximum IoU."""
    remaining = list(candidates)
    pairs = []
    for index, gt in enumerate(gt_boxes):
        best, best_iou = None, MATCH_IOU
        for candidate in remaining:
            value = iou(gt, candidate)
            if value > best_iou:
                best, best_iou = candidate, value
        if best is not None:
            remaining.remove(best)
            pairs.append((index, best))
    return pairs, remaining


def candidate_fn(args):
    def propose(image):
        return candidate_boxes(image, max_width=args.max_width, max_boxes=args.max_boxes)
    return propose


def collect(root, labels, frames, propose, cv2, log):
    samples, targets = [], []
    stats = dict(frames=0, gt=0, candidates=0, gt_matched=0, patches_rejected=0)
    for path in frames:
        image = cv2.imread(str(path))
        if image is None:
            log("skip unreadable frame: %s" % path)
            continue
        gt_boxes = [tuple(float(value) for value in box)
                    for box in labels.get(relative_name(path, root), [])]
        candidates = propose(image)
        pairs, unmatched = match_boxes(gt_boxes, candidates)
        stats["frames"] += 1
        stats["gt"] += len(gt_boxes)
        stats["candidates"] += len(candidates)
        stats["gt_matched"] += len(pairs)
        for _, box in pairs:
            patch = extract_patch(image, box)
            if patch is None:
                stats["patches_rejected"] += 1
                continue
            samples.append(hog_descriptor(patch))
            targets.append(1)
        for box in unmatched:
            patch = extract_patch(image, box)
            if patch is None:
                stats["patches_rejected"] += 1
                continue
            samples.append(hog_descriptor(patch))
            targets.append(0)
    return samples, targets, stats


def margins(model, samples, cv2):
    import numpy as np
    _, values = model.predict(np.asarray(samples, dtype=np.float32),
                              flags=cv2.ml.STAT_MODEL_RAW_OUTPUT)
    return np.asarray(values).reshape(-1)


def evaluate(root, labels, frames, propose, model, sign, cv2):
    report = dict(frames=0, gt=0, gt_matched=0, candidates=0, accepted=0,
                  accepted_tp=0, accepted_fp=0)
    for path in frames:
        image = cv2.imread(str(path))
        if image is None:
            continue
        gt_boxes = [tuple(float(value) for value in box)
                    for box in labels.get(relative_name(path, root), [])]
        candidates = propose(image)
        report["frames"] += 1
        report["gt"] += len(gt_boxes)
        report["candidates"] += len(candidates)
        report["gt_matched"] += len(match_boxes(gt_boxes, candidates)[0])
        boxes, features = [], []
        for box in candidates:
            patch = extract_patch(image, box)
            if patch is None:
                continue
            boxes.append(box)
            features.append(hog_descriptor(patch))
        if not features:
            continue
        for box, margin in zip(boxes, margins(model, features, cv2)):
            if sign * margin <= 0:
                continue
            report["accepted"] += 1
            if any(iou(gt, box) >= MATCH_IOU for gt in gt_boxes):
                report["accepted_tp"] += 1
            else:
                report["accepted_fp"] += 1
    report["gt_recall"] = report["gt_matched"] / report["gt"] if report["gt"] else None
    report["precision"] = (report["accepted_tp"] / report["accepted"]
                           if report["accepted"] else None)
    report["fp_per_frame"] = (report["accepted_fp"] / report["frames"]
                              if report["frames"] else None)
    report["end_to_end_recall"] = (report["accepted_tp"] / report["gt"]
                                   if report["gt"] else None)
    return report


def main():
    parser = argparse.ArgumentParser(description="Train the letter-H SVM from site frames.")
    parser.add_argument("--frames", required=True, help="frame directory")
    parser.add_argument("--labels", required=True, help="frames/labels JSON")
    parser.add_argument("--output", required=True, help="model output directory")
    parser.add_argument("--val-fraction", type=float, default=.25)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--kernel", choices=("linear", "rbf"), default="linear")
    parser.add_argument("--C", type=float, default=1.)
    parser.add_argument("--gamma", type=float, default=0.)
    parser.add_argument("--max-width", type=int, default=480)
    parser.add_argument("--max-boxes", type=int, default=8)
    args = parser.parse_args()

    import numpy as np
    import cv2

    def log(message):
        print(message, file=sys.stderr, flush=True)

    root = Path(args.frames).resolve()
    labels, sessions = load_labels(args.labels)
    frames = list_frames(root)
    if not frames:
        raise SystemExit("no frames under %s" % root)
    train_frames, val_frames = split_frames(frames, sessions, root,
                                            args.val_fraction, args.seed)
    log("train frames %d / val frames %d" % (len(train_frames), len(val_frames)))

    propose = candidate_fn(args)
    samples, targets, stats = collect(root, labels, train_frames, propose, cv2, log)
    positives = int(sum(targets))
    negatives = len(targets) - positives
    log("candidates %d (positive %d / negative %d)" % (len(samples), positives, negatives))
    if positives < 2 or negatives < 2:
        raise SystemExit("need at least two positive and two negative candidates; "
                         "got %d / %d" % (positives, negatives))

    model = cv2.ml.SVM_create()
    model.setType(cv2.ml.SVM_C_SVC)
    model.setKernel(cv2.ml.SVM_LINEAR if args.kernel == "linear" else cv2.ml.SVM_RBF)
    model.setC(float(args.C))
    if args.kernel == "rbf" and args.gamma > 0:
        model.setGamma(float(args.gamma))
    model.setTermCriteria((cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER,
                           2000, 1e-4))
    total = float(len(targets))
    model.setClassWeights(np.asarray(
        [total / (2. * positives), total / (2. * negatives)], dtype=np.float32))
    model.train(np.asarray(samples, dtype=np.float32), cv2.ml.ROW_SAMPLE,
                np.asarray(targets, dtype=np.int32))

    train_margins = margins(model, samples, cv2)
    labels_int = np.asarray(targets)
    sign = (1. if float(train_margins[labels_int == 1].mean())
            >= float(train_margins[labels_int == 0].mean()) else -1.)
    signed = sign * train_margins
    output = Path(args.output)
    output.mkdir(parents=True, exist_ok=True)
    svm_path = output / "h_marker.svm.xml"
    model.save(str(svm_path))
    meta = dict(schema="lite2-h-marker-model-v1", svm_file=svm_path.name,
                sha256=hashlib.sha256(svm_path.read_bytes()).hexdigest().upper(),
                patch_size=PATCH_SIZE, score_bias=0., score_sign=sign,
                score_scale=max(.25, float(np.std(signed)) or 1.),
                kernel=args.kernel, C=args.C,
                train_frames=len(train_frames), candidates=len(samples),
                positives=positives, negatives=negatives,
                gt_recall=(stats["gt_matched"] / stats["gt"]) if stats["gt"] else None)
    (output / "h_marker.json").write_text(json.dumps(meta, indent=2), encoding="utf-8")

    report = dict(model=meta)
    if val_frames:
        report["validation"] = evaluate(root, labels, val_frames, propose, model,
                                        sign, cv2)
    print(json.dumps(report, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())