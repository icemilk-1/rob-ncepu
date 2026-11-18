"""Download/export HSLVision from its official Hugging Face dataset-server API."""
from __future__ import annotations

import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
import json
from pathlib import Path
import re
import time
from urllib.parse import urlencode
from urllib.request import Request, urlopen

BASE = "https://datasets-server.huggingface.co/rows"
DATASET = "whirlwind-ams/hslvision"
REVISION = "7c0b480d8ecbc3ccb8bc2efc46db8dfd5a4fa67a"
CLASSES = ["ball", "goalpost", "robot", "l_intersection", "penalty_mark",
           "t_intersection", "x_intersection"]
SPLIT_COUNTS = {"train": 4247, "valid": 910, "test": 911}


def get_json(url):
    request = Request(url, headers={"User-Agent": "Lite2RescueVision/1.0"})
    last_error = None
    for attempt in range(5):
        try:
            with urlopen(request, timeout=60) as response:
                return json.loads(response.read().decode("utf-8"))
        except Exception as error:
            last_error = error
            time.sleep(1. * (attempt + 1))
    raise RuntimeError("dataset-server request failed: %s" % last_error)


def download_image(row, path):
    last_error = None
    for attempt in range(4):
        try:
            request = Request(row["image"]["src"], headers={"User-Agent": "Lite2RescueVision/1.0"})
            with urlopen(request, timeout=60) as response:
                body = response.read()
            if not body:
                raise ValueError("empty image response")
            path.write_bytes(body)
            return len(body)
        except Exception as error:
            last_error = error
            time.sleep(.5 * (attempt + 1))
    raise RuntimeError("image download failed for %s: %s" % (row.get("filename"), last_error))


def export(output: Path, limits=None, workers=8):
    output = output.resolve()
    limits = limits or {"train": None, "valid": None, "test": None}
    manifest = {"source": "HSLVision", "repo": DATASET, "revision": REVISION,
        "license": "CC BY 4.0", "splits": {}, "classes": CLASSES,
        "bbox_source_format": "absolute COCO xywh", "images_downloaded": 0,
        "bytes_downloaded": 0}
    for source_split, target_split in (("train", "train"), ("valid", "val"), ("test", "test")):
        cap = limits.get(source_split)
        image_dir = output / "images" / target_split
        label_dir = output / "labels" / target_split
        image_dir.mkdir(parents=True, exist_ok=True)
        label_dir.mkdir(parents=True, exist_ok=True)
        existing_images = len(list(image_dir.glob("*.jpg")))
        existing_labels = len(list(label_dir.glob("*.txt")))
        if existing_images != existing_labels:
            raise RuntimeError("cannot resume %s: %d images but %d labels" %
                               (target_split, existing_images, existing_labels))
        offset, exported, byte_count = existing_images, existing_images, 0
        if cap is None and exported > SPLIT_COUNTS[source_split]:
            raise RuntimeError("existing %s export exceeds upstream split size" % target_split)
        target_count = SPLIT_COUNTS[source_split] if cap is None else cap
        while exported < target_count:
            length = min(100, target_count - exported)
            query = urlencode({"dataset": DATASET, "config": "default", "split": source_split,
                               "offset": offset, "length": length})
            page = get_json(BASE + "?" + query)
            rows = [item["row"] for item in page.get("rows", [])]
            if not rows:
                break
            prepared = []
            for row in rows:
                stem = re.sub(r"[^A-Za-z0-9_.-]+", "_", Path(row["filename"]).stem)
                name = "%s_%06d" % (stem, offset + len(prepared))
                prepared.append((row, name))
            with ThreadPoolExecutor(max_workers=workers) as pool:
                jobs = [pool.submit(download_image, row, image_dir / (name + ".jpg"))
                        for row, name in prepared]
                for job in as_completed(jobs):
                    byte_count += job.result()
            for row, name in prepared:
                width, height = int(row["width"]), int(row["height"])
                lines = []
                objects = row["objects"]
                for category, bbox in zip(objects["category"], objects["bbox"]):
                    category = int(category)
                    if category < 1 or category > len(CLASSES):
                        continue
                    x, y, box_width, box_height = (float(value) for value in bbox)
                    if box_width <= 0 or box_height <= 0:
                        continue
                    cx = min(1., max(0., (x + box_width / 2) / width))
                    cy = min(1., max(0., (y + box_height / 2) / height))
                    bw = min(1., max(0., box_width / width))
                    bh = min(1., max(0., box_height / height))
                    lines.append("%d %.7f %.7f %.7f %.7f" % (category - 1, cx, cy, bw, bh))
                (label_dir / (name + ".txt")).write_text("\n".join(lines), encoding="utf-8")
            offset += len(rows)
            exported += len(rows)
            print("%s %d images (%.1f MiB)" % (target_split, exported, byte_count / 1048576), flush=True)
            if len(rows) < length:
                break
        byte_count = sum(path.stat().st_size for path in image_dir.glob("*.jpg"))
        manifest["splits"][target_split] = {"images": exported, "bytes": byte_count,
            "upstream_split": source_split}
        manifest["images_downloaded"] += exported
        manifest["bytes_downloaded"] += byte_count
    yaml = "path: %s\ntrain: images/train\nval: images/val\ntest: images/test\nnames:\n" % output.as_posix()
    yaml += "".join("  %d: %s\n" % (index, name) for index, name in enumerate(CLASSES))
    (output / "data.yaml").write_text(yaml, encoding="utf-8")
    (output / "dataset_manifest.json").write_text(json.dumps(manifest, indent=2), encoding="utf-8")
    return manifest


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", default="research/rescue_vision/data/hslvision_yolo")
    parser.add_argument("--train-limit", type=int, default=None)
    parser.add_argument("--valid-limit", type=int, default=None)
    parser.add_argument("--test-limit", type=int, default=None)
    parser.add_argument("--workers", type=int, default=8)
    args = parser.parse_args()
    limits = {"train": args.train_limit, "valid": args.valid_limit, "test": args.test_limit}
    export(Path(args.output), limits if any(value is not None for value in limits.values()) else None,
           max(1, min(16, args.workers)))


if __name__ == "__main__":
    main()
