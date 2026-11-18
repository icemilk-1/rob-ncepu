"""Fine-tune YOLOv8n on HSLVision and evaluate its held-out test split."""
from __future__ import annotations

import argparse
import json
from pathlib import Path


def train(data, weights, output, epochs=10, batch=8, image_size=640, device=0, fraction=1.):
    from ultralytics import YOLO

    output = Path(output).resolve()
    output.mkdir(parents=True, exist_ok=True)
    model = YOLO(str(weights))
    model.train(data=str(data), epochs=int(epochs), imgsz=int(image_size), batch=int(batch),
        device=device, workers=0, patience=5, seed=20261118, deterministic=True,
        project=str(output), name="hslvision_yolov8n", exist_ok=True, cache=False,
        amp=True, fraction=float(fraction), plots=False, verbose=True)
    best = output / "hslvision_yolov8n" / "weights" / "best.pt"
    if not best.is_file():
        raise FileNotFoundError("training did not produce best.pt: " + str(best))
    model = YOLO(str(best))
    metrics = model.val(data=str(data), split="test", classes=[0], imgsz=int(image_size),
        batch=int(batch), device=device, workers=0, plots=False, project=str(output),
        name="hslvision_test", exist_ok=True, verbose=True)
    result = {
        "schema": "lite2-hslvision-train-result-v1",
        "dataset_revision": "7c0b480d8ecbc3ccb8bc2efc46db8dfd5a4fa67a",
        "initial_weights": str(weights), "best_weights": str(best),
        "train_config": {"epochs": int(epochs), "batch": int(batch),
            "image_size": int(image_size), "device": str(device), "fraction": float(fraction),
            "seed": 20261118},
        "test_split": "HSLVision upstream held-out test; class 0 ball only",
        "metrics": {"precision": float(metrics.box.p[0]), "recall": float(metrics.box.r[0]),
            "map50": float(metrics.box.ap50[0]), "map50_95": float(metrics.box.ap[0]),
            "test_images": len(list((Path(data).resolve().parent / "images" / "test").glob("*")))},
        "domain_limit": "HSL humanoid soccer fields; not Lite2 rubble scenes",
    }
    result_path = output / "training_result.json"
    result_path.write_text(json.dumps(result, indent=2, ensure_ascii=False), encoding="utf-8")
    return result


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--data", default="research/rescue_vision/data/hslvision_yolo/data.yaml")
    parser.add_argument("--weights", default="research/rescue_vision/weights/yolov8n.pt")
    parser.add_argument("--output", default="research/rescue_vision/training")
    parser.add_argument("--epochs", type=int, default=10)
    parser.add_argument("--batch", type=int, default=8)
    parser.add_argument("--image-size", type=int, default=640)
    parser.add_argument("--device", default="0")
    parser.add_argument("--fraction", type=float, default=1.,
                        help="fraction of the upstream train split to use (default 1.0)")
    args = parser.parse_args()
    result = train(args.data, args.weights, args.output, args.epochs, args.batch,
                   args.image_size, args.device, args.fraction)
    print(json.dumps(result, ensure_ascii=False))


if __name__ == "__main__":
    main()
