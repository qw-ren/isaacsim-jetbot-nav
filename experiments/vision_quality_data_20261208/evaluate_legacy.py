"""Evaluate the frozen eight-class model on reviewed feedback09 frames.

Reports fixed-threshold counts, not mAP. Forklift is absent from the old
model and is measured only as overlapping false detections of other classes.
"""
import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path

from ultralytics import YOLO


def iou(a, b):
    left = max(a[0], b[0])
    top = max(a[1], b[1])
    right = min(a[2], b[2])
    bottom = min(a[3], b[3])
    intersection = max(0, right - left) * max(0, bottom - top)
    area_a = (a[2] - a[0]) * (a[3] - a[1])
    area_b = (b[2] - b[0]) * (b[3] - b[1])
    return intersection / (area_a + area_b - intersection) if area_a + area_b > intersection else 0.0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dataset", type=Path, required=True)
    parser.add_argument("--weights", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--confidence", type=float, default=0.25)
    parser.add_argument("--iou", type=float, default=0.5)
    parser.add_argument("--skip-first-holdout", type=int, default=0, help="Diagnostic only: omit the first N feedback frames")
    args = parser.parse_args()
    data = json.loads((args.dataset / "source_annotations.json").read_text(encoding="utf-8"))
    rows = [r for r in data["images"] if r["split_role"] == "holdout_candidate"]
    rows = rows[args.skip_first_holdout:]
    if not rows or any(r["status"] != "human_reviewed" or any(b["ignore"] for b in r["boxes"]) for r in rows):
        raise ValueError("holdout route must be fully reviewed and free of ignore regions")
    model = YOLO(str(args.weights))
    names = model.names
    class_count = len(names)
    if class_count not in (8, 9) or [names[i] for i in range(class_count)] != data["classes"][:class_count]:
        raise ValueError("model classes do not match annotation classes")
    scores = {name: Counter(tp=0, fp=0, fn=0, support=0) for name in data["classes"][:class_count]}
    forklift_overlap = Counter()
    predictions = []
    for row in rows:
        image = args.dataset / "images" / row["split_role"] / row["source_group"] / Path(row["image"]).name
        if hashlib.sha256(image.read_bytes()).hexdigest() != row["sha256"]:
            raise ValueError(f"image SHA256 differs: {image}")
        result = model.predict(str(image), conf=args.confidence, verbose=False)[0]
        preds = [{"class_id": int(b.cls.item()), "confidence": float(b.conf.item()), "bbox": [float(v) for v in b.xyxy[0].tolist()]} for b in result.boxes]
        gt = [b for b in row["boxes"] if not b["ignore"]]
        for cls in range(class_count):
            truths = [b for b in gt if b["class_id"] == cls]
            detections = sorted((p for p in preds if p["class_id"] == cls), key=lambda p: -p["confidence"])
            name = data["classes"][cls]
            scores[name]["support"] += len(truths)
            matched = set()
            for pred in detections:
                candidates = [(iou(pred["bbox"], truth["bbox"]), j) for j, truth in enumerate(truths) if j not in matched]
                best, index = max(candidates, default=(0.0, -1))
                if best >= args.iou:
                    matched.add(index)
                    scores[name]["tp"] += 1
                else:
                    scores[name]["fp"] += 1
            scores[name]["fn"] += len(truths) - len(matched)
        forklifts = [b for b in gt if b["class_id"] == 8]
        for pred in preds:
            if class_count == 8 and any(iou(pred["bbox"], f["bbox"]) >= args.iou for f in forklifts):
                forklift_overlap[data["classes"][pred["class_id"]]] += 1
        predictions.append({"image": row["image"], "predictions": preds})
    report = {
        "weights_sha256": hashlib.sha256(args.weights.read_bytes()).hexdigest(),
        "annotations_sha256": hashlib.sha256((args.dataset / "source_annotations.json").read_bytes()).hexdigest(),
        "frames": len(rows), "skipped_first_holdout": args.skip_first_holdout, "confidence": args.confidence, "match_iou": args.iou,
        "per_class": {name: {**count, "precision": count["tp"] / (count["tp"] + count["fp"]) if count["tp"] + count["fp"] else None, "recall": count["tp"] / count["support"] if count["support"] else None} for name, count in scores.items()},
        "forklift_overlapping_old_class_predictions": dict(forklift_overlap),
        "forklift_ground_truth_boxes": sum(b["class_id"] == 8 for r in rows for b in r["boxes"]),
        "notes": "Fixed threshold and IoU only; not mAP. Forklift overlap count applies only to the eight-class model.",
    }
    args.output.mkdir(parents=True, exist_ok=True)
    (args.output / "report.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    (args.output / "predictions.json").write_text(json.dumps(predictions) + "\n", encoding="utf-8")
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
