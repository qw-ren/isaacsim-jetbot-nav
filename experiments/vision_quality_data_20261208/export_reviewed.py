"""Validate the human review export and stage only confirmed YOLO boxes.

The feedback09 route remains a holdout candidate. This script does not create
a train/val YAML because there is no independent validation route yet.
"""

import argparse
from collections import Counter
import hashlib
import json
import math
from pathlib import Path
import shutil


CLASSES = ["shelf", "wall", "box", "pallet", "barrier", "cart", "sign", "person", "forklift"]
ROLES = {"annotation_pool", "holdout_candidate"}


def check(data, manifest, root):
    errors = []
    warnings = []
    if data.get("schema") != "atongmu.human_annotations.v1":
        errors.append("unexpected annotation schema")
    if data.get("classes") != CLASSES:
        errors.append("class order differs from the nine-class contract")
    images = data.get("images")
    if not isinstance(images, list):
        raise ValueError("images must be a list")
    if len(images) != len(manifest):
        errors.append(f"image count {len(images)} != manifest count {len(manifest)}")
    seen = set()
    reviewed = []
    pending = []
    counts = Counter()
    for index, row in enumerate(images, 1):
        name = row.get("image")
        if not isinstance(name, str) or name not in manifest or name in seen:
            errors.append(f"row {index}: unknown or duplicate image {name!r}")
            continue
        seen.add(name)
        expected = manifest[name]
        for field in ("sha256", "width", "height", "source_group", "split_role"):
            if row.get(field) != expected.get(field):
                errors.append(f"row {index}: {field} differs from manifest")
        if row.get("split_role") not in ROLES:
            errors.append(f"row {index}: unknown split role")
        image_path = (root / name).resolve()
        try:
            image_path.relative_to(root.resolve())
            within_root = True
        except ValueError:
            within_root = False
        if not within_root or not image_path.is_file():
            errors.append(f"row {index}: original image missing or outside data root")
        elif hashlib.sha256(image_path.read_bytes()).hexdigest() != row.get("sha256"):
            errors.append(f"row {index}: original image SHA256 mismatch")
        boxes = row.get("boxes")
        if not isinstance(boxes, list):
            errors.append(f"row {index}: boxes must be a list")
            continue
        for j, box in enumerate(boxes, 1):
            try:
                cls = box["class_id"]
                x1, y1, x2, y2 = box["bbox"]
                if type(cls) is not int or not 0 <= cls < len(CLASSES):
                    raise ValueError("invalid class")
                if not all(type(v) in (int, float) for v in (x1, y1, x2, y2)):
                    raise ValueError("non-numeric box")
                if not (0 <= x1 < x2 <= row["width"] and 0 <= y1 < y2 <= row["height"]):
                    raise ValueError("box outside image or empty")
                if type(box.get("ignore")) is not bool:
                    raise ValueError("missing ignore flag")
                provenance = box.get("provenance")
                if provenance not in ("human_drawn", "model_suggestion", "human_confirmed_model"):
                    raise ValueError("unexpected box provenance")
                if provenance != "human_drawn":
                    sha = box.get("model_sha256", "")
                    confidence = box.get("confidence")
                    if (not isinstance(sha, str) or len(sha) != 64 or any(c not in '0123456789abcdef' for c in sha)
                            or type(confidence) not in (int, float) or not math.isfinite(confidence)
                            or not 0 <= confidence <= 1 or not isinstance(box.get('original_prediction'), dict)):
                        raise ValueError("missing model suggestion provenance")
                    if provenance == "model_suggestion" and row.get("status") == "human_reviewed":
                        raise ValueError("model suggestion has not been explicitly confirmed")
            except (KeyError, TypeError, ValueError) as exc:
                errors.append(f"row {index} box {j}: {exc}")
                continue
            counts["ignore" if box["ignore"] else CLASSES[cls]] += 1
        status = row.get("status")
        if status == "human_reviewed":
            if not row.get("reviewer") or not row.get("reviewed_at"):
                errors.append(f"row {index}: reviewed without reviewer or time")
            if any(box.get("ignore") for box in boxes):
                pending.append({"row": index, "image": name, "reason": "ignore regions need a compatible trainer"})
            else:
                reviewed.append(row)
            if "\ufffd" in row.get("reviewer", ""):
                warnings.append(f"row {index}: reviewer name contains replacement characters")
        elif status == "unreviewed":
            pending.append({"row": index, "image": name, "reason": "human review not confirmed", "boxes": len(boxes)})
        else:
            errors.append(f"row {index}: unknown review status {status!r}")
    if set(manifest) != seen:
        errors.append(f"{len(set(manifest) - seen)} manifest images absent from export")
    return errors, warnings, counts, reviewed, pending


def export(data_path, root, destination):
    manifest_rows = [json.loads(line) for line in (root / "manifest.jsonl").read_text(encoding="utf-8").splitlines()]
    manifest = {row["image"]: row for row in manifest_rows}
    if len(manifest) != len(manifest_rows):
        raise ValueError("duplicate image in manifest")
    data = json.loads(data_path.read_text(encoding="utf-8"))
    errors, warnings, counts, reviewed, pending = check(data, manifest, root)
    report = {
        "source_file": str(data_path),
        "source_sha256": hashlib.sha256(data_path.read_bytes()).hexdigest(),
        "images_total": len(data["images"]),
        "images_reviewed": sum(row.get("status") == "human_reviewed" for row in data["images"]),
        "images_staged": len(reviewed),
        "boxes_by_class_all": dict(counts),
        "staged_by_role": dict(Counter(row["split_role"] for row in reviewed)),
        "pending": pending,
        "warnings": warnings,
        "errors": errors,
        "training_ready": False,
        "reason": "export verifies annotations only; independent train/validation/test separation requires a separate audit",
    }
    if errors:
        raise ValueError(json.dumps(report, ensure_ascii=False, indent=2))
    if destination.exists():
        raise FileExistsError(destination)
    destination.mkdir(parents=True)
    shutil.copy2(data_path, destination / "source_annotations.json")
    for row in reviewed:
        role = row["split_role"]
        source = Path(row["image"])
        relative = Path(role) / row["source_group"] / source.name
        image_out = destination / "images" / relative
        label_out = destination / "labels" / relative.with_suffix(".txt")
        image_out.parent.mkdir(parents=True, exist_ok=True)
        label_out.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(root / source, image_out)
        width, height = row["width"], row["height"]
        lines = []
        for box in row["boxes"]:
            x1, y1, x2, y2 = box["bbox"]
            lines.append(f'{box["class_id"]} {(x1+x2)/(2*width):.8f} {(y1+y2)/(2*height):.8f} {(x2-x1)/width:.8f} {(y2-y1)/height:.8f}')
        label_out.write_text("\n".join(lines) + ("\n" if lines else ""), encoding="ascii")
    (destination / "audit.json").write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("annotations", type=Path)
    parser.add_argument("--root", type=Path, default=Path(__file__).resolve().parent)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    print(json.dumps(export(args.annotations, args.root, args.output), ensure_ascii=False, indent=2))
