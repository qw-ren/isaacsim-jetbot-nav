"""Build an isolated real/synthetic nine-class YOLO training pool."""
import argparse
import json
from pathlib import Path
import shutil


NAMES = ["shelf", "wall", "box", "pallet", "barrier", "cart", "sign", "person", "forklift"]


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--real", type=Path, required=True)
    ap.add_argument("--synthetic", type=Path, required=True)
    ap.add_argument("--output", type=Path, required=True)
    ap.add_argument("--cloud-path", required=True)
    args = ap.parse_args()
    if args.output.exists():
        raise FileExistsError(args.output)
    data = json.loads((args.real / "source_annotations.json").read_text(encoding="utf-8"))
    real_rows = [r for r in data["images"] if r["split_role"] == "annotation_pool"]
    if len(real_rows) != 137 or any(r["status"] != "human_reviewed" for r in real_rows):
        raise ValueError("expected 137 reviewed real training frames")
    synthetic = sorted((args.synthetic / "images").rglob("*.png"))
    if len(synthetic) != 120:
        raise ValueError("expected 120 synthetic frames")
    images_out = args.output / "images" / "train"
    labels_out = args.output / "labels" / "train"
    images_out.mkdir(parents=True)
    labels_out.mkdir(parents=True)
    for repeat in range(2):
        for i, row in enumerate(real_rows):
            original = args.real / "images" / row["split_role"] / row["source_group"] / Path(row["image"]).name
            label = args.real / "labels" / row["split_role"] / row["source_group"] / Path(row["image"]).with_suffix(".txt").name
            stem = f"real{repeat}_{i:04d}"
            shutil.copy2(original, images_out / f"{stem}.png")
            shutil.copy2(label, labels_out / f"{stem}.txt")
    for i, image in enumerate(synthetic):
        label = args.synthetic / "labels" / image.parent.name / f"{image.stem}.txt"
        lines = label.read_text(encoding="ascii").splitlines()
        if len(lines) != 1:
            raise ValueError(f"expected one whole forklift box in {label}")
        values = lines[0].split()
        if len(values) != 5 or values[0] != "0" or not all(0 <= float(v) <= 1 for v in values[1:]):
            raise ValueError(f"bad synthetic forklift box in {label}")
        stem = f"synth_{i:04d}"
        shutil.copy2(image, images_out / f"{stem}.png")
        (labels_out / f"{stem}.txt").write_text("8 " + " ".join(values[1:]) + "\n", encoding="ascii")
    yaml = [f"path: {args.cloud_path}", "train: images/train", "val: images/train", "names:"]
    yaml += [f"  {i}: {name}" for i, name in enumerate(NAMES)]
    (args.output / "data_exploratory.yaml").write_text("\n".join(yaml) + "\n", encoding="utf-8")
    (args.output / "provenance.json").write_text(json.dumps({"real_unique": len(real_rows), "real_repeat": 2, "synthetic": len(synthetic), "total_training_records": len(real_rows)*2 + len(synthetic), "validation_independent": False, "synthetic_class_remap": {"0": 8}}, indent=2) + "\n", encoding="utf-8")
    print("built", len(real_rows)*2 + len(synthetic), "training records")


if __name__ == "__main__":
    main()
