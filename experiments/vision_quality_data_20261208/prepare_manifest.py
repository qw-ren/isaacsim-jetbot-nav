"""Inventory raw warehouse camera PNGs; predictions are never ground truth."""
from __future__ import annotations

import hashlib
import json
import struct
from pathlib import Path


ROOT = Path(__file__).resolve().parent
SOURCES = (
    ("feedback09", "holdout_candidate"),
    ("far_range_20261127_01", "annotation_pool"),
)


def png_size(path: Path) -> tuple[int, int]:
    with path.open("rb") as stream:
        header = stream.read(24)
    if header[:8] != b"\x89PNG\r\n\x1a\n" or header[12:16] != b"IHDR":
        raise ValueError(f"Invalid PNG: {path}")
    return struct.unpack(">II", header[16:24])


def records_for(source: str, role: str) -> list[dict]:
    folder = ROOT / "raw" / source
    frames = [json.loads(line) for line in (folder / "frames.jsonl").read_text(encoding="utf-8").splitlines() if line]
    result = []
    seen_names = set()
    for frame in frames:
        name = frame.get("raw", {}).get("rgb") if source != "feedback09" else frame["file"] + ".png"
        if not name or Path(name).name != name or name in seen_names:
            raise ValueError(f"Bad or duplicate image name: {name!r}")
        seen_names.add(name)
        path = folder / name
        if not path.is_file():
            raise FileNotFoundError(path)
        width, height = png_size(path)
        if (width, height) != (320, 240):
            raise ValueError(f"Unexpected camera size {width}x{height}: {path}")
        result.append({
            "image": path.relative_to(ROOT).as_posix(),
            "source_group": source,
            "split_role": role,
            "stamp_ros_sim": frame["stamp"] if source != "feedback09" else frame["packet"]["stamp"],
            "camera_frame_id": frame.get("raw", {}).get("calibration", {}).get("frame_id") if source != "feedback09" else frame["packet"]["diagnostics"]["camera_frame_id"],
            "width": width,
            "height": height,
            "sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
            "annotation_status": "unlabeled",
        })
    all_pngs = {path.name for path in folder.glob("*.png")}
    if all_pngs != seen_names:
        raise ValueError(f"Image/metadata mismatch in {folder}: {sorted(all_pngs ^ seen_names)}")
    return result


def main() -> None:
    rows = [row for source, role in SOURCES for row in records_for(source, role)]
    hashes = [row["sha256"] for row in rows]
    if len(hashes) != len(set(hashes)):
        raise ValueError("Exact duplicate images found across source groups")
    (ROOT / "manifest.jsonl").write_text(
        "".join(json.dumps(row, ensure_ascii=False, sort_keys=True) + "\n" for row in rows), encoding="utf-8"
    )
    print(json.dumps({"total": len(rows), "by_group": {source: sum(r["source_group"] == source for r in rows) for source, _ in SOURCES}, "unique_sha256": len(set(hashes)), "labels": 0}, ensure_ascii=False))


if __name__ == "__main__":
    main()
