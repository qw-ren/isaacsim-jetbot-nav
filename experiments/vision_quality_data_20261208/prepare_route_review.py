"""Package new route RGBs for human review with conservative duplicate screening.

Pixel MAE is only a leakage screening heuristic, not proof of independence.
No detector output is copied into the annotation template.
"""
import argparse
import hashlib
import json
from pathlib import Path
import shutil

import numpy as np
from PIL import Image


def pixels(path):
    with Image.open(path) as im:
        if im.size != (320, 240):
            raise ValueError(f'Unexpected camera resolution: {path}: {im.size}')
        return np.asarray(im.convert('RGB').resize((80, 60)), dtype=np.float32)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--evidence', type=Path, required=True)
    ap.add_argument('--reference', type=Path, required=True, help='Existing exported images directory')
    ap.add_argument('--output', type=Path, required=True)
    ap.add_argument('--group', required=True)
    ap.add_argument('--mae-threshold', type=float, default=5.0)
    args = ap.parse_args()
    if not np.isfinite(args.mae_threshold) or args.mae_threshold < 0:
        raise ValueError('Invalid MAE threshold')
    references = sorted(args.reference.rglob('*.png'))
    if not references:
        raise ValueError('No reference images')
    reference_pixels = np.stack([pixels(p) for p in references])
    reference_hashes = {hashlib.sha256(p.read_bytes()).hexdigest() for p in references}
    frames = [json.loads(s) for s in (args.evidence/'frames.jsonl').read_text().splitlines() if s]
    args.output.mkdir(parents=True, exist_ok=False)
    (args.output/'raw').mkdir()
    records, audit, seen = [], [], set()
    for frame in frames:
        name = frame['raw']['rgb']
        if Path(name).name != name or name in seen:
            raise ValueError('Invalid or repeated RGB filename')
        seen.add(name)
        path = args.evidence/name
        digest = hashlib.sha256(path.read_bytes()).hexdigest()
        mae = np.mean(np.abs(reference_pixels-pixels(path)), axis=(1, 2, 3))
        idx = int(np.argmin(mae))
        exclude = digest in reference_hashes or float(mae[idx]) <= args.mae_threshold
        audit.append(dict(image=name, sha256=digest, nearest_reference=str(references[idx]),
                          min_rgb_mae_80x60=float(mae[idx]), excluded=exclude))
        if exclude:
            continue
        shutil.copy2(path, args.output/'raw'/name)
        records.append(dict(image='raw/'+name, width=320, height=240, sha256=digest,
                            source_group=args.group, split_role='holdout_candidate',
                            stamp=frame['stamp'], status='unreviewed'))
    (args.output/'manifest.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in records))
    report = dict(source_frames=len(frames), retained=len(records), excluded=len(frames)-len(records),
                  reference_images=len(references), threshold=args.mae_threshold,
                  method='RGB MAE at 80x60 plus exact SHA256; not proof of independence',
                  human_reviewed=0, training_ready=False, frames=audit)
    (args.output/'duplicate_audit.json').write_text(json.dumps(report, indent=2))
    print(json.dumps({k:v for k,v in report.items() if k != 'frames'}))


if __name__ == '__main__':
    main()
