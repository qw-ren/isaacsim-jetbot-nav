"""Run a second candidate on raw route images for disagreement screening only."""
import argparse
import hashlib
import json
from pathlib import Path


def main():
    from ultralytics import YOLO
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--evidence', type=Path, required=True)
    ap.add_argument('--weights', type=Path, required=True)
    ap.add_argument('--output', type=Path, required=True)
    args = ap.parse_args()
    model = YOLO(str(args.weights))
    names = [model.names[i] for i in range(len(model.names))]
    classes = ['shelf','wall','box','pallet','barrier','cart','sign','person','forklift']
    assert len(names) in (8,9) and names == classes[:len(names)]
    rows = []
    for line in (args.evidence/'frames.jsonl').read_text().splitlines():
        frame = json.loads(line)
        name = frame['raw']['rgb']
        assert Path(name).name == name
        path = args.evidence/name
        result = model.predict(str(path), conf=.25, iou=.5, imgsz=640, device=0, verbose=False)[0]
        rows.append(dict(image=name, sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
                         predictions=[dict(class_id=int(b.cls.item()), confidence=float(b.conf.item()),
                                           bbox=[float(v) for v in b.xyxy[0].tolist()]) for b in result.boxes]))
    report = dict(weights_sha256=hashlib.sha256(args.weights.read_bytes()).hexdigest(),
                  classes=names, confidence=.25, iou=.5, imgsz=640, images=rows,
                  scope='Model predictions for review selection; no ground truth or accuracy claim')
    with args.output.open('x') as stream:
        json.dump(report, stream)
    print(json.dumps(dict(frames=len(rows), weights_sha256=report['weights_sha256'])))


if __name__ == '__main__':
    main()
