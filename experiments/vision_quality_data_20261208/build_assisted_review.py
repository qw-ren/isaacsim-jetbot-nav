"""Prepare model suggestions and a small, auditable human review queue."""
import argparse
import hashlib
import json
from pathlib import Path
import random
import shutil

CLASSES = ['shelf','wall','box','pallet','barrier','cart','sign','person','forklift']


def iou(a, b):
    intersection = max(0,min(a[2],b[2])-max(a[0],b[0]))*max(0,min(a[3],b[3])-max(a[1],b[1]))
    union = (a[2]-a[0])*(a[3]-a[1])+(b[2]-b[0])*(b[3]-b[1])-intersection
    return intersection/union if union else 0.


def disagreement(a, b):
    available = set(range(len(b)))
    matches = 0
    for p in sorted(a, key=lambda x: -x['confidence']):
        score, idx = max(((iou(p['bbox'],b[j]['bbox']),j) for j in available
                          if p['class_id']==b[j]['class_id']),default=(0,-1))
        if score >= .5:
            available.remove(idx)
            matches += 1
    return 1-2*matches/max(1,len(a)+len(b)) if a or b else 0.


def select(rows, seed=20261211):
    rng = random.Random(seed)
    chosen = {i:'随机抽查' for i in rng.sample(range(len(rows)),min(8,len(rows)))}
    def add(candidates, count, reason):
        added = 0
        for idx in candidates:
            if idx in chosen or any(abs(rows[idx]['stamp']-rows[j]['stamp'])<4 for j in chosen):
                continue
            chosen[idx] = reason
            added += 1
            if added == count:
                break
    add([i for i,r in enumerate(rows) if r['forklift_any_model']],4,'叉车画面')
    add(sorted(range(len(rows)),key=lambda i:-rows[i]['disagreement']),20-len(chosen),'模型分歧抽查')
    for i in sorted(range(len(rows)),key=lambda i:-rows[i]['disagreement']):
        if len(chosen)>=min(20,len(rows)):
            break
        if i not in chosen:
            chosen[i]='补充抽查'
    return chosen


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--trial',type=Path,required=True)
    args = ap.parse_args()
    trial=args.trial
    evidence=trial/'case01/route_evidence'
    reference=json.loads((trial/'reference_predictions.json').read_text())
    assert reference['classes']==CLASSES
    ref={r['image']:r for r in reference['images']}
    frames={r['raw']['rgb']:r for r in map(json.loads,(evidence/'frames.jsonl').read_text().splitlines())}
    manifest=list(map(json.loads,(trial/'human_review/manifest.jsonl').read_text().splitlines()))
    rows=[]
    for r in manifest:
        name=Path(r['image']).name
        assert hashlib.sha256((evidence/name).read_bytes()).hexdigest()==r['sha256']==ref[name]['sha256']
        frame=frames[name]
        primary=frame['detections']['detections']
        sha=frame['planar']['model']['weights_sha256']
        boxes=[]
        for p in primary:
            cls=p['class_id']
            assert CLASSES[cls]==p['class_name']
            x1,y1,x2,y2=p['bbox']
            bbox=[max(0,min(320,x1)),max(0,min(240,y1)),max(0,min(320,x2)),max(0,min(240,y2))]
            if bbox[2]<=bbox[0] or bbox[3]<=bbox[1]:
                continue
            boxes.append(dict(class_id=cls,bbox=bbox,ignore=False,occluded=False,truncated=False,
                              provenance='model_suggestion', model_sha256=sha,confidence=p['confidence'],
                              original_prediction=dict(class_id=cls,bbox=list(p['bbox']),confidence=p['confidence'])))
        rows.append(dict(r,boxes=boxes,status='unreviewed',reviewer='',reviewed_at=None,
                         disagreement=disagreement(primary,ref[name]['predictions']),
                         forklift_any_model=any(p['class_id']==8 for p in primary+ref[name]['predictions'])))
    chosen=select(rows)
    for i,r in enumerate(rows):
        r['review_reason']=chosen.get(i,'非本轮必查；保留自动建议')
        r['selected_for_review']=i in chosen
    output=trial/'assisted_review'
    output.mkdir(exist_ok=False)
    (output/'raw').mkdir()
    for r in rows:
        shutil.copy2(evidence/Path(r['image']).name,output/r['image'])
    shutil.copy2(trial/'human_review/manifest.jsonl',output/'manifest.jsonl')
    data=dict(schema='atongmu.human_annotations.v1',classes=CLASSES,images=rows)
    (output/'annotations_suggested.json').write_text(json.dumps(data,ensure_ascii=False,indent=2),encoding='utf8')
    template=Path(__file__).with_name('assisted_review_template.html').read_text(encoding='utf8')
    (output/'review.html').write_text(template.replace('__DATA__',json.dumps(data,ensure_ascii=False).replace('<','\\u003c')),encoding='utf8')
    report=dict(total=len(rows),selected=len(chosen),seed=20261211,
                selection=[dict(image=rows[i]['image'],reason=reason,disagreement=rows[i]['disagreement']) for i,reason in sorted(chosen.items())],
                model_sha256=sorted({b['model_sha256'] for r in rows for b in r['boxes']}),
                reference_sha256=reference['weights_sha256'],human_reviewed=0,training_ready=False,
                note='Targeted diagnostic review plus 8 random frames; not a full-route unbiased accuracy estimate. Model agreement does not establish truth.')
    (output/'selection_audit.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf8')
    print(json.dumps(dict(total=len(rows),selected=len(chosen),suggested_boxes=sum(len(r['boxes']) for r in rows)),ensure_ascii=False))


if __name__=='__main__':
    main()
