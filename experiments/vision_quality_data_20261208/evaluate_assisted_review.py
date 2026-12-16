"""Evaluate frozen predictions against confirmed labels, keeping sampling strata separate."""
import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path

from build_assisted_review import CLASSES, iou


def score(predictions, truths):
    scores = {name:dict(tp=0,fp=0,fn=0,support=0) for name in CLASSES}
    for cls,name in enumerate(CLASSES):
        gt=[b for b in truths if b['class_id']==cls]
        available=set(range(len(gt)))
        s=scores[name];s['support']=len(gt)
        for p in sorted((p for p in predictions if p['class_id']==cls and p['confidence']>=.25),key=lambda p:-p['confidence']):
            best,idx=max(((iou(p['bbox'],gt[j]['bbox']),j) for j in available),default=(0,-1))
            if best>=.5:
                available.remove(idx);s['tp']+=1
            else:
                s['fp']+=1
        s['fn']=len(available)
    return scores


def aggregate(rows):
    out={name:dict(tp=0,fp=0,fn=0,support=0) for name in CLASSES}
    for row in rows:
        for name,s in row.items():
            for k in s: out[name][k]+=s[k]
    for s in out.values():
        s['precision']=s['tp']/(s['tp']+s['fp']) if s['tp']+s['fp'] else None
        s['recall']=s['tp']/s['support'] if s['support'] else None
    return out


def main():
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--trial',type=Path,required=True)
    ap.add_argument('--review-dir',default='reviewed_20261211')
    args=ap.parse_args();p=args.trial
    annotation=p/args.review_dir/'source_annotations.json'
    data=json.loads(annotation.read_text(encoding='utf8'))
    selection={r['image']:r['reason'] for r in json.loads((p/'assisted_review/selection_audit.json').read_text(encoding='utf8'))['selection']}
    reviewed={r['image']:r for r in data['images'] if r['status']=='human_reviewed'}
    assert set(reviewed)==set(selection), 'Selected review set must be fully confirmed; audit any additional frames separately'
    assert not any(b['ignore'] for r in reviewed.values() for b in r['boxes']), 'Ignore regions require separate evaluation'
    assert data['classes']==CLASSES
    frame_rows=list(map(json.loads,(p/'case01/route_evidence/frames.jsonl').read_text().splitlines()))
    shas={f['planar']['model']['weights_sha256'] for f in frame_rows};assert len(shas)==1
    primary={f['raw']['rgb']:f['detections']['detections'] for f in frame_rows}
    models=dict(synth9=dict(sha=next(iter(shas)),predictions=primary,classes=CLASSES))
    for name,file in [('human9','reference_predictions.json'),('legacy8','legacy_predictions.json')]:
        d=json.loads((p/file).read_text());assert d['classes']==CLASSES[:len(d['classes'])]
        assert d['confidence']==.25 and d['iou']==.5 and d['imgsz']==640
        for r in reviewed.values():
            source=next(x for x in d['images'] if x['image']==Path(r['image']).name)
            assert source['sha256']==r['sha256']
        models[name]=dict(sha=d['weights_sha256'],predictions={r['image']:r['predictions'] for r in d['images']},classes=d['classes'])
    strata={'random8':[r for r in reviewed if selection[r]=='随机抽查'],
            'forklift4':[r for r in reviewed if selection[r]=='叉车画面'],
            'disagreement8':[r for r in reviewed if selection[r]=='模型分歧抽查']}
    assert sorted(map(len,strata.values()))==[4,8,8]
    report=dict(annotations_sha256=hashlib.sha256(annotation.read_bytes()).hexdigest(),
                confirmed_frames=len(reviewed),confidence=.25,match_iou=.5,models={},
                limitations=['20 reviewed frames only; report strata separately, not full-route accuracy',
                             'Labels were assisted by synth9 suggestions and may have anchoring bias',
                             'legacy8 cannot predict forklift; its forklift recall is a capability gap',
                             'No pallet/cart/person truth in these frames; absent-class recall is undefined',
                             'Not mAP, not a final independent test; do not train on these validation frames'])
    for name,model in models.items():
        perframe={}
        for image,row in reviewed.items():
            raw=p/'assisted_review'/image
            assert hashlib.sha256(raw.read_bytes()).hexdigest()==row['sha256']
            perframe[image]=score(model['predictions'][Path(image).name],row['boxes'])
        report['models'][name]=dict(weights_sha256=model['sha'],classes=model['classes'],
            strata={k:dict(frames=len(images),per_class=aggregate([perframe[i] for i in images])) for k,images in strata.items()},
            per_frame=perframe)
    original={r['image']:r for r in json.loads((p/'assisted_review/annotations_suggested.json').read_text(encoding='utf8'))['images']}
    signature=lambda b:(b['class_id'],tuple(b['bbox']),b['ignore'])
    unchanged=before=after=0
    for image,row in reviewed.items():
        a=Counter(map(signature,original[image]['boxes']));b=Counter(map(signature,row['boxes']))
        unchanged+=sum((a&b).values());before+=sum(a.values());after+=sum(b.values())
    report['label_changes']=dict(suggested_boxes=before,confirmed_boxes=after,exact_unchanged_boxes=unchanged,
                                removed_or_changed=before-unchanged,added_or_changed=after-unchanged)
    out=p/args.review_dir/'comparison.json'
    out.write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf8')
    print(json.dumps(dict(confirmed_frames=len(reviewed),label_changes=report['label_changes']),ensure_ascii=False))
    for group in strata:
        for model,r in report['models'].items():
            print(group,model,{k:(s['tp'],s['fp'],s['fn']) for k,s in r['strata'][group]['per_class'].items() if s['support'] or s['fp']})


if __name__=='__main__': main()
