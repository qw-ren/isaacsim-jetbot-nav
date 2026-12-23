#!/usr/bin/env python3
"""Read-only RGB-D surface-map experiment. Never publishes ROS or navigation."""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np
from semantic_mapping_io import PosedRGBD
from surface_object_map import SurfaceMap, depth_component


def build(dataset_path, output):
    dataset = PosedRGBD(dataset_path)
    if Path(output).exists(): raise FileExistsError(output)
    store = SurfaceMap(); rejected = []; assignments = []; images = {}
    for index in range(len(dataset)):
        frame = dataset.load(index); row = frame['metadata']; patches = []
        detections = row['observations'].get('diagnostics', {}).get('detections', [])
        for det in detections:
            if det['class_name'] not in ('box','pallet','barrier','sign') or det['confidence'] < .65:
                continue
            try:
                patch = depth_component(frame['rgb'], frame['depth'], frame['k'], frame['T_map_camera'], det)
                patches.append(patch)
            except ValueError as exc:
                rejected.append(dict(frame=index, detection_id=det.get('detection_id'), reason=str(exc)))
        events = store.update(patches, row['stamp'])
        assignments.append(dict(frame=index, stamp=row['stamp'], events=events))
        images[row['stamp']] = dict(frame=index, rgb=row['rgb'])
    metadata = store.save(output, dict(source_dataset=str(Path(dataset_path).resolve()),
        uses_robot_truth=False, uses_usd_object_labels=False,
        pose_source=dataset.metadata['pose_source'], model='native per-frame detector identity retained in dataset'))
    restored = SurfaceMap.load(output)
    assert set(restored.objects) == set(store.objects)
    summaries = []; pairs = []
    for key, obj in sorted(store.objects.items()):
        views = obj['views']; best = None
        for i, a in enumerate(views):
            for b in views[i+1:]:
                gap = b['stamp']-a['stamp']
                fa, fb = np.array(a['camera_forward']), np.array(b['camera_forward'])
                angle = float(np.degrees(np.arccos(np.clip(fa@fb/(np.linalg.norm(fa)*np.linalg.norm(fb)), -1, 1))))
                # Rank evidence, not a claimed acceptance threshold.
                rank = gap + angle/10
                if best is None or rank > best[0]:best = rank, a, b, angle
        unique_tracks = sorted({v['image_track_id'] for v in views if v['image_track_id'] is not None})
        row = dict(object_id=key, class_name=obj['class_name'], observations=len(views),
            first_stamp=views[0]['stamp'], last_stamp=views[-1]['stamp'], image_track_ids=unique_tracks,
            widest_evidence_pair_angle_deg=best[3] if best else 0,
            persistence_roundtrip=True, validated_physical_identity=False)
        if best:
            row['evidence_pair_gap_sim_s'] = best[2]['stamp']-best[1]['stamp']
            pairs.append((row, best[1], best[2]))
        summaries.append(row)
    out = Path(output)
    (out/'FRAMES.jsonl').write_text(''.join(json.dumps(row)+'\n' for row in assignments))
    (out/'REJECTIONS.json').write_text(json.dumps(rejected, indent=2))
    result = dict(frames=len(dataset),objects=len(store.objects),objects_with_three_views=sum(len(o['views'])>=3 for o in store.objects.values()),
        rejected_components=len(rejected), hypotheses=summaries, navigation_input=False, validated_physical_identity=False,
        instance_granularity='detected depth-supported region; may contain a stack or multiple cartons',
        ros_imported=False, published_topics=[], missing=['independent physical-instance labels', 'navigation consumer qualification'],
        note='Measured depth components + HSV + 3D surface overlap; not ConceptGraphs or an instance segmentation model')
    (out/'RESULT.json').write_text(json.dumps(result, indent=2))
    pairs.sort(key=lambda item:item[0].get('evidence_pair_gap_sim_s',0), reverse=True)
    tiles = []
    for row, a, b in pairs[:6]:
        tile = np.full((270,640,3),245,np.uint8)
        for col, view in enumerate((a,b)):
            entry = images[view['stamp']]
            image = cv2.imread(str(Path(dataset_path)/entry['rgb']))
            x1,y1,x2,y2 = np.rint(view['bbox']).astype(int)
            cv2.rectangle(image,(x1,y1),(x2,y2),(0,150,255),2)
            tile[30:270,col*320:(col+1)*320] = cv2.resize(image,(320,240))
            cv2.putText(tile,'%s t=%.2f track=%s'%(row['object_id'],view['stamp'],view['image_track_id']),
                        (col*320+4,18),cv2.FONT_HERSHEY_SIMPLEX,.4,(0,0,0),1)
        tiles.append(tile)
    if tiles:cv2.imwrite(str(out/'ASSOCIATION_REVIEW.png'),np.vstack(tiles))
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(9,7))
    for number,(key,obj) in enumerate(sorted(store.objects.items())):
        if len(obj['views'])<3:continue
        points=obj['points'];color=plt.cm.tab10(number%10)
        ax.scatter(points[:,0],points[:,1],s=3,color=color,alpha=.5)
        center=np.median(points,axis=0)
        ax.text(center[0],center[1],key.split(':')[-1]+' '+obj['class_name'],fontsize=8)
    route=np.array([dataset.load(i)['T_map_camera'][:3,3]for i in range(len(dataset))])
    ax.plot(route[:,0],route[:,1],color='black',linewidth=1,label='Estimated camera route')
    ax.set_aspect('equal');ax.set_xlabel('map X (m)');ax.set_ylabel('map Y (m)')
    ax.set_title('Experimental observed surface regions; physical instance identity unverified')
    ax.legend();fig.tight_layout();fig.savefig(out/'SURFACE_MAP.png',dpi=180);plt.close(fig)
    print(json.dumps({k:v for k,v in result.items() if k != 'hypotheses'}))
    return result


if __name__ == '__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--dataset',required=True,type=Path)
    parser.add_argument('--output',required=True,type=Path);args=parser.parse_args()
    build(args.dataset,args.output)
