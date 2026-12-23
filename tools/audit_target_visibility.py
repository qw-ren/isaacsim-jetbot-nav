#!/usr/bin/env python3
"""Read-only estimated-surface visibility diagnostics, never an identity oracle."""
import argparse
import json
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

from semantic_mapping_io import PosedRGBD, rigid_transform


def visibility(frame, point_map, depth_margin=.2):
    transform = rigid_transform(frame['T_map_camera'])
    point = np.asarray(point_map, dtype=float)
    if point.shape != (3,) or not np.isfinite(point).all():
        raise ValueError('Expected finite estimated map surface point')
    camera = transform[:3, :3].T @ (point-transform[:3, 3])
    result = dict(predicted_optical_z_m=float(camera[2]))
    if camera[2] <= 0:
        return dict(result, state='behind_camera', pixel=None)
    uv = frame['k'] @ camera; uv = uv[:2] / uv[2]
    result['pixel'] = uv.tolist()
    height, width = frame['depth'].shape
    if not (0 <= uv[0] < width and 0 <= uv[1] < height):
        return dict(result, state='outside_image')
    u, v = int(uv[0]), int(uv[1])
    sample = frame['depth'][max(0,v-2):min(height,v+3), max(0,u-2):min(width,u+3)]
    sample = sample[np.isfinite(sample) & (sample > 0)]
    if len(sample) < 3:
        return dict(result, state='insufficient_depth')
    measured = float(np.median(sample)); delta = measured-float(camera[2])
    result.update(measured_optical_z_m=measured, depth_residual_m=delta,
                  valid_neighbour_pixels=len(sample), diagnostic_depth_margin_m=depth_margin)
    if delta < -depth_margin:
        state = 'possible_foreground_occlusion'
    elif delta > depth_margin:
        state = 'depth_support_mismatch'
    else:
        state = 'surface_depth_consistent'
    return dict(result, state=state)


def audit(dataset, task, output):
    source = PosedRGBD(dataset)
    selected = json.loads(Path(task).read_text())['selected_object']
    candidates = []
    for row in source.frames:
        for det in row['observations'].get('diagnostics',{}).get('detections',[]):
            if (det['class_name'] == selected['class_name'] and det.get('point_frame') == 'map'
                    and det.get('position') is not None):
                distance = float(np.linalg.norm(np.asarray(det['position'][:2])-selected['position_xy']))
                if distance <= .45:
                    candidates.append((row['stamp'],distance,det['position']))
        if candidates:break
    if not candidates:raise ValueError('No recorded map-frame 3D surface supporting the selected XY hypothesis')
    stamp, _, point = min(candidates, key=lambda item:item[1])
    output = Path(output); output.mkdir(exist_ok=False)
    rows=[]
    for index in range(len(source)):
        frame=source.load(index); rows.append(dict(index=index,stamp=frame['metadata']['stamp'],
            pose_interpolated=frame['metadata']['pose_interpolated'], **visibility(frame,point)))
    counts={state:sum(row['state']==state for row in rows)for state in sorted({r['state']for r in rows})}
    result=dict(scope='estimated historical surface projection plus current measured depth; NOT physical identity/accuracy',
        dataset=str(dataset),task=str(task),estimated_target_surface_map=point,source_stamp=stamp,
        navigation_input=False,uses_robot_truth=False,
        limitations=['interpolated estimated poses can move projected pixels',
                     'a visible surface point is not a full object or its centre',
                     'depth agreement does not prove class or instance identity',
                     'outside image does not prove the entire object is invisible'],
        counts=counts,frames=rows)
    (output/'VISIBILITY.json').write_text(json.dumps(result,ensure_ascii=False,indent=2))
    indices=sorted(set(round(i)for i in np.linspace(0,len(rows)-1,min(12,len(rows)))))
    width,height=source.metadata['width'],source.metadata['height']
    sheet=Image.new('RGB',(3*width,((len(indices)+2)//3)*(height+40)),'white');draw=ImageDraw.Draw(sheet)
    for tile,index in enumerate(indices):
        frame=source.load(index);im=Image.fromarray(frame['rgb']);overlay=ImageDraw.Draw(im);row=rows[index]
        if row['pixel'] is not None:
            u,v=row['pixel']
            if 0<=u<width and 0<=v<height:
                overlay.line((u-5,v,u+5,v),fill='cyan',width=2);overlay.line((u,v-5,u,v+5),fill='cyan',width=2)
        x=(tile%3)*width;y=(tile//3)*(height+40);sheet.paste(im,(x,y))
        draw.text((x,y+height),'sim %.2f'%row['stamp'],fill='black')
        draw.text((x,y+height+15),row['state'],fill='black')
    sheet.save(output/'VISIBILITY.png')
    return result


if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--dataset',required=True,type=Path)
    parser.add_argument('--task',required=True,type=Path);parser.add_argument('--output',required=True,type=Path)
    args=parser.parse_args();print(json.dumps(audit(args.dataset,args.task,args.output)['counts']))
