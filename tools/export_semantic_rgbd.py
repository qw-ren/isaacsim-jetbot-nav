#!/usr/bin/env python3
"""Export recorded estimated poses + optical RGB-D for offline semantic mapping.
No truth input; reject extrapolation; record interpolation explicitly.
"""
import argparse,bisect,hashlib,json,shutil
from pathlib import Path
import numpy as np
from PIL import Image


def rotation(q):
    q=np.asarray(q,dtype=float)
    if q.shape!=(4,) or not np.isfinite(q).all() or np.linalg.norm(q)<1e-8:raise ValueError('Invalid quaternion')
    x,y,z,w=q/np.linalg.norm(q)
    return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                     [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                     [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])


def interpolate(a,b,stamp,max_gap=.35):
    ta,tb=a['stamp'],b['stamp']
    if not ta<=stamp<=tb or tb<=ta or tb-ta>max_gap:raise ValueError('Unbracketed pose or excessive gap')
    u=(stamp-ta)/(tb-ta);qa=np.asarray(a['xyzw'],float);qb=np.asarray(b['xyzw'],float)
    qa/=np.linalg.norm(qa);qb/=np.linalg.norm(qb)
    dot=float(np.dot(qa,qb))
    if dot<0:qb=-qb;dot=-dot
    dot=np.clip(dot,-1.,1.)
    if dot>.9995:q=(1-u)*qa+u*qb
    else:
        theta=np.arccos(dot);q=(np.sin((1-u)*theta)*qa+np.sin(u*theta)*qb)/np.sin(theta)
    transform=np.eye(4);transform[:3,:3]=rotation(q)
    transform[:3,3]=(1-u)*np.asarray(a['xyz'])+u*np.asarray(b['xyz'])
    return transform


def export(case,frames,output):
    if output.exists():raise FileExistsError(output)
    contract=json.loads((case/'camera_contract.json').read_text())
    mount=contract['mounts']['jetbot/camera_optical'];optical=np.eye(4)
    optical[:3,:3]=mount['R'];optical[:3,3]=mount['T']
    if not np.allclose(optical[:3,:3].T@optical[:3,:3],np.eye(3),atol=1e-5):raise ValueError('Invalid optical rotation')
    poses={}
    probe=case/'localization_probe.jsonl'
    for line in probe.read_text().splitlines() if probe.exists() else []:
        p=json.loads(line)['transforms'].get('map->chassis')
        if p and np.isfinite([p['stamp'],*p['xyz'],*p['xyzw']]).all():poses[p['stamp']]=p
    stamps=sorted(poses)
    output.mkdir();(output/'rgb').mkdir();(output/'depth').mkdir();(output/'poses').mkdir()
    rows=[];rejected=[]
    for line in (frames/'frames.jsonl').read_text().splitlines():
        r=json.loads(line);stamp=r['packet']['stamp'];i=bisect.bisect_left(stamps,stamp)
        try:
            if abs(r['rgb_stamp']-stamp)>1e-6 or abs(r['depth_stamp']-stamp)>1e-6:raise ValueError('RGB-D stamp mismatch')
            diagnostics=r['packet'].get('diagnostics',{})
            if 'T_output_camera_optical' in diagnostics:
                if (diagnostics.get('pose_frame_id')!='map' or diagnostics.get('pose_stamp')!=stamp or
                        diagnostics.get('pose_source')!='acquisition_time_estimated_tf'):
                    raise ValueError('Unverified acquisition pose provenance')
                pose=np.asarray(diagnostics['T_output_camera_optical'],float)
                if (pose.shape!=(4,4) or not np.isfinite(pose).all() or
                        not np.allclose(pose[3],[0,0,0,1]) or
                        not np.allclose(pose[:3,:3].T@pose[:3,:3],np.eye(3),atol=1e-5) or
                        not np.isclose(np.linalg.det(pose[:3,:3]),1.,atol=1e-5)):
                    raise ValueError('Invalid rigid acquisition pose')
                bracket=[stamp,stamp];interpolated=False
            else:
                if i==0 or i==len(stamps):raise ValueError('No bracketing estimated TF; no extrapolation')
                a,b=poses[stamps[i-1]],poses[stamps[i]]
                pose=interpolate(a,b,stamp)@optical
                bracket=[a['stamp'],b['stamp']];interpolated=True
            depth=np.load(frames/(r['file']+'.npz'))['depth']
            if r['depth_encoding']=='16UC1':depth=depth.astype(np.float32)*.001
            elif r['depth_encoding']=='32FC1':depth=depth.astype(np.float32)
            else:raise ValueError('Unsupported depth encoding')
            with Image.open(frames/(r['file']+'.png')) as im:image_size=im.size
            if image_size!=(contract['width'],contract['height']) or depth.shape!=(contract['height'],contract['width']):raise ValueError('Shape/intrinsics mismatch')
            valid=np.isfinite(depth)&(depth>0)
            if not valid.any():raise ValueError('No valid depth')
            depth=np.where(valid,depth,0.).astype(np.float32)
            name='%06d'%len(rows);shutil.copyfile(frames/(r['file']+'.png'),output/'rgb'/(name+'.png'))
            np.save(output/'depth'/(name+'.npy'),depth);np.save(output/'poses'/(name+'.npy'),pose)
            rows.append(dict(index=len(rows),source_frame=r['file'],stamp=stamp,
                pose_bracket=bracket,pose_interpolated=interpolated,
                rgb='rgb/'+name+'.png',depth='depth/'+name+'.npy',pose='poses/'+name+'.npy',
                valid_depth_fraction=float(valid.mean()),observations=r['packet']))
        except ValueError as e:rejected.append(dict(source_frame=r['file'],stamp=stamp,reason=str(e)))
    metadata=dict(schema='jetbot.posed_rgbd',version=1,frames=rows,rejected=rejected,
        intrinsics=contract['k'],width=contract['width'],height=contract['height'],
        depth_units='meters; optical Z; zero means invalid',pose_convention='T_map_camera_optical, column vectors',
        pose_source='per-frame acquisition_time_estimated_tf if recorded; otherwise marked interpolation of estimated map->chassis; never truth',
        uses_robot_truth=False,uses_usd_object_labels=False,source_case=str(case),
        mapping_frame='map',relative_pose=False,
        conceptgraphs_ready=False,missing=['instance_masks','CLIP_object_features','isolated_runtime_dependencies'],
        note='Input export only, not ConceptGraphs output or a validated semantic map')
    (output/'DATASET.json').write_text(json.dumps(metadata,ensure_ascii=False,indent=2))
    (output/'files.sha256').write_text(''.join(hashlib.sha256(p.read_bytes()).hexdigest()+'  '+str(p.relative_to(output))+'\n'for p in sorted(output.rglob('*'))if p.is_file()))
    return metadata


def main():
    p=argparse.ArgumentParser();p.add_argument('--case',required=True,type=Path);p.add_argument('--frames',required=True,type=Path);p.add_argument('--output',required=True,type=Path);a=p.parse_args()
    d=export(a.case,a.frames,a.output);print(json.dumps(dict(exported=len(d['frames']),rejected=d['rejected'],conceptgraphs_ready=d['conceptgraphs_ready']),ensure_ascii=False))
if __name__=='__main__':main()
