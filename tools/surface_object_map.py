"""Experimental static-object association from estimated RGB-D surface patches.

This uses an OpenCV connected depth component, not an instance segmentation
model. It never trusts image track IDs, invents object centers, or publishes
navigation commands. Geometry AND appearance must agree; ambiguous matches wait.
"""
import hashlib
import json
from pathlib import Path

import cv2
import numpy as np
from scipy.spatial import cKDTree
from semantic_mapping_io import rigid_transform, transform_points, intrinsics


def downsample(points, voxel=.03, limit=4000):
    points = np.asarray(points, dtype=np.float64)
    if points.ndim != 2 or points.shape[1] != 3 or not len(points) or not np.isfinite(points).all():
        raise ValueError('Finite observed Nx3 points required')
    _, indices = np.unique(np.floor(points / voxel).astype(np.int64), axis=0, return_index=True)
    result = points[np.sort(indices)]
    if len(result) > limit:
        result = result[np.linspace(0, len(result)-1, limit, dtype=int)]
    return result


def depth_component(rgb, depth, k, transform, detection):
    """Measured foreground component inside a detection; NOT a learned mask."""
    rgb, depth = np.asarray(rgb), np.asarray(depth)
    k, transform = intrinsics(k), rigid_transform(transform)
    if rgb.shape != depth.shape + (3,) or rgb.dtype != np.uint8:
        raise ValueError('Aligned RGB uint8 and optical-Z depth required')
    h, w = depth.shape
    bbox = np.asarray(detection['bbox'], float)
    if bbox.shape != (4,) or not np.isfinite(bbox).all() or bbox[2] <= bbox[0] or bbox[3] <= bbox[1]:
        raise ValueError('Invalid image bounding box')
    x1, y1 = np.maximum(np.floor(bbox[:2]).astype(int), 0)
    x2, y2 = np.minimum(np.ceil(bbox[2:]).astype(int), [w, h])
    if x2-x1 < 4 or y2-y1 < 4:
        raise ValueError('Insufficient image support')
    patch = depth[y1:y2, x1:x2]
    valid = np.isfinite(patch) & (patch >= .05) & (patch <= 10.)
    if valid.sum() < 16:
        raise ValueError('Insufficient valid measured depth')
    # The detector supplies category support; depth removes distant background.
    # Retain this weak-support provenance instead of calling it an instance mask.
    seed_depth = float(np.percentile(patch[valid], 20))
    supported = valid & (np.abs(patch-seed_depth) <= .12 + .025*seed_depth)
    count, labels, stats, centers = cv2.connectedComponentsWithStats(supported.astype(np.uint8), 8)
    if count <= 1:
        raise ValueError('No connected depth support')
    selected = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
    v, u = np.nonzero(labels == selected)
    if len(u) < 16:
        raise ValueError('Insufficient connected depth support')
    v, u = v+y1, u+x1
    z = depth[v, u]
    points = np.column_stack(((u-k[0, 2])*z/k[0, 0], (v-k[1, 2])*z/k[1, 1], z))
    colors = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)[v, u]
    # Hue/saturation histogram is only supporting evidence, not a unique identity.
    feature, _, _ = np.histogram2d(colors[:, 0], colors[:, 1], bins=(12, 4), range=((0, 180), (0, 256)))
    feature = feature.ravel().astype(float)
    feature /= np.linalg.norm(feature)
    return dict(points=downsample(transform_points(points, transform)), feature=feature,
                pixels=int(len(u)), geometry='observed_depth_component', instance_mask=False,
                camera_xyz=transform[:3, 3].tolist(), camera_forward=transform[:3, 2].tolist(),
                bbox=bbox.tolist(), class_name=detection['class_name'], confidence=float(detection['confidence']),
                track_id=detection.get('track_id'))


class SurfaceMap:
    def __init__(self):
        self.objects = {}
        self.next_id = 1
        self.last_stamp = None
        self.events = []

    def update(self, patches, stamp):
        if not np.isfinite(stamp) or stamp <= 0 or (self.last_stamp is not None and stamp <= self.last_stamp):
            raise ValueError('Strictly increasing acquisition time required')
        # Validate before changing the map. Track IDs are deliberately not gates.
        for patch in patches:
            downsample(patch['points'])
            f = np.asarray(patch['feature'], float)
            if f.ndim != 1 or not len(f) or not np.isfinite(f).all() or np.linalg.norm(f) < 1e-8:
                raise ValueError('Finite nonzero appearance descriptor required')
            if patch['class_name'] not in ('box', 'pallet', 'barrier', 'sign'):
                raise ValueError('Only declared compact static classes are supported')
            if not np.isfinite(patch['confidence']) or not .65 <= patch['confidence'] <= 1:
                raise ValueError('Insufficient detection confidence')
            if any(np.asarray(patch[n]).shape != (3,) or not np.isfinite(patch[n]).all()
                   for n in ('camera_xyz', 'camera_forward')):
                raise ValueError('Finite estimated camera pose required')
        self.last_stamp = float(stamp)
        used = set(); events = []
        for patch in patches:
            points = downsample(patch['points']); feature = np.asarray(patch['feature'], float)
            feature = feature / np.linalg.norm(feature)
            candidates = []
            for key, obj in self.objects.items():
                if key in used or obj['class_name'] != patch['class_name']:
                    continue
                if feature.shape != obj['feature'].shape:
                    raise ValueError('Mixed appearance descriptor dimensions')
                appearance = float(feature @ obj['feature'])
                # Compare measured 3D surfaces, not the old single XY anchor.
                distance = cKDTree(obj['points']).query(points)[0]
                overlap = float(np.mean(distance <= .15))
                if appearance >= .75 and overlap >= .2:
                    candidates.append((.7*overlap+.3*appearance, key, overlap, appearance))
            candidates.sort(reverse=True)
            event = dict(stamp=stamp, bbox=patch.get('bbox'), class_name=patch['class_name'],
                         image_track_id=patch.get('track_id'), candidates=[dict(score=s, object_id=k,
                         overlap=o, appearance=a) for s,k,o,a in candidates])
            if len(candidates)>1 and candidates[0][0]-candidates[1][0] < .08:
                event['decision'] = 'ambiguous_deferred'; events.append(event); continue
            if candidates:
                key = candidates[0][1]; obj = self.objects[key]
                event['decision'] = 'geometry_and_appearance_match'
                obj['points'] = downsample(np.vstack((obj['points'], points)))
                obj['feature'] += feature; obj['feature'] /= np.linalg.norm(obj['feature'])
            else:
                key = 'surface-map:%04d' % self.next_id; self.next_id += 1
                obj = dict(class_name=patch['class_name'], points=points, feature=feature.copy(), views=[])
                self.objects[key] = obj; event['decision'] = 'new_surface_hypothesis'
            obj['views'].append(dict(stamp=float(stamp), camera_xyz=patch['camera_xyz'],
                camera_forward=patch['camera_forward'], image_track_id=patch.get('track_id'),
                bbox=patch.get('bbox'), confidence=patch['confidence'],
                session_id=getattr(self,'session_id','legacy')))
            event['object_id'] = key; used.add(key); events.append(event)
        self.events.extend(events)
        return events

    def navigation_rows(self, now, min_hits=3, max_age=45., persistent=False):
        """Navigable category regions; no claim of unique physical-box identity.

        Freeze a measured point and its observing camera at confirmation. Retain
        actual last observation time: publication never refreshes stale evidence.
        """
        rows=[]
        for key,obj in self.objects.items():
            views=obj['views']
            if len(views)<min_hits or (not persistent and not 0<=now-views[-1]['stamp']<=max_age):continue
            if 'navigation_anchor' not in obj:
                # Choose an actual surface sample, not an invented box centre.
                median=np.median(obj['points'],axis=0)
                point=obj['points'][np.argmin(np.linalg.norm(obj['points']-median,axis=1))]
                obj['navigation_anchor']=point.tolist()
                obj['navigation_observer']=list(views[-1]['camera_xyz'])
            rows.append(dict(object_id='vision-map:region:'+key,class_name=obj['class_name'],
                source='vision',geometry='measured_point',position_reference='visible_surface',
                identity_scope='semantic_region',position_xy=obj['navigation_anchor'][:2],
                observed_from_xy=obj['navigation_observer'][:2],
                confidence=min(v['confidence'] for v in views[-min_hits:]),
                position_uncertainty_m=.25,last_seen=views[-1]['stamp'],
                observation_count=len(views),map_state='confirmed',
                persistence='stored_region' if persistent else 'live_observation',
                observation_session=views[-1].get('session_id','legacy')))
        return rows

    @classmethod
    def load_bound(cls, output, map_binding, session_id):
        """Explicit new clock epoch; old observations keep their original stamps."""
        meta=json.loads((Path(output)/'MAP.json').read_text())
        if not map_binding or meta['provenance'].get('map_binding')!=map_binding:
            raise ValueError('Stored region map coordinate binding mismatch')
        result=cls.load(output)
        result.last_stamp=None
        result.session_id=session_id
        return result

    def save(self, output, provenance):
        if (provenance.get('uses_robot_truth') is not False or
                provenance.get('uses_usd_object_labels') is not False or not provenance.get('source_dataset')):
            raise ValueError('Explicit estimated-data provenance required')
        output = Path(output); output.mkdir(exist_ok=False)
        rows, arrays = [], {}
        for i, (key, obj) in enumerate(sorted(self.objects.items())):
            arrays['points_%d' % i] = obj['points']; arrays['feature_%d' % i] = obj['feature']
            rows.append(dict(object_id=key, class_name=obj['class_name'], views=obj['views'], array_index=i,
                navigation_anchor=obj.get('navigation_anchor'), navigation_observer=obj.get('navigation_observer'),
                observation_count=len(obj['views']), geometry='observed_depth_component', instance_mask=False,
                observed_surface_anchor=np.median(obj['points'], axis=0).tolist()))
        np.savez_compressed(output/'arrays.npz', **arrays)
        metadata = dict(schema='jetbot.experimental_surface_object_map', version=1, frame_id='map',
            navigation_input=False, validated_physical_identity=False, provenance=provenance,
            appearance='HSV histogram supporting evidence, not unique instance embedding',
            association='same category AND measured 3D overlap AND appearance; ambiguous deferred',
            next_id=self.next_id, last_stamp=self.last_stamp, objects=rows,
            arrays_sha256=hashlib.sha256((output/'arrays.npz').read_bytes()).hexdigest())
        (output/'MAP.json').write_text(json.dumps(metadata, ensure_ascii=False, indent=2, allow_nan=False))
        (output/'ASSOCIATIONS.jsonl').write_text(''.join(json.dumps(e, allow_nan=False)+'\n' for e in self.events))
        return metadata

    @classmethod
    def load(cls, output):
        output = Path(output); m = json.loads((output/'MAP.json').read_text())
        if (m.get('schema') != 'jetbot.experimental_surface_object_map' or m.get('version') != 1 or
                m.get('frame_id') != 'map' or m.get('navigation_input') is not False or
                m.get('validated_physical_identity') is not False):
            raise ValueError('Unsupported experimental map')
        if hashlib.sha256((output/'arrays.npz').read_bytes()).hexdigest() != m['arrays_sha256']:
            raise ValueError('Map arrays checksum mismatch')
        if m['provenance'].get('uses_robot_truth') is not False or m['provenance'].get('uses_usd_object_labels') is not False:
            raise ValueError('Estimated-data map required')
        result = cls(); result.next_id = m['next_id']; result.last_stamp = m['last_stamp']
        with np.load(output/'arrays.npz', allow_pickle=False) as arrays:
            for row in m['objects']:
                key = row['object_id']; i = row['array_index']
                if key in result.objects: raise ValueError('Duplicate object ID')
                result.objects[key] = dict(class_name=row['class_name'], points=arrays['points_%d' % i].copy(),
                    feature=arrays['feature_%d' % i].copy(), views=row['views'])
                if row.get('navigation_anchor') is not None:
                    result.objects[key].update(navigation_anchor=row['navigation_anchor'], navigation_observer=row['navigation_observer'])
        return result
