"""Offline semantic mapping IO. No ROS, learned inference, or object association.

Coordinates are camera optical (+Z forward) and map, using column vectors.
Object archives are experimental hypotheses, never automatic Nav2 input.
"""
import hashlib
import json
from pathlib import Path

import numpy as np
from PIL import Image


def rigid_transform(value):
    t = np.asarray(value, dtype=float)
    if (t.shape != (4, 4) or not np.isfinite(t).all()
            or not np.allclose(t[3], [0, 0, 0, 1], atol=1e-7)
            or not np.allclose(t[:3, :3].T @ t[:3, :3], np.eye(3), atol=1e-5)
            or not np.isclose(np.linalg.det(t[:3, :3]), 1., atol=1e-5)):
        raise ValueError('Expected finite, proper rigid transform')
    return t


def transform_points(points, transform):
    p = np.asarray(points, dtype=float)
    if p.ndim != 2 or p.shape[1] != 3 or not np.isfinite(p).all():
        raise ValueError('Expected finite Nx3 points')
    t = rigid_transform(transform)
    return p @ t[:3, :3].T + t[:3, 3]


def checked_path(root, relative):
    if not isinstance(relative, str) or Path(relative).is_absolute():
        raise ValueError('Expected relative data path')
    path = (root / relative).resolve()
    if not path.is_relative_to(root.resolve()):
        raise ValueError('Data path escapes archive')
    return path


def intrinsics(value):
    k = np.asarray(value, dtype=float)
    if (k.shape != (3, 3) or not np.isfinite(k).all() or k[0, 0] <= 0 or k[1, 1] <= 0
            or not np.allclose(k[2], [0, 0, 1]) or k[0, 1] != 0 or k[1, 0] != 0):
        raise ValueError('Expected pinhole camera intrinsics without skew')
    return k


class PosedRGBD:
    def __init__(self, root):
        self.root = Path(root)
        self.metadata = json.loads((self.root / 'DATASET.json').read_text())
        d = self.metadata
        if (d.get('schema') != 'jetbot.posed_rgbd' or d.get('version') != 1
                or d.get('mapping_frame') != 'map' or d.get('relative_pose') is not False
                or d.get('uses_robot_truth') is not False or d.get('uses_usd_object_labels') is not False
                or d.get('pose_convention') != 'T_map_camera_optical, column vectors'):
            raise ValueError('Unsupported dataset provenance/frame convention')
        self.k = intrinsics(d['intrinsics'])
        self.frames = d['frames']
        # Hash the recorded export before loading image/pose arrays.
        hashes = {}
        for line in (self.root / 'files.sha256').read_text().splitlines():
            digest, name = line.split('  ', 1)
            if name in hashes:
                raise ValueError('Duplicate checksum entry')
            path = checked_path(self.root, name)
            if hashlib.sha256(path.read_bytes()).hexdigest() != digest:
                raise ValueError('Dataset checksum mismatch: ' + name)
            hashes[name] = digest
        if 'DATASET.json' not in hashes:
            raise ValueError('Dataset metadata must be checksummed')
        previous = -float('inf')
        for index, row in enumerate(self.frames):
            if row['index'] != index or not np.isfinite(row['stamp']) or row['stamp'] <= previous:
                raise ValueError('Invalid frame order/stamp')
            previous = row['stamp']
            for key in ('rgb', 'depth', 'pose'):
                checked_path(self.root, row[key])
                if row[key] not in hashes:
                    raise ValueError('Missing array/image checksum')

    def __len__(self):
        return len(self.frames)

    def load(self, index):
        row = self.frames[index]
        with Image.open(checked_path(self.root, row['rgb'])) as im:
            rgb = np.asarray(im.convert('RGB')).copy()
        depth = np.load(checked_path(self.root, row['depth']), allow_pickle=False)
        pose = rigid_transform(np.load(checked_path(self.root, row['pose']), allow_pickle=False))
        shape = (self.metadata['height'], self.metadata['width'])
        if rgb.shape != shape + (3,) or depth.shape != shape:
            raise ValueError('RGB-D/intrinsics shape mismatch')
        if (depth.dtype != np.float32 or not np.isfinite(depth).all() or (depth < 0).any()):
            raise ValueError('Expected finite float32 optical-Z meters, zero invalid')
        return dict(rgb=rgb, depth=depth, T_map_camera=pose, k=self.k.copy(), metadata=row)


def masked_surface_points(frame, mask, min_points=16, max_depth=10.):
    """Back-project an actual instance mask. Does not estimate a full object box."""
    depth = frame['depth']
    mask = np.asarray(mask)
    if mask.dtype != np.bool_ or mask.shape != depth.shape:
        raise ValueError('Mask must be boolean and aligned to the native RGB-D image')
    valid = mask & np.isfinite(depth) & (depth > 0) & (depth <= max_depth)
    v, u = np.nonzero(valid)
    if len(u) < min_points:
        raise ValueError('Insufficient measured surface support')
    k = intrinsics(frame['k'])
    z = depth[v, u]
    camera = np.column_stack(((u-k[0, 2])*z/k[0, 0], (v-k[1, 2])*z/k[1, 1], z))
    return transform_points(camera, frame['T_map_camera'])


def algorithm_pose_sequence(dataset, relative_to_first=True):
    """Return algorithm poses plus the origin needed to restore outputs to map."""
    if not len(dataset):
        raise ValueError('Cannot establish an origin from an empty sequence')
    absolute = np.stack([dataset.load(i)['T_map_camera'] for i in range(len(dataset))])
    origin = absolute[0].copy() if relative_to_first else np.eye(4)
    poses = np.linalg.inv(origin)[None, :, :] @ absolute
    return poses, origin


def save_object_archive(output, objects, T_map_algorithm, provenance):
    """Persist externally associated hypotheses; never infer identity from point proximity."""
    output = Path(output)
    transform = rigid_transform(T_map_algorithm)
    if (provenance.get('uses_robot_truth') is not False
            or provenance.get('uses_usd_object_labels') is not False
            or not provenance.get('algorithm') or not provenance.get('source_dataset')
            or not provenance.get('feature_model')):
        raise ValueError('Explicit estimated-data provenance required')
    # Validate in memory first; no half-written result for invalid objects.
    rows = []; arrays = {}; ids = set()
    for n, obj in enumerate(objects):
        identity = obj['object_id']
        if not isinstance(identity, str) or not identity or identity in ids:
            raise ValueError('Object IDs must be unique nonempty strings')
        ids.add(identity)
        points = transform_points(obj['surface_points'], transform)
        feature = np.asarray(obj['visual_feature'], dtype=np.float32)
        if (not len(points) or feature.ndim != 1 or not len(feature)
                or not np.isfinite(feature).all() or np.linalg.norm(feature) < 1e-8):
            raise ValueError('Measured points and a finite nonzero feature required')
        if not isinstance(obj.get('class_name'),str) or not obj['class_name']:
            raise ValueError('Class label required')
        norm = float(np.linalg.norm(feature.astype(np.float64)))
        if not np.isfinite(norm) or norm <= 0:
            raise ValueError('Invalid visual feature norm')
        stamps = obj['observation_stamps']
        if not stamps or not all(np.isfinite(s) and s > 0 for s in stamps):
            raise ValueError('Observation stamps required')
        arrays['points_%d' % n] = points
        arrays['feature_%d' % n] = feature / norm
        rows.append(dict(object_id=identity, class_name=obj['class_name'],
                         observation_stamps=list(stamps), array_index=n,
                         identity_scope='unvalidated_algorithm_hypothesis', geometry='observed_surface_cloud'))
    dimensions = {len(value) for key, value in arrays.items() if key.startswith('feature_')}
    if len(dimensions) > 1:
        raise ValueError('Mixed visual feature dimensions')
    output.mkdir(exist_ok=False)
    np.savez_compressed(output / 'objects.npz', **arrays)
    meta = dict(schema='jetbot.semantic_object_archive', version=1, frame_id='map',
                navigation_input=False, validated_physical_identity=False,
                T_map_algorithm=transform.tolist(), provenance=provenance, objects=rows,
                feature_dimension=next(iter(dimensions)) if dimensions else None,
                arrays_sha256=hashlib.sha256((output / 'objects.npz').read_bytes()).hexdigest())
    # Metadata is the completion marker, written only after arrays are complete.
    (output / 'MAP.json').write_text(json.dumps(meta, ensure_ascii=False, indent=2, allow_nan=False))
    return meta


def load_object_archive(root):
    root = Path(root)
    meta = json.loads((root / 'MAP.json').read_text())
    if (meta.get('schema') != 'jetbot.semantic_object_archive' or meta.get('version') != 1
            or meta.get('frame_id') != 'map' or meta.get('navigation_input') is not False
            or meta.get('validated_physical_identity') is not False):
        raise ValueError('Unsupported or promoted experimental archive')
    if hashlib.sha256((root / 'objects.npz').read_bytes()).hexdigest() != meta['arrays_sha256']:
        raise ValueError('Object array checksum mismatch')
    objects = []
    with np.load(root / 'objects.npz', allow_pickle=False) as data:
        for row in meta['objects']:
            index = row['array_index']
            objects.append(dict(row, surface_points=data['points_%d' % index].copy(),
                                visual_feature=data['feature_%d' % index].copy()))
    return meta, objects
