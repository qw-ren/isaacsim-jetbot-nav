"""Ideal scans with explicit callback error propagation across the PhysX boundary."""
import math
import numpy as np


def read_hit(hit):
    # raycast_all reports RaycastHit objects; raycast_closest may return a dict.
    if isinstance(hit, dict):
        body = hit.get('rigid_body', hit.get('rigidBody', ''))
        collision = hit.get('collision', '')
        distance = hit['distance']
    else:
        body = getattr(hit, 'rigid_body', '')
        collision = getattr(hit, 'collision', '')
        distance = hit.distance
    paths = tuple(str(p) for p in (body, collision) if p)
    if not paths or not all(p.startswith('/') for p in paths):
        raise ValueError('Unsupported ray hit paths: '+repr(paths))
    distance = float(distance)
    if not math.isfinite(distance) or distance < 0:
        raise ValueError('Invalid ray hit distance: '+repr(distance))
    return paths, distance


def ideal_scan(query, vector3, pose, *, ray_count=1440):
    ranges = np.full(ray_count, 5., dtype=np.float32)
    for i in range(ray_count):
        angle = -math.pi+i*2*math.pi/ray_count+pose[2]
        direction = vector3(math.cos(angle), math.sin(angle), 0.)
        errors = []
        def callback(hit):
            try:
                paths, distance = read_hit(hit)
                if not any(p == '/World/jetbot' or p.startswith('/World/jetbot/') for p in paths):
                    ranges[i] = min(ranges[i], distance)
                return True
            except Exception as exc:
                # PhysX can swallow exceptions thrown out of a Python callback.
                # Capture here and raise after returning to the Python caller.
                errors.append(type(exc).__name__+': '+str(exc))
                return False
        for z in (.10, .30):
            query.raycast_all(vector3(float(pose[0]), float(pose[1]), z), direction, 5., callback)
            if errors:
                raise RuntimeError('Ideal laser read failed; control must stop: '+errors[0])
    return ranges
