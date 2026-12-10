"""Small fixed-map planner for the PR8 integration run. No random-object input."""
import heapq
import math
import numpy as np
from scipy.ndimage import distance_transform_edt


def plan(map_path, start, goal):
    with np.load(map_path, allow_pickle=False) as data:
        res = float(data['res'][0])
        origin = data['origin'].copy()
        free = data['interior'] & ~data['fixed_occ']
    # Cell-centre raster clearance plus half-cell diagonal.
    free &= distance_transform_edt(free) * res > .40 + res / math.sqrt(2)
    def cell(xy):
        x, y = np.floor((np.asarray(xy) - origin) / res).astype(int)
        if not (0 <= y < free.shape[0] and 0 <= x < free.shape[1] and free[y, x]):
            raise ValueError('Start/goal outside fixed-map free space: ' + str(xy))
        return int(y), int(x)
    source, target = cell(start), cell(goal)
    todo = [(0., 0., source)]
    costs, parents = {source: 0.}, {}
    while todo:
        _, cost, cur = heapq.heappop(todo)
        if cost > costs[cur]:
            continue
        if cur == target:
            cells = [cur]
            while cur != source:
                cur = parents[cur]
                cells.append(cur)
            pts = origin + (np.asarray(cells[::-1])[:, ::-1] + .5) * res
            pts[0], pts[-1] = start, goal
            return pts
        y, x = cur
        for dy, dx in ((0, 1), (0, -1), (1, 0), (-1, 0), (1, 1), (1, -1), (-1, 1), (-1, -1)):
            ny, nx = y+dy, x+dx
            if not (0 <= ny < free.shape[0] and 0 <= nx < free.shape[1] and free[ny, nx]):
                continue
            if dx and dy and not (free[y, nx] and free[ny, x]):
                continue
            nxt = (ny, nx)
            new = cost + math.hypot(dx, dy)
            if new < costs.get(nxt, math.inf):
                costs[nxt], parents[nxt] = new, cur
                heapq.heappush(todo, (new+math.dist(nxt, target), new, nxt))
    raise ValueError('No fixed-map route to goal')


def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


def calibrated_pose(message, anchor, spawn):
    p, q = message.pose.pose.position, message.pose.pose.orientation
    angle = spawn[2] - anchor[2]
    dx, dy = p.x-anchor[0], p.y-anchor[1]
    return np.array((spawn[0]+math.cos(angle)*dx-math.sin(angle)*dy,
                     spawn[1]+math.sin(angle)*dx+math.cos(angle)*dy,
                     yaw(q)+angle))
