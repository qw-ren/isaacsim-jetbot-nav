"""Dependency-free observation and bounded smoke action, NOT a trained PPO policy."""
import math


def validate_freshness(sim, wall, records):
    """records: (name, receipt_wall, source_sim_stamp, maximum_wall_age, maximum_sim_age)."""
    for name, received, stamp, wall_age, sim_age in records:
        if (not all(math.isfinite(x) for x in (sim, wall, received, stamp))
                or not 0 <= wall-received <= wall_age
                or not -.025 <= sim-stamp <= sim_age):
            raise ValueError(name + ' missing/stale or clock invalid')


def limits_from_case(case):
    if case.get('simulation_only') is not True:
        raise ValueError('Simulation-only CASE required')
    ext = case['navigation']['extensions']
    if ext.get('command_mux') is not True or ext.get('control_source') != 'ppo':
        raise ValueError('Require command_mux=true and control_source=ppo')
    limits = case['motion_limits']
    for key in ('max_linear_m_s', 'max_angular_rad_s', 'wheel_radius_m',
                'wheel_base_m', 'max_wheel_rad_s', 'scan_clearance_m'):
        value = limits[key]
        if isinstance(value, bool) or not math.isfinite(value) or value <= 0:
            raise ValueError('Invalid motion limit: ' + key)
    return limits


def physical_action(action, limits):
    """PPO actions [-1,1]^2 -> forward m/s and rad/s, respecting wheel coupling.

    Zero normalized forward action means half speed. A stop is [-1, 0],
    or an explicit physical [0, 0] on a fault/shutdown path.
    """
    if len(action) != 2 or not all(math.isfinite(x) for x in action):
        raise ValueError('Policy action must have two finite components')
    forward, turn = [max(-1., min(1., float(x))) for x in action]
    wheel_speed = limits['max_wheel_rad_s'] * limits['wheel_radius_m']
    angular_cap = min(limits['max_angular_rad_s'], 2*wheel_speed/limits['wheel_base_m'])
    w = turn * angular_cap
    v_cap = min(limits['max_linear_m_s'], max(0., wheel_speed-abs(w)*limits['wheel_base_m']/2))
    return [(forward+1)*.5*v_cap, w]


def sectors(ranges, angle_min, increment, range_min, range_max, count=72):
    """Full circle minima + coverage mask. Any unknown ray marks its sector unknown."""
    if (not ranges or not all(math.isfinite(x) for x in
            (angle_min, increment, range_min, range_max)) or increment == 0
            or not 0 < range_min < range_max or count < 4):
        raise ValueError('Invalid scan geometry')
    values, seen, unknown = [range_max] * count, [0] * count, [False] * count
    for i, distance in enumerate(ranges):
        angle = (angle_min + i * increment + math.pi) % (2 * math.pi)
        index = min(count - 1, int(angle / (2 * math.pi) * count))
        seen[index] += 1
        if math.isfinite(distance) and range_min <= distance <= range_max:
            values[index] = min(values[index], distance)
        else:
            unknown[index] = True
    mask = [int(bool(seen[i]) and not unknown[i]) for i in range(count)]
    return [values[i] / range_max if mask[i] else 0.0 for i in range(count)], mask


def local_target(points, transform, lookahead=0.7):
    """Map path -> chassis using TF translation/quaternion at odometry time."""
    if not points or not all(math.isfinite(x) for p in points for x in p):
        raise ValueError('Empty/nonfinite path')
    tx, ty, qx, qy, qz, qw = transform
    if not all(math.isfinite(x) for x in transform):
        raise ValueError('Nonfinite TF')
    norm = math.sqrt(qx*qx + qy*qy + qz*qz + qw*qw)
    if abs(norm - 1) > .01:
        raise ValueError('Invalid TF quaternion')
    qx, qy, qz, qw = [v / norm for v in (qx, qy, qz, qw)]
    local = [(tx + (1-2*(qy*qy+qz*qz))*x + 2*(qx*qy-qz*qw)*y,
              ty + 2*(qx*qy+qz*qw)*x + (1-2*(qx*qx+qz*qz))*y)
             for x, y in points]
    nearest = min(range(len(local)), key=lambda i: math.hypot(*local[i]))
    distance = 0.0
    for i in range(nearest + 1, len(local)):
        distance += math.dist(local[i-1], local[i])
        if distance >= lookahead:
            return local[i]
    return local[-1]


def observation(scan, velocity, target, limits):
    normalized, mask = sectors(**scan)
    if not all(math.isfinite(x) for x in (*velocity, *target)):
        raise ValueError('Nonfinite state')
    clip = lambda x: max(-1.0, min(1.0, x))
    vector = normalized + mask + [clip(target[0]/5), clip(target[1]/5),
        clip(velocity[0]/limits['max_linear_m_s']),
        clip(velocity[1]/limits['max_angular_rad_s'])]
    return dict(vector=vector, scan_normalized=normalized, scan_known=mask,
                target_chassis_m=list(target), velocity=list(velocity))


def smoke_action(obs, limits, range_max):
    """Slow forward/turn demonstration; unknown forward space -> stop."""
    target = obs['target_chassis_m']
    if math.hypot(*target) < .15 or target[0] <= 0:
        return [0.0, 0.0]
    n = len(obs['scan_known'])
    front = [i for i in range(n) if abs(-math.pi+(i+.5)*2*math.pi/n) <= math.pi/3]
    if (not all(obs['scan_known'][i] for i in front) or
            min(obs['scan_normalized'][i]*range_max for i in front)
            <= limits['scan_clearance_m'] + .35):
        return [0.0, 0.0]
    w = max(-.15, min(.15, math.atan2(target[1], target[0])))
    w = max(-limits['max_angular_rad_s'], min(limits['max_angular_rad_s'], w))
    # Differential drive coupled wheel constraints, read from this CASE.
    w = max(-2*limits['max_wheel_rad_s']*limits['wheel_radius_m']/limits['wheel_base_m'],
            min(2*limits['max_wheel_rad_s']*limits['wheel_radius_m']/limits['wheel_base_m'], w))
    cap = max(0., limits['max_wheel_rad_s']*limits['wheel_radius_m']
              - abs(w)*limits['wheel_base_m']/2)
    v = min(.05, limits['max_linear_m_s'], cap)
    if abs(math.atan2(target[1], target[0])) > .6:
        v = 0.
    return [v, w]
