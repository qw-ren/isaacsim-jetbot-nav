"""Candidate inference shared by captured-context replay and simulation deployment."""
import math
import numpy as np

if __package__:
    from .ppo_policy_core import (goal_approach_action as frozen_approach, normalized_action, physical_action,
        path_target_in_chassis, point_in_chassis, EXPECTED_LIMITS)
    from .native_scan_contract import validate_observation
else:
    from ppo_policy_core import (goal_approach_action as frozen_approach, normalized_action, physical_action,
        path_target_in_chassis, point_in_chassis, EXPECTED_LIMITS)
    from native_scan_contract import validate_observation

def goal_approach_action(obs, goal, remaining, limits=EXPECTED_LIMITS, tolerance=.05):
    # V1's binary known flag meant fully observed. Preserve its requirement that
    # at least half the sectors within +/-45 degrees of the goal be fully known.
    # All partially observed minima still enter the original obstacle check.
    bearing = math.atan2(goal[1], goal[0])
    centers = -math.pi+(np.arange(72)+.5)*(2*math.pi/72)
    relative = (centers-bearing+math.pi)%(2*math.pi)-math.pi
    toward = np.abs(relative) < math.pi/4
    fully_known = np.asarray(obs[72:144]) >= 1.-1e-6
    if np.count_nonzero(fully_known & toward)*2 < np.count_nonzero(toward):
        return None
    return frozen_approach(obs, goal, remaining, limits, tolerance)


def action_from_context(model,payload,obs,goal,remaining):
    validate_observation(obs)
    tolerance=float(payload.get('goal_tolerance_m',.05))
    if math.hypot(*goal) <= tolerance:
        return [0., 0.], 'goal_tolerance_stop'
    override=goal_approach_action(obs,goal,remaining,EXPECTED_LIMITS,tolerance)
    action=override if override is not None else normalized_action(model,obs)
    return list(physical_action(action,EXPECTED_LIMITS)), 'terminal_controller' if override is not None else 'actor'


def candidate_action(model,payload,row,obs):
    path=row['inputs']['path']['data']
    points=[(p['pose']['position']['x'],p['pose']['position']['y']) for p in path['poses']]
    _,remaining=path_target_in_chassis(points,row['T_chassis_path_at_odom'])
    goal=point_in_chassis(points[-1],row['T_chassis_path_at_odom'])
    return action_from_context(model,payload,obs,goal,remaining)
