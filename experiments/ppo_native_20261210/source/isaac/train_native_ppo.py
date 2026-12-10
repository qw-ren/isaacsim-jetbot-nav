#!/usr/bin/env python3
"""V2 native-return-mask adaptation; real Isaac PhysX transitions, no ROS claim."""
import argparse
import copy
import csv
import hashlib
import json
import math
import os
from pathlib import Path
import random
import sys
import time
import traceback

os.environ.setdefault('OMP_NUM_THREADS', '1')
os.environ.setdefault('MKL_NUM_THREADS', '1')
ROOT = Path(__file__).resolve().parent
parser = argparse.ArgumentParser()
parser.add_argument('--headless', action='store_true')
parser.add_argument('--smoke-only', action='store_true', help='Validate two live Isaac episode resets; do not update PPO')
parser.add_argument('--steps', type=int, default=4096, help='Maximum live PhysX PPO transitions')
parser.add_argument('--rollout-steps', type=int, default=256)
parser.add_argument('--seed', type=int, default=71)
parser.add_argument('--output', type=Path, required=True)
parser.add_argument('--resume', action='store_true')
parser.add_argument('--init-policy', type=Path, default=ROOT/'checkpoints/best_policy.pt')
parser.add_argument('--mask-bank', type=Path, default=ROOT.parent/'data/native/train_candidate_scans.npz')
parser.add_argument('--complete-probability', type=float, default=.5, help='Experimental episode mix; not a measured sensor parameter')
args = parser.parse_args()
if args.resume and args.smoke_only:
    parser.error('--resume and --smoke-only are mutually exclusive')
if not 0.0 < args.complete_probability < 1.0:
    parser.error('Training must include both complete and masked episodes')
import importlib.util
if importlib.util.find_spec('isaacsim') is None:
    parser.error('Isaac Sim is not installed in this Python. Use the team Isaac Sim 4.5 python.sh; no 2D fallback.')

if args.steps < 1 or args.rollout_steps < 32:
    parser.error('steps must be positive and rollout-steps at least 32')
if args.resume:
    if not args.output.is_dir(): parser.error('--resume requires an existing output directory')
else:
    args.output.mkdir(parents=True, exist_ok=False)

from isaacsim import SimulationApp
app = SimulationApp({'headless': args.headless, 'width': 1280, 'height': 720,
                     'extra_args': ['--/isaac/startup/ros_bridge_extension=']})

import numpy as np
import torch
import torch.nn.functional as F
import omni.timeline
import omni.usd
from omni.physx import get_physx_scene_query_interface, get_physx_interface
from omni.isaac.dynamic_control import _dynamic_control
import carb

WAREHOUSE = ROOT/'upstream/isaac_sim/warehouse'
sys.path.insert(0, str(WAREHOUSE))
sys.path.insert(0, str(ROOT/'policy_source'))
from first_run_core import plan
from physx_scan import ideal_scan
from physics_clock import PhysicsClock
from contact_monitor import ContactMonitor
from ppo_model import ActorCritic
from r040_observation import ScanEncoder, ReferencePath, point_in_chassis
from r040_goal_approach import goal_approach_action
from interface_core import physical_action
from isaac_adapter.scene_manager import WarehouseSceneManager
from integration import jetbot_integration as ji

LIMITS = dict(max_linear_m_s=.8, max_angular_rad_s=.6, wheel_radius_m=.10086589826198145,
              wheel_base_m=.2802, max_wheel_rad_s=12.560000333031704,
              footprint_radius_m=.34, scan_clearance_m=.4)
DT = .20
MAX_EPISODE_S = 88.0
RANGE_GUARD_M = .40
A83 = ROOT/'checkpoints/A83_e1.pt'
A0 = ROOT/'checkpoints/A0.pt'
INIT_POLICY = ROOT/'checkpoints/best_policy.pt'
FIXTURE_DIR = ROOT/'aisle30_fixtures'
MANIFEST = json.loads((FIXTURE_DIR/'MANIFEST.json').read_text(encoding='utf-8'))
FIXTURES = {entry['id']: json.loads((FIXTURE_DIR/entry['file']).read_text(encoding='utf-8'))
            for entry in MANIFEST['cases']}
# Hold out two examples from each aisle task type while preserving the known adjacent/reverse
# failures in the training split. These are historical development fixtures, not a blind final set.
EVAL_IDS = {'05_single_orig_pos', '07_single_adj_pos', '12_same_orig_neg',
            '19_same_adj_pos', '23_stagger_orig_pos', '27_stagger_adj_pos'}
TRAIN_IDS = sorted(set(FIXTURES)-EVAL_IDS)
MAP_PATH = WAREHOUSE/'scenes/base_map.npz'
ACTIVE_ENV = None


def new_layout_sets(seed=20261206, train_count=48, eval_count=12):
    """Create deterministic translated layouts not used by the previous selector."""
    rng = np.random.default_rng(seed)
    templates = [FIXTURES[k] for k in sorted(FIXTURES)]
    train, evaluation = [], []
    for prefix, count, offset, target in (('new_train', train_count, 0, train),
                                          ('new_eval', eval_count, 10000, evaluation)):
        for index in range(count):
            base = templates[int(rng.integers(len(templates)))]
            fixture = None
            for _ in range(64):
                candidate = translate_fixture(base, rng)
                try:
                    plan(MAP_PATH, candidate['start'][:2], candidate['goal'])
                    fixture = candidate
                    break
                except Exception:
                    continue
            if fixture is None:
                raise RuntimeError('Could not generate a valid new fixed-map layout')
            fixture['id'] = f'{prefix}_{index:04d}'
            fixture['generated_seed'] = int(seed + offset + index)
            target.append(fixture)
    return train, evaluation


def quick_eval_layouts(seed=20261207, count=12):
    """Return one deterministic fresh layout set for a single frozen policy evaluation."""
    _, evaluation = new_layout_sets(seed=seed, train_count=0, eval_count=count)
    return evaluation


def atomic_json(path, value):
    temporary = path.with_suffix(path.suffix+'.tmp')
    temporary.write_text(json.dumps(value, indent=2, ensure_ascii=False, allow_nan=False)+'\n', encoding='utf-8')
    temporary.replace(path)


def load_model(path, device='cpu'):
    payload = torch.load(path, map_location='cpu', weights_only=True)
    model = ActorCritic(148)
    model.load_state_dict(payload['model'])
    return model.to(device).eval(), payload


def translate_fixture(base, rng=None):
    fixture = copy.deepcopy(base)
    if rng is not None:
        dx, dy = float(rng.uniform(-.025, .025)), float(rng.uniform(-.12, .12))
    else:
        dx = dy = 0.0
    fixture['start'][0] += dx; fixture['start'][1] += dy
    fixture['goal'][0] += dx; fixture['goal'][1] += dy
    for box in fixture['boxes']:
        box[0] += dx; box[1] += dy
    fixture['reference'] = plan(MAP_PATH, fixture['start'][:2], fixture['goal'])
    fixture['training_translation'] = [dx, dy]
    return fixture


class IsaacAisleEnv:
    def __init__(self, output):
        global ACTIVE_ENV
        ACTIVE_ENV = self
        self.closed = False
        self.output = output
        self.timeline = omni.timeline.get_timeline_interface()
        self.clock = PhysicsClock()
        self.manager = WarehouseSceneManager(ctx=omni.usd.get_context())
        self.manager.load_base_scene()
        for _ in range(20): app.update()
        ji.import_jetbot(self.manager.stage)
        # This online-training entry is explicitly PhysX/local-scan mode. It must not run a
        # duplicate ROS articulation controller or silently mix Nav2 commands into PPO actions.
        ros = self.manager.stage.GetPrimAtPath('/World/ROS2')
        if ros and ros.IsValid(): ros.SetActive(False)
        self.timeline.set_looping(False)
        self.timeline.set_end_time(100000.)
        self.contact_monitor = ContactMonitor(self.manager.stage, output, self.clock)
        self.physics_subscription = get_physx_interface().subscribe_physics_step_events(self.clock.on_step)
        self.timeline.play()
        for _ in range(90): app.update()
        self.dc = _dynamic_control.acquire_dynamic_control_interface()
        self.art = self.dc.get_articulation(ji.ROBOT_PATH)
        if not self.art: raise RuntimeError('PR8 robot articulation unavailable')
        self.dc.wake_up_articulation(self.art)
        self.body = self.dc.get_rigid_body('/World/jetbot/chassis')
        if not self.body: raise RuntimeError('PR8 chassis rigid body unavailable')
        self.wheels = []
        for name in ('left_wheel_joint', 'right_wheel_joint'):
            handle = self.dc.find_articulation_dof(self.art, name)
            if not handle: raise RuntimeError('PR8 wheel joint unavailable: '+name)
            self.wheels.append(handle)
        self.query = get_physx_scene_query_interface()
        self.encoder = ScanEncoder()
        self.sim_start = None
        self.next_control = None
        self.reference = None
        self.progress = None
        self.fixture = None
        self.last_obs = None
        self.last_pose = None
        self.last_velocity = None
        self.last_ranges = None
        self.episode_steps = 0
        self.episode_min_range = math.inf
        self.startup_contact_verified = False

    def command(self, v=0.0, w=0.0):
        left = (v-w*LIMITS['wheel_base_m']/2)/LIMITS['wheel_radius_m']
        right = (v+w*LIMITS['wheel_base_m']/2)/LIMITS['wheel_radius_m']
        for handle, target in zip(self.wheels, (left, right)):
            self.dc.set_dof_velocity_target(handle, float(np.clip(target, -LIMITS['max_wheel_rad_s'], LIMITS['max_wheel_rad_s'])))

    def state(self):
        tr = self.dc.get_rigid_body_pose(self.body)
        q = tr.r
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        lv, av = self.dc.get_rigid_body_linear_velocity(self.body), self.dc.get_rigid_body_angular_velocity(self.body)
        pose = np.array((tr.p.x, tr.p.y, yaw), dtype=np.float64)
        velocity = (math.cos(yaw)*lv.x+math.sin(yaw)*lv.y, av.z)
        if not np.isfinite([*pose, *velocity]).all(): raise RuntimeError('Nonfinite PhysX pose or velocity')
        return pose, velocity

    def teleport_physx(self, start):
        """Synchronize the authored USD spawn and the live PhysX articulation root."""
        yaw = float(start[2])
        # Mutate the exact native vector/quaternion types returned by Isaac 4.5.
        # They are not exported as _dynamic_control.Vec3/Rot in this runtime.
        transform = self.dc.get_rigid_body_pose(self.body)
        position = transform.p
        position.x, position.y, position.z = float(start[0]), float(start[1]), float(ji.SPAWN['z'])
        transform.p = position
        rotation = transform.r
        rotation.x, rotation.y = 0.0, 0.0
        rotation.z, rotation.w = math.sin(yaw/2), math.cos(yaw/2)
        transform.r = rotation
        self.dc.wake_up_articulation(self.art)
        self.dc.set_rigid_body_pose(self.body, transform)
        self.dc.set_rigid_body_linear_velocity(self.body, [0.0, 0.0, 0.0])
        self.dc.set_rigid_body_angular_velocity(self.body, [0.0, 0.0, 0.0])
        for handle in self.wheels:
            self.dc.set_dof_velocity(handle, 0.0)

    def _advance_to(self, target_s):
        wall_start, last_sim = time.monotonic(), self.clock.seconds
        last_change = wall_start
        while self.clock.seconds+1e-8 < target_s:
            if not app.is_running(): raise RuntimeError('Isaac application closed during training')
            app.update()
            now = time.monotonic()
            if self.clock.error: raise RuntimeError(self.clock.error)
            if self.clock.seconds != last_sim:
                last_sim, last_change = self.clock.seconds, now
            if now-last_change > 10 or now-wall_start > 30:
                self.command()
                raise RuntimeError('PhysX clock stalled while advancing a training transition')

    def _observe(self):
        pose, velocity = self.state()
        ranges = ideal_scan(self.query, carb.Float3, pose)
        progress = self.reference.project(pose[:2], previous=self.progress)
        obs = self.encoder.encode(ranges, self.reference.target_in_chassis(pose, progress), velocity, LIMITS)
        self.progress = progress
        self.last_pose, self.last_velocity, self.last_ranges, self.last_obs = pose, velocity, ranges, obs
        self.episode_min_range = min(self.episode_min_range, float(ranges.min()))
        return obs

    def reset(self, fixture):
        self.command()
        self.contact_monitor.armed = False
        self.contact_monitor.startup_collisions = []
        self.timeline.pause()
        for _ in range(4): app.update()
        ji.zero_motion()
        self.manager.clear_random_obstacles()
        yaw_deg = math.degrees(float(fixture['start'][2]))
        ji.apply_spawn(self.manager.stage, x=float(fixture['start'][0]), y=float(fixture['start'][1]),
                       z=ji.SPAWN['z'], yaw_deg=yaw_deg)
        objects = [dict(id=f'ppo_box_{i:02d}', kind='controlled_test', asset_key='box_A',
                        position=[float(x), float(y), 0.0],
                        yaw_rad=float(fixture.get('box_yaws_rad', [0.0]*len(fixture['boxes']))[i]),
                        size=fixture['box_size_m']) for i, (x, y) in enumerate(fixture['boxes'])]
        self.manager.apply_scene({'objects': objects})
        self.teleport_physx(fixture['start'])
        self.fixture = fixture
        self.reference = ReferencePath(fixture['reference'])
        self.progress = None
        self.episode_steps = 0
        self.episode_min_range = math.inf
        for _ in range(3): app.update()
        self.timeline.play()
        for _ in range(30): app.update()
        pose, _ = self.state()
        xy_error = float(np.linalg.norm(pose[:2]-np.asarray(fixture['start'][:2])))
        yaw_error = abs((pose[2]-fixture['start'][2]+math.pi)%(2*math.pi)-math.pi)
        reset_record = dict(fixture_id=fixture['id'], expected_start=fixture['start'],
                            actual_pose=pose.tolist(), position_error_m=xy_error,
                            yaw_error_rad=yaw_error, physics_seconds=float(self.clock.seconds))
        with (self.output/'reset_diagnostics.jsonl').open('a', encoding='utf-8') as stream:
            stream.write(json.dumps(reset_record)+'\n')
        if xy_error > .04 or yaw_error > .08:
            raise RuntimeError(f'Robot reset mismatch for {fixture["id"]}: expected={fixture["start"]}, '
                               f'actual={pose.tolist()}, position={xy_error:.4f}m yaw={yaw_error:.4f}rad')
        if self.contact_monitor.error: raise RuntimeError('PhysX contact callback failed: '+self.contact_monitor.error)
        if not self.startup_contact_verified:
            self.contact_monitor.arm(self.clock.seconds)
            self.startup_contact_verified = True
        else:
            self.contact_monitor.arm_episode(self.clock.seconds)
        self.sim_start = self.clock.seconds
        self.next_control = self.clock.seconds
        self._observe()
        if float(np.linalg.norm(np.asarray(fixture['goal'])-self.last_pose[:2])) <= .05:
            raise RuntimeError('Episode reset placed robot at the goal')
        if float(self.last_ranges.min()) <= RANGE_GUARD_M:
            raise RuntimeError('Episode reset begins inside the 0.40m protective range')
        return self.last_obs.copy()

    def approach(self):
        distance = float(np.linalg.norm(np.asarray(self.fixture['goal'])-self.last_pose[:2]))
        remaining = self.reference.cumulative[-1]-self.progress
        return goal_approach_action(self.last_obs, point_in_chassis(np.asarray(self.fixture['goal']), self.last_pose),
                                    remaining, LIMITS, .05, require_coverage=True)

    def step(self, action):
        action = np.asarray(action, dtype=np.float32)
        if action.shape != (2,) or not np.isfinite(action).all(): raise ValueError('Invalid policy action')
        old_progress = float(self.progress)
        self.command(*physical_action(action, LIMITS))
        self._advance_to(self.clock.seconds+DT)
        self.episode_steps += 1
        obs = self._observe()
        distance = float(np.linalg.norm(np.asarray(self.fixture['goal'])-self.last_pose[:2]))
        measured_speed = abs(float(self.last_velocity[0]))
        clearance = float(self.last_ranges.min())-LIMITS['footprint_radius_m']
        proximity = .4*max(0.0, 1.0-max(clearance, 0.0)/.25)**2*(1+2*(measured_speed/.8)**2)
        progress_delta = float(self.progress)-old_progress
        reward = 6.0*progress_delta-.02-proximity
        terminated = truncated = False
        status = 'running'
        contact = bool(self.contact_monitor.collisions)
        if self.contact_monitor.error: raise RuntimeError('PhysX contact callback failed: '+self.contact_monitor.error)
        if contact:
            reward -= 50.0; terminated = True; status = 'collision'
        elif float(self.last_ranges.min()) <= RANGE_GUARD_M:
            reward -= 50.0; terminated = True; status = 'clearance_stop'
        elif distance <= .05:
            reward += 40.0; terminated = True; status = 'goal_reached'
        elif self.clock.seconds-self.sim_start >= MAX_EPISODE_S:
            truncated = True; status = 'timeout'
        if terminated or truncated:
            self.command()
        self.next_control = self.clock.seconds
        info = dict(status=status, goal_distance_m=distance, minimum_range_m=float(self.last_ranges.min()),
                    minimum_clearance_m=float(self.episode_min_range)-LIMITS['footprint_radius_m'],
                    progress_m=float(self.progress), sim_seconds=float(self.clock.seconds-self.sim_start),
                    episode_steps=self.episode_steps, physx_contact=contact)
        return obs.copy(), float(reward), terminated, truncated, info

    def close(self):
        if self.closed: return
        self.closed = True
        try:
            self.command()
            if self.timeline.is_playing(): self.timeline.pause()
            for _ in range(5): app.update()
            ji.zero_motion()
        finally:
            self.contact_monitor.close()
            self.physics_subscription = None
            app.close()


def gae_update(model, optimizer, transitions, device):
    obs = torch.as_tensor(np.asarray([t['obs'] for t in transitions]), device=device)
    latent = torch.as_tensor(np.asarray([t['latent'] for t in transitions]), device=device)
    old_logp = torch.as_tensor([t['logp'] for t in transitions], dtype=torch.float32, device=device)
    values = torch.as_tensor([t['value'] for t in transitions], dtype=torch.float32, device=device)
    next_values = torch.as_tensor([t['next_value'] for t in transitions], dtype=torch.float32, device=device)
    rewards = torch.as_tensor([t['reward'] for t in transitions], dtype=torch.float32, device=device)
    terminated = torch.as_tensor([t['terminated'] for t in transitions], dtype=torch.float32, device=device)
    episode_end = torch.as_tensor([t['episode_end'] for t in transitions], dtype=torch.float32, device=device)
    actor_mask = torch.as_tensor([t['actor_mask'] for t in transitions], dtype=torch.float32, device=device)
    advantages = torch.zeros_like(rewards)
    gae = 0.0
    for i in reversed(range(len(transitions))):
        delta = rewards[i]+.995*next_values[i]*(1-terminated[i])-values[i]
        gae = delta+.995*.95*(1-episode_end[i])*gae
        advantages[i] = gae
    returns = advantages+values
    if actor_mask.sum() > 1:
        amean = advantages[actor_mask > 0].mean()
        astd = advantages[actor_mask > 0].std(unbiased=False).clamp_min(1e-6)
        advantages = (advantages-amean)/astd
    stats = []
    all_idx = np.arange(len(transitions))
    for _ in range(2):
        np.random.shuffle(all_idx)
        for start in range(0, len(all_idx), 128):
            idx = torch.as_tensor(all_idx[start:start+128], device=device)
            dist = model.distribution(obs[idx])
            logp = dist.log_prob(latent[idx]).sum(-1)
            ratio = torch.exp(logp-old_logp[idx])
            clipped = ratio.clamp(.9, 1.1)
            mask = actor_mask[idx]
            if mask.sum() > 0:
                policy_loss = -(torch.minimum(ratio*advantages[idx], clipped*advantages[idx])*mask).sum()/mask.sum()
            else:
                policy_loss = torch.zeros((), device=device)
            value_loss = .5*(model.values(obs[idx])-returns[idx]).square().mean()
            loss = policy_loss+value_loss
            optimizer.zero_grad(set_to_none=True); loss.backward()
            torch.nn.utils.clip_grad_norm_(model.parameters(), .5, error_if_nonfinite=True)
            optimizer.step()
            stats.append((float(policy_loss.detach()), float(value_loss.detach()),
                          float(((ratio-1).abs()>.1).float().mean().detach())))
    return dict(policy_loss=float(np.mean([x[0] for x in stats])),
                value_loss=float(np.mean([x[1] for x in stats])),
                clip_fraction=float(np.mean([x[2] for x in stats])),
                actor_steps=int(actor_mask.sum().item()), transitions=len(transitions))


def evaluate(env, model, fixtures, device, tag):
    model.eval()
    rows = []
    for fixture in fixtures:
        obs = env.reset(fixture)
        for _ in range(int(MAX_EPISODE_S/DT)+2):
            with torch.inference_mode():
                action = torch.tanh(model.actor(torch.as_tensor(obs, dtype=torch.float32, device=device))).cpu().numpy()
            override = env.approach()
            if override is not None: action = override
            obs, reward, terminated, truncated, info = env.step(action)
            if terminated or truncated: break
        rows.append(dict(id=fixture['id'], status=info['status'], reward=float(reward),
                         steps=info['episode_steps'], minimum_clearance_m=info['minimum_clearance_m'],
                         final_goal_distance_m=info['goal_distance_m'], travel_sign=fixture.get('travel_sign'),
                         group=fixture.get('group'), lane=fixture.get('lane')))
    model.train()
    counts = {k: sum(r['status']==k for r in rows) for k in ('goal_reached','clearance_stop','collision','timeout')}
    return dict(tag=tag, episodes=rows, counts=counts,
                goal_rate=counts['goal_reached']/max(len(rows),1),
                mean_clearance_m=float(np.mean([r['minimum_clearance_m'] for r in rows])))


# V2 adaptation layer. The retained PhysX geometry/reward/contact implementation
# above stays distinct from measured native scan replay and live ROS acceptance.
sys.path.insert(0, str(ROOT.parent/'rl/deployment'))
from native_scan_contract import CONTRACT_ID, file_sha256, EXPECTED_CHECKPOINT_SHA256
import native_scan_contract
from recorded_masks import MaskSequence, MaskedEncoder
from native_policy import goal_approach_action as shared_approach
from ppo_policy_core import physical_action as shared_physical_action

# Use the identical action/terminal implementation used by candidate deployment.
def goal_approach_action(obs, goal, remaining, limits, tolerance, require_coverage=True):
    if not require_coverage:
        raise ValueError('V2 cannot bypass the terminal coverage condition')
    return shared_approach(obs, goal, remaining, tolerance=tolerance)


physical_action = lambda action, limits: shared_physical_action(action)


class NativeMaskEnv(IsaacAisleEnv):
    def __init__(self, output, sequence, seed, complete_probability):
        super().__init__(output)
        self.encoder = MaskedEncoder(sequence, seed, complete_probability)

    def reset(self, fixture):
        self.encoder.reset()
        return super().reset(fixture)

    def _observe(self):
        self.encoder.set_elapsed(0. if self.sim_start is None else max(0.,self.clock.seconds-self.sim_start))
        return super()._observe()


def development_evaluation(env, model, fixtures, device):
    """Only training-run masks enter development or checkpoint selection."""
    state=copy.deepcopy(env.encoder.state_dict())
    probability=env.encoder.complete_probability
    results={}
    try:
        for mode,prob in [('complete',1.),('measured_mask',0.)]:
            env.encoder.complete_probability=prob
            env.encoder.rng=np.random.default_rng(20261206)
            results[mode]=evaluate(env,model,fixtures,device,mode+'_development')
    finally:
        env.encoder.complete_probability=probability
        env.encoder.load_state_dict(state)
    # Evaluation reset and advanced the live environment. The caller MUST start
    # a new training episode; its old observation is no longer the live state.
    return results


def score(result):
    n=sum(len(r['episodes']) for r in result.values())
    return (min(r['goal_rate'] for r in result.values()),
            sum(r['counts']['goal_reached'] for r in result.values())/n,
            -sum(r['counts']['collision'] for r in result.values())/n,
            -sum(r['counts']['clearance_stop'] for r in result.values())/n,
            -sum(r['counts']['timeout'] for r in result.values())/n)


def main():
    random.seed(args.seed);np.random.seed(args.seed);torch.manual_seed(args.seed)
    torch.set_num_threads(1)
    device=torch.device('cuda' if torch.cuda.is_available() else 'cpu')
    sequence=MaskSequence(args.mask_bank,for_training=True)
    if file_sha256(args.init_policy)!=EXPECTED_CHECKPOINT_SHA256:
        raise ValueError('Initialize V2 from the exact frozen Isaac checkpoint')
    config=dict(contract_id=CONTRACT_ID,seed=args.seed,mask_bank_sha256=sequence.sha256,
        mask_run=sequence.metadata,complete_probability=args.complete_probability,
        initial_checkpoint_sha256=EXPECTED_CHECKPOINT_SHA256,
        encoder_sha256=file_sha256(native_scan_contract.__file__),
        policy_sha256=file_sha256(ROOT.parent/'rl/deployment/native_policy.py'),
        trainer_sha256=file_sha256(__file__),rollout_steps=args.rollout_steps,
        training_sensor_mode='physx_geometry_with_recorded_return_masks',
        training_pose='PhysX only; NOT native estimated feedback',uses_holdout_for_training=False,
        action_training_radius_m=.1005,simulator_wheel_radius_m=LIMITS['wheel_radius_m'],
        learning_rates=dict(actor=3e-6,critic=3e-5,logstd=3e-6),
        training_step_seconds=DT,radial_protection_m=RANGE_GUARD_M,
        model_selection='complete plus masked development layouts; seed1001 masks only',
        native_estimated_feedback_acceptance='PENDING',
        dependencies=dict(torch=str(torch.__version__),numpy=str(np.__version__),device=str(device)))
    # Pin all semantics across resume; total requested steps may increase.
    identity={k:v for k,v in config.items() if k!='dependencies'}
    digest=hashlib.sha256(json.dumps(identity,sort_keys=True).encode()).hexdigest()
    if args.resume:
        old=json.loads((args.output/'CONFIG.json').read_text(encoding='utf-8'))
        if old['config_identity_sha256']!=digest:
            raise ValueError('Resume configuration/source/mask mismatch')
    else:
        atomic_json(args.output/'CONFIG.json',dict(config,config_identity_sha256=digest,requested_steps=args.steps))
    model,template=load_model(args.init_policy,device)
    optimizer=torch.optim.Adam([dict(params=model.actor.parameters(),lr=3e-6),
        dict(params=model.critic.parameters(),lr=3e-5),dict(params=[model.logstd],lr=3e-6)],eps=1e-5)
    env=NativeMaskEnv(args.output,sequence,args.seed+1000,args.complete_probability)
    train_rng=np.random.default_rng(args.seed+1000)
    train_fixtures,dev_fixtures=new_layout_sets()
    if args.smoke_only:
        checks=[]
        for prob in (1.,0.):
            env.encoder.complete_probability=prob
            obs=env.reset(train_fixtures[0])
            if not np.isfinite(obs).all() or obs.shape!=(148,):raise AssertionError('Bad smoke observation')
            if prob==1. and not np.all(obs[72:144]==1.):raise AssertionError('Complete mode not complete')
            if prob==0. and not (np.any(obs[72:144]<1) and np.any(obs[72:144]>0)):
                raise AssertionError('Measured mask not applied')
            obs,reward,term,trunc,info=env.step(np.array([-1.,0.],np.float32))
            checks.append(dict(mode='complete' if prob else 'masked',coverage_min=float(obs[72:144].min()),
                observed_sectors=int(np.count_nonzero(obs[72:144])),status=info['status'],reward=reward))
        atomic_json(args.output/'SMOKE.json',dict(checks=checks,contract_id=CONTRACT_ID,
            no_optimizer_updates=True,scope='live Isaac PhysX reset and V2 encoder smoke; NOT ROS/native sensors'))
        env.close();return
    steps=masked_actor_steps=0; best_score=None;best_source=None;history=[]
    state_path=args.output/'resume_native.pt'
    if args.resume:
        state=torch.load(state_path,map_location=device,weights_only=False)
        if state['config_identity_sha256']!=digest:raise ValueError('Resume state identity mismatch')
        model.load_state_dict(state['model']);optimizer.load_state_dict(state['optimizer'])
        steps=state['steps'];masked_actor_steps=state['masked_actor_steps']
        best_score=tuple(state['best_score']);best_source=state['best_source'];history=state['history']
        np.random.set_state(state['numpy_state']);random.setstate(state['python_state'])
        torch.set_rng_state(state['torch_state'].cpu())
        if torch.cuda.is_available() and state['cuda_state'] is not None:
            torch.cuda.set_rng_state_all([v.cpu() for v in state['cuda_state']])
        train_rng.bit_generator.state=state['train_rng_state']
        env.encoder.load_state_dict(state['mask_rng_state'])
    else:
        baseline=development_evaluation(env,model,dev_fixtures,device)
        best_score=score(baseline);best_source='initialization_no_adapted_checkpoint'
        atomic_json(args.output/'BASELINE.json',dict(evaluation=baseline,score=best_score,
            scope='initial weights on V2 complete/masked development; not a deployable V2 model'))
    transitions=[];obs=None
    def artifact():
        payload=copy.deepcopy(template)
        payload['model']={k:v.detach().cpu().clone() for k,v in model.state_dict().items()}
        payload['native_scan_adaptation']=dict(config,ppo_steps=steps,masked_actor_steps=masked_actor_steps,
            qualification='experimental_simulation_candidate; native ROS acceptance PENDING')
        return payload
    while steps<args.steps:
        if obs is None:
            fixture=translate_fixture(train_fixtures[int(train_rng.integers(len(train_fixtures)))],train_rng)
            obs=env.reset(fixture)
        with torch.inference_mode():
            action,latent,logp,value=model.sample(torch.as_tensor(obs,dtype=torch.float32,device=device))
        override=env.approach();actor_mask=1. if override is None else 0.
        masked_actor_steps+=int(actor_mask>0 and not env.encoder.complete)
        executed=action.cpu().numpy() if override is None else override
        nxt,reward,terminated,truncated,info=env.step(executed)
        with torch.inference_mode():nv=float(model.values(torch.as_tensor(nxt,dtype=torch.float32,device=device)).item())
        transitions.append(dict(obs=obs.copy(),latent=latent.cpu().numpy(),logp=float(logp.item()),
            value=float(value.item()),reward=reward,next_value=nv,terminated=terminated,
            episode_end=terminated or truncated,actor_mask=actor_mask))
        steps+=1;obs=None if terminated or truncated else nxt
        if len(transitions)>=args.rollout_steps or steps>=args.steps:
            update=gae_update(model,optimizer,transitions,device);transitions.clear()
            evaluation=development_evaluation(env,model,dev_fixtures,device)
            obs=None  # Required: evaluation changed the underlying simulator state.
            current=score(evaluation)
            if masked_actor_steps>0 and current>best_score:
                best_score=current;best_source='native_mask_ppo_step_'+str(steps)
                torch.save(artifact(),args.output/'best_native_policy.pt')
            torch.save(artifact(),args.output/'last_native_policy.pt')
            row=dict(steps=steps,masked_actor_steps=masked_actor_steps,update=update,evaluation=evaluation,
                     score=current,best_score=best_score,best_source=best_source)
            history.append(row);atomic_json(args.output/'HISTORY.json',history)
            torch.save(dict(model=model.state_dict(),optimizer=optimizer.state_dict(),steps=steps,
                masked_actor_steps=masked_actor_steps,best_score=best_score,best_source=best_source,history=history,
                numpy_state=np.random.get_state(),python_state=random.getstate(),torch_state=torch.get_rng_state(),
                cuda_state=torch.cuda.get_rng_state_all() if torch.cuda.is_available() else None,
                train_rng_state=train_rng.bit_generator.state,mask_rng_state=env.encoder.state_dict(),
                config_identity_sha256=digest),state_path)
            print('NATIVE_MASK_PPO_UPDATE',json.dumps(row),flush=True)
    final=dict(ppo_steps=steps,masked_actor_steps=masked_actor_steps,best_source=best_source,
        best_candidate_exists=(args.output/'best_native_policy.pt').is_file(),
        scope='Actual PPO transitions in Isaac PhysX with recorded return masks; native ROS acceptance pending',
        qualification='NOT accepted for full native sensor navigation',models={})
    for name in ('best_native_policy.pt','last_native_policy.pt'):
        if (args.output/name).is_file():final['models'][name]=file_sha256(args.output/name)
    atomic_json(args.output/'FINAL.json',final)
    env.close();print('NATIVE_MASK_PPO_DONE',json.dumps(final),flush=True)


if __name__=='__main__':
    try:
        main()
    except BaseException:
        (args.output/'ERROR.txt').write_text(traceback.format_exc(),encoding='utf-8')
        try:
            if ACTIVE_ENV is not None:ACTIVE_ENV.close()
            else:app.close()
        finally:
            raise


