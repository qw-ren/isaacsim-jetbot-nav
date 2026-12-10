"""Candidate heartbeat logic with fake ROS messages/clock, never DDS or motion."""
import ast
import json
import math
from pathlib import Path
import subprocess
import sys
import types
import unittest

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'rl'))
from deployment.native_scan_contract import encode, scan_fault
from deployment.policy_transport import PolicyHold
from deployment.ppo_policy_core import observation, path_target_in_chassis, point_in_chassis

S = types.SimpleNamespace


def stamp(seconds):
    sec = int(seconds)
    return S(sec=sec, nanosec=round((seconds-sec)*1e9))


class FakeTime:
    def __init__(self, seconds):
        self.nanoseconds = round(seconds*1e9)

    @classmethod
    def from_msg(cls, msg):
        return cls(msg.sec+msg.nanosec*1e-9)

    def to_msg(self):
        return stamp(self.nanoseconds*1e-9)


class FakeTwistStamped:
    def __init__(self):
        self.header = S(stamp=stamp(0), frame_id='')
        self.twist = S(linear=S(x=0.), angular=S(z=0.))


def fixture():
    clock = S(sim=10., wall=100.)
    env = dict(Node=object, math=math, time=S(monotonic=lambda: clock.wall),
        Time=FakeTime, Duration=lambda **kwargs: None, TwistStamped=FakeTwistStamped,
        encode=encode, scan_fault=scan_fault, path_target_in_chassis=path_target_in_chassis,
        point_in_chassis=point_in_chassis,
        action_from_context=lambda *args: ((.2, .1), 'explicit_test_fixture'),
        stamp_seconds=lambda msg: msg.sec+msg.nanosec*1e-9)
    tree = ast.parse((ROOT/'rl/deploy_native_candidate.py').read_text(encoding='utf-8'))
    cls = next(node for node in tree.body if isinstance(node, ast.ClassDef))
    exec(compile(ast.Module(body=[cls], type_ignores=[]), '<candidate-node-fixture>', 'exec'), env)
    node = env['JetBotPpoPolicy'].__new__(env['JetBotPpoPolicy'])
    node.get_clock = lambda: S(now=lambda: FakeTime(clock.sim))
    node.get_logger = lambda: S(warning=lambda text: None)
    node._status = lambda: None
    node.hold = PolicyHold()
    node.received_wall = dict(clock=100., scan=100., odom=100., path=100.)
    node.fault = node.last_fault = None
    node.inferences = node.proposals = 0
    node.model = node.payload = None
    node.clock_msg = S(clock=stamp(10.))
    node.scan_msg = S(header=S(stamp=stamp(10.), frame_id='chassis'),
        angle_min=-math.pi, angle_increment=2*math.pi/1440, range_min=.15,
        range_max=20., ranges=np.full(1440, 5.))
    node.odom_msg = S(header=S(stamp=stamp(10.)), child_frame_id='chassis',
        twist=S(twist=S(linear=S(x=.1), angular=S(z=.02))))
    node.path_msg = S(header=S(stamp=stamp(10.), frame_id='map'),
        poses=[S(pose=S(position=S(x=x, y=0.))) for x in (0., 4.)])
    node.tf_buffer = S(lookup_transform=lambda *args, **kwargs: S(transform=S(
        translation=S(x=0., y=0.), rotation=S(x=0., y=0., z=0., w=1.))))
    node.published = []
    node.publisher = S(publish=node.published.append)
    return node, clock


class CandidateNodeTests(unittest.TestCase):
    def test_deployment_imports_without_flat_module_path(self):
        # Isaac's python.sh exposes bundled dependencies through runtime paths;
        # -I removes PYTHONPATH. Restore external runtime paths explicitly while
        # excluding every project path, then expose only rl/ as a package root.
        runtime_paths = [path for path in sys.path
                         if path and not Path(path).resolve().is_relative_to(ROOT)]
        code = ('import importlib.util,json,sys;'
                'sys.path[:0]=json.loads(sys.argv[2]);'
                'sys.path.insert(0,sys.argv[1]);'
                'assert importlib.util.find_spec("ppo_policy_core") is None;'
                'from deployment import native_scan_contract,native_policy,recorded_masks')
        result = subprocess.run([sys.executable, '-I', '-c', code, str(ROOT/'rl'),
                                 json.dumps(runtime_paths)],
                                capture_output=True, text=True, timeout=120)
        self.assertEqual(result.returncode, 0, result.stderr)

    def test_partial_input_heartbeat_keeps_original_computation_stamp(self):
        node, clock = fixture()
        node.scan_msg.ranges[::3] = np.nan
        node._tick()
        self.assertIsNone(node.fault)
        self.assertEqual(node.inferences, 1)
        clock.sim += .01; clock.wall += .05
        node.clock_msg.clock = stamp(clock.sim)
        node._tick()
        self.assertEqual(node.inferences, 1)
        self.assertEqual(node.proposals, 2)
        self.assertEqual(node.published[-1].header.stamp.sec, 10)
        self.assertEqual(node.published[-1].header.stamp.nanosec, 0)
        self.assertEqual(node.published[-1].twist.linear.x, .2)

    def test_new_partial_close_return_cancels_cached_action_immediately(self):
        node, clock = fixture(); node._tick()
        node.scan_msg.ranges[721] = .2
        node.scan_msg.ranges[722] = np.nan
        clock.sim += .01; clock.wall += .05
        node.clock_msg.clock = stamp(clock.sim)
        node._tick()
        self.assertIn('0.40m', node.fault)
        self.assertEqual(node.inferences, 1)
        self.assertIsNone(node.hold.value)
        self.assertEqual(node.published[-1].twist.linear.x, 0.)
        self.assertEqual(node.published[-1].twist.angular.z, 0.)

    def test_invalid_scan_wrong_frame_and_stale_odom_stop(self):
        for fault in ('unknown', 'frame', 'odom', 'nonfinite_velocity'):
            with self.subTest(fault=fault):
                node, clock = fixture(); node._tick()
                if fault == 'unknown': node.scan_msg.ranges[:] = np.nan
                if fault == 'frame': node.scan_msg.header.frame_id = 'wrong_frame'
                if fault == 'odom': node.received_wall['odom'] = 99.
                if fault == 'nonfinite_velocity':
                    node.odom_msg.twist.twist.linear.x = float('inf')
                    clock.sim += .2; clock.wall += .05
                    node.clock_msg.clock = stamp(clock.sim)
                node._tick()
                self.assertIsNotNone(node.fault)
                self.assertIsNone(node.hold.value)
                self.assertEqual(node.published[-1].twist.linear.x, 0.)


if __name__ == '__main__':
    unittest.main()
