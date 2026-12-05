"""Offline tests for checkpoint integrity and policy input/action contract."""
from pathlib import Path
import sys
import unittest

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(Path(__file__).resolve().parent))
from ppo_policy_core import (EXPECTED_CHECKPOINT_SHA256, load_policy, normalized_action,
    observation, path_target_in_chassis, physical_action, scan_to_sectors)


class PolicyCoreTests(unittest.TestCase):
    def test_checkpoint_load_and_actor_shape(self):
        model, payload = load_policy(ROOT/'checkpoints/jetbot_ppo_best_policy.pt')
        self.assertEqual(payload['training']['steps'], 2816)
        obs = np.zeros(148, dtype=np.float32)
        obs[72:144] = 1.0
        action = normalized_action(model, obs)
        self.assertEqual(action.shape, (2,))
        self.assertTrue(np.isfinite(action).all())

    def test_ideal_scan_encoding_matches_training_shape(self):
        ranges = np.full(1440, 5.0, dtype=np.float32)
        ranges[0] = 1.25
        values, coverage = scan_to_sectors(ranges, -np.pi, 2*np.pi/1440, .15, 20.)
        self.assertEqual(values.shape, (72,))
        self.assertEqual(coverage.shape, (72,))
        np.testing.assert_array_equal(coverage, np.ones(72, dtype=np.float32))
        self.assertAlmostEqual(float(np.max(values)), 1.0)

    def test_unknown_ray_marks_sector_unknown(self):
        ranges = np.full(1440, 5.0, dtype=np.float32)
        ranges[0] = np.inf
        _, coverage = scan_to_sectors(ranges, -np.pi, 2*np.pi/1440, .15, 20.)
        self.assertLess(float(coverage.min()), 1.)

    def test_path_lookahead_and_remaining(self):
        target, remaining = path_target_in_chassis([(0.,0.), (0.,1.5)], (0.,0.,0.,0.,0.,1.))
        self.assertAlmostEqual(target[0], 0., places=6)
        self.assertAlmostEqual(target[1], .7, places=6)
        self.assertAlmostEqual(remaining, 1.5, places=6)

    def test_physical_action_stops_at_minus_one(self):
        linear, angular = physical_action((-1., 0.))
        self.assertEqual(linear, 0.)
        self.assertEqual(angular, 0.)


if __name__ == '__main__':
    unittest.main()
