"""Behavioral regressions: sparse obstacles, encoding parity and run isolation."""
import copy
import math
from pathlib import Path
import sys
import unittest
import numpy as np
import torch

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'rl/deployment'))
from native_scan_contract import (encode,scan_to_sectors,scan_fault,CONTRACT_ID,
    validate_candidate_payload,load_candidate,file_sha256)
from ppo_policy_core import (scan_to_sectors as frozen,load_policy,EXPECTED_CHECKPOINT_SHA256,
    CURRENT_PROJECT_3X_LIMITS,physical_action)
from recorded_masks import MaskSequence,MaskedEncoder
from native_policy import goal_approach_action,action_from_context


class NativeContractTests(unittest.TestCase):
    def test_close_observed_return_survives_invalid_neighbor(self):
        rays=np.full(1440,5.);rays[721]=.2;rays[722]=np.nan
        v1,c1=frozen(rays,-math.pi,2*math.pi/1440,.15,20.)
        v2,c2=scan_to_sectors(rays,-math.pi,2*math.pi/1440,.15,20.)
        self.assertEqual(c1[36],0);self.assertEqual(v1[36],0)
        self.assertAlmostEqual(v2[36]*5,.2,places=6)
        self.assertAlmostEqual(c2[36],.95,places=6)
        self.assertIn('0.40m',scan_fault(rays,-math.pi,2*math.pi/1440,.15,20.))

    def test_missing_sector_is_zero_not_maximum_range(self):
        rays=np.full(1440,np.nan);rays[721]=3.
        values,coverage=scan_to_sectors(rays,-math.pi,2*math.pi/1440,.15,20.)
        self.assertEqual(np.count_nonzero(coverage),1)
        self.assertTrue(np.all(values[coverage==0]==0))
        self.assertAlmostEqual(coverage[36],.05,places=6)
        self.assertEqual(scan_fault(rays,-math.pi,2*math.pi/1440,.15,20.),None)
        rays[:]=np.nan
        self.assertIn('no valid',scan_fault(rays,-math.pi,2*math.pi/1440,.15,20.))

    def test_complete_encoding_matches_frozen_and_reversed_geometry(self):
        rays=np.linspace(.5,20.,1440);rays[719]=.3
        old=frozen(rays,-math.pi,2*math.pi/1440,.15,20.)
        new=scan_to_sectors(rays,-math.pi,2*math.pi/1440,.15,20.)
        for a,b in zip(old,new):np.testing.assert_array_equal(a,b)
        reverse=scan_to_sectors(rays[::-1],math.pi-2*math.pi/1440,-2*math.pi/1440,.15,20.)
        for a,b in zip(new,reverse):np.testing.assert_array_equal(a,b)

    def test_metadata_boundary_and_nonfinite_state_are_rejected(self):
        rays=np.full(1440,5.)
        for value in (float('nan'),float('inf')):
            with self.assertRaises(ValueError):encode(rays,(value,0.),(0.,0.))
            with self.assertRaises(ValueError):encode(rays,(1.,0.),(value,0.))
        with self.assertRaises(ValueError):encode(rays,(1.,0.),(0.,0.),angle_increment=math.pi/1440)
        rays[:20]=[np.nan,np.inf,-np.inf,0.,.1,21.]+[5.]*14
        v,c=scan_to_sectors(rays,-math.pi,2*math.pi/1440,.15,20.)
        self.assertAlmostEqual(c[0],.7,places=6);self.assertEqual(v[0],1.)

    def test_training_bank_cannot_load_holdout(self):
        with self.assertRaisesRegex(ValueError,'Holdout'):
            MaskSequence(ROOT/'data/native/holdout_scans.npz',for_training=True)

    def test_measured_mask_training_and_inference_are_identical(self):
        sequence=MaskSequence(ROOT/'data/native/train_candidate_scans.npz',for_training=True)
        encoder=MaskedEncoder(sequence,71,0.)
        encoder.reset();encoder.start=float(sequence.stamps[0])
        geometry=sequence.metadata['geometry'];rays=np.linspace(.5,19.,1440)
        for i in (0,1,20,len(sequence.stamps)-1):
            elapsed=float(sequence.stamps[i]-sequence.stamps[0]);encoder.set_elapsed(elapsed)
            observed=np.where(sequence.masks[i],rays,np.nan)
            expected=encode(observed,(.7,-.3),(.2,-.1),**geometry)
            actual=encoder.encode(rays,(.7,-.3),(.2,-.1),CURRENT_PROJECT_3X_LIMITS)
            np.testing.assert_array_equal(actual,expected)
        state=copy.deepcopy(encoder.state_dict());encoder.reset();encoder.load_state_dict(state)
        np.testing.assert_array_equal(encoder.encode(rays,(.7,-.3),(.2,-.1),CURRENT_PROJECT_3X_LIMITS),actual)

    def test_original_checkpoint_is_never_accepted_as_v2(self):
        path=ROOT/'rl/checkpoints/jetbot_ppo_best_policy.pt'
        with self.assertRaisesRegex(ValueError,'V2'):
            load_candidate(path,EXPECTED_CHECKPOINT_SHA256)
        with self.assertRaisesRegex(ValueError,'SHA256'):
            load_candidate(path,'0'*64)

    def test_action_limits_match_current_case_wheel_constraints(self):
        lim=CURRENT_PROJECT_3X_LIMITS
        for forward in (-1.,0.,1.):
            for turn in (-1.,0.,1.):
                v,w=physical_action((forward,turn))
                self.assertLessEqual(v,lim['max_linear_m_s']);self.assertLessEqual(abs(w),lim['max_angular_rad_s'])
                for wheel in ((v-w*lim['wheel_base_m']/2)/lim['wheel_radius_m'],
                              (v+w*lim['wheel_base_m']/2)/lim['wheel_radius_m']):
                    self.assertLessEqual(abs(wheel),lim['max_wheel_rad_s'])

    def test_terminal_controller_requires_full_sectors_and_stops_at_goal(self):
        obs=encode(np.full(1440,5.),(.3,0.),(0.,0.))
        self.assertIsNotNone(goal_approach_action(obs,(.3,0.),.3))
        obs[72:144]=.05
        self.assertIsNone(goal_approach_action(obs,(.3,0.),.3))
        value,source=action_from_context(None,dict(goal_tolerance_m=.05),obs,(.04,0.),.04)
        self.assertEqual(value,[0.,0.]);self.assertEqual(source,'goal_tolerance_stop')


if __name__=='__main__':unittest.main()
