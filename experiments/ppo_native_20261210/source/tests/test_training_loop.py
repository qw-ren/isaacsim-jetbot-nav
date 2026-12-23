"""Exercise real PPO/resume/selection orchestration with an explicit toy fixture.

These are unit tests, not an Isaac simulation or reported model training. The
trainer's functions are loaded without launching SimulationApp; only its Env
is replaced. Temporary toy weights are deleted by TemporaryDirectory.
"""
import ast
from contextlib import redirect_stdout
import copy
import hashlib
import importlib.util
import io
import json
from pathlib import Path
import random
import sys
import tempfile
import types
import unittest
import numpy as np
import torch

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'rl/deployment'))
import native_scan_contract
from recorded_masks import MaskSequence,MaskedEncoder
from ppo_policy_core import EXPECTED_CHECKPOINT_SHA256,CURRENT_PROJECT_3X_LIMITS


class ToyFixtureEnv:
    """Four-step toy rollouts; deliberately no physics/localization claim."""
    def __init__(self, output, sequence, seed, probability):
        self.encoder=MaskedEncoder(sequence,seed,probability)
        self.clock=types.SimpleNamespace(seconds=0.)
    def reset(self,fixture):
        self.encoder.reset();self.i=0
        return self.observe()
    def observe(self):
        self.encoder.set_elapsed(self.i*.2)
        return self.encoder.encode(np.full(1440,5.),(.7,0.),(.1,0.),CURRENT_PROJECT_3X_LIMITS)
    def approach(self):return None
    def step(self,action):
        self.i+=1;self.clock.seconds+=.2
        status='goal_reached' if self.i>=4 else 'running'
        info=dict(status=status,episode_steps=self.i,minimum_clearance_m=1.,goal_distance_m=.01)
        return self.observe(),float(action[0]),self.i>=4,False,info
    def close(self):pass


def trainer_namespace(output,steps=32,resume=False):
    # Load the existing model class without importing the Isaac application.
    spec=importlib.util.spec_from_file_location('native_test_ppo_model',ROOT/'isaac/policy_source/ppo_model.py')
    mod=importlib.util.module_from_spec(spec);spec.loader.exec_module(mod)
    args=types.SimpleNamespace(seed=71,mask_bank=ROOT/'data/native/train_candidate_scans.npz',
        complete_probability=.5,init_policy=ROOT/'rl/checkpoints/jetbot_ppo_best_policy.pt',
        resume=resume,output=output,steps=steps,rollout_steps=32,smoke_only=False,evaluate_only=False)
    env=dict(__file__=str(ROOT/'isaac/train_native_ppo.py'),
        np=np,torch=torch,random=random,copy=copy,hashlib=hashlib,json=json,Path=Path,
        ROOT=ROOT/'isaac',args=args,MaskSequence=MaskSequence,MaskedEncoder=MaskedEncoder,
        native_scan_contract=native_scan_contract,CONTRACT_ID=native_scan_contract.CONTRACT_ID,
        file_sha256=native_scan_contract.file_sha256,EXPECTED_CHECKPOINT_SHA256=EXPECTED_CHECKPOINT_SHA256,
        ActorCritic=mod.ActorCritic,NativeMaskEnv=ToyFixtureEnv,DT=.2,RANGE_GUARD_M=.4,
        MAX_EPISODE_S=1.,LIMITS=CURRENT_PROJECT_3X_LIMITS,
        new_layout_sets=lambda:([dict(id='toy_train')],[dict(id='toy_dev')]),
        translate_fixture=lambda f,rng:copy.deepcopy(f))
    tree=ast.parse((ROOT/'isaac/train_native_ppo.py').read_text(encoding='utf-8'))
    wanted={'atomic_json','load_model','gae_update','evaluate','development_evaluation','score','main'}
    body=[node for node in tree.body if isinstance(node,ast.FunctionDef) and node.name in wanted]
    exec(compile(ast.Module(body=body,type_ignores=[]),str(ROOT/'isaac/train_native_ppo.py'),'exec'),env)
    return env


class TrainingLoopTests(unittest.TestCase):
    def test_real_optimizer_checkpoint_and_resume_orchestration(self):
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)
            env=trainer_namespace(path)
            with redirect_stdout(io.StringIO()):env['main']()
            first=json.loads((path/'FINAL.json').read_text())
            self.assertEqual(first['ppo_steps'],32)
            self.assertGreater(first['masked_actor_steps'],0)
            payload=torch.load(path/'last_native_policy.pt',weights_only=True)
            native_scan_contract.validate_candidate_payload(payload)
            loaded,_=native_scan_contract.load_candidate(path/'last_native_policy.pt',first['models']['last_native_policy.pt'])
            self.assertIsInstance(loaded,torch.nn.Module)
            before={k:v.clone() for k,v in payload['model'].items()}
            env=trainer_namespace(path,steps=64,resume=True)
            with redirect_stdout(io.StringIO()):env['main']()
            final=json.loads((path/'FINAL.json').read_text())
            self.assertEqual(final['ppo_steps'],64)
            after=torch.load(path/'last_native_policy.pt',weights_only=True)['model']
            self.assertTrue(any(not torch.equal(before[k],after[k]) for k in before if k.startswith('actor.')))
            history=json.loads((path/'HISTORY.json').read_text())
            self.assertEqual([h['steps'] for h in history],[32,64])

    def test_development_does_not_consume_training_mask_rng(self):
        with tempfile.TemporaryDirectory() as directory:
            env=trainer_namespace(Path(directory));sequence=MaskSequence(env['args'].mask_bank,for_training=True)
            toy=ToyFixtureEnv(Path(directory),sequence,71,.5);toy.reset({})
            state=copy.deepcopy(toy.encoder.state_dict())
            model,_=env['load_model'](env['args'].init_policy)
            env['development_evaluation'](toy,model,[dict(id='toy_dev')],torch.device('cpu'))
            self.assertEqual(state,toy.encoder.state_dict())
            self.assertEqual(toy.encoder.complete_probability,.5)


if __name__=='__main__':unittest.main()
