import unittest
from jetbot_semantic_nav.grounding_execution import permitted


class ExecutionTests(unittest.TestCase):
    def test_scoped_simulation_execution(self):
        runtime = dict(simulation_only=True, operator_enabled=True)
        config = dict(backend='pretrained_chinese_encoder', simulation_execution=dict(
            enabled=True, commands={'到第二排货架旁的托盘': 'target'}))
        self.assertTrue(permitted(runtime, config, '到第二排货架旁的托盘', 'target'))
        self.assertFalse(permitted(runtime, config, '到第二排货架旁的托盘', 'other'))
        self.assertFalse(permitted(runtime, config, '去别的地方', 'target'))
        self.assertFalse(permitted(dict(runtime, simulation_only=False), config, '到第二排货架旁的托盘'))
        self.assertFalse(permitted(dict(runtime, operator_enabled=False), config, '到第二排货架旁的托盘'))
        self.assertFalse(permitted(runtime, dict(backend='pretrained_chinese_encoder'), '到第二排货架旁的托盘'))


class VisualPreviewTrialTests(unittest.TestCase):
    def fixture(self):
        runtime=dict(simulation_only=True,operator_enabled=True)
        semantic=dict(mode='vision',object_geometry='measured_point',object_grounding=dict(backend='pretrained_chinese_encoder',preview_trial=dict(enabled=True,commands=['到最近的箱子'],max_age_sim_s=5.)))
        request=dict(text='到最近的箱子',dry_run=False,preview_task_id='preview1')
        preview=dict(state='DRY_RUN_COMPLETE',disarmed=True,finished_stamp=10.,request=dict(task_id='preview1',text='到最近的箱子',dry_run=True),selected_object=dict(source='vision',geometry='measured_point',class_name='box',object_id='vision-map:session:2'),grounding=dict(object_id='vision-map:session:2'),goal=[2.,3.,0.])
        return runtime,semantic,request,preview

    def test_same_session_exact_box_and_short_lived_preview(self):
        from jetbot_semantic_nav.grounding_execution import preview_trial_target
        r,s,q,p=self.fixture();self.assertEqual(preview_trial_target(r,s,q,p,11.),'vision-map:session:2')
        self.assertIsNone(preview_trial_target(r,s,q,p,15.01));self.assertIsNone(preview_trial_target(r,s,q,p,9.))

    def test_disabled_real_robot_or_oracle_cannot_use_preview_trial(self):
        from jetbot_semantic_nav.grounding_execution import preview_trial_target
        r,s,q,p=self.fixture();self.assertIsNone(preview_trial_target(dict(r,simulation_only=False),s,q,p,11.))
        self.assertIsNone(preview_trial_target(dict(r,operator_enabled=False),s,q,p,11.))
        self.assertIsNone(preview_trial_target(r,dict(s,mode='ground_truth_oracle'),q,p,11.))
        s['object_grounding']['preview_trial']['enabled']=False;self.assertIsNone(preview_trial_target(r,s,q,p,11.))

    def test_text_case_reference_and_selected_id_must_match(self):
        from jetbot_semantic_nav.grounding_execution import preview_trial_target
        r,s,q,p=self.fixture();self.assertIsNone(preview_trial_target(r,s,dict(q,text='到最近的托盘'),p,11.))
        self.assertIsNone(preview_trial_target(r,s,dict(q,preview_task_id='other'),p,11.))
        p['grounding']['object_id']='vision-map:other:2';self.assertIsNone(preview_trial_target(r,s,q,p,11.))

    def test_unsafe_preview_and_nonbox_are_not_execution_permission(self):
        from jetbot_semantic_nav.grounding_execution import preview_trial_target
        r,s,q,p=self.fixture()
        for patch in [dict(state='UNREACHABLE'),dict(disarmed=False),dict(goal=[float('nan'),3.,0.])]:self.assertIsNone(preview_trial_target(r,s,q,dict(p,**patch),11.))
        p['selected_object']['class_name']='pallet';self.assertIsNone(preview_trial_target(r,s,q,p,11.))
