"""D435 observer planning through the real Plan F geometry and inert executors."""
import copy
import hashlib
import io
import json
from types import SimpleNamespace
import unittest
from unittest.mock import patch
import numpy as np
from agent.tests import test_battery_pick_plan as fixtures
from agent.tests.test_execution_policy import policy
from agent.grasp_scene import save_frame,D435_CALIBRATION
from agent.storage import atomic_json
from agent.battery_production import review_plan
from agent.battery_execution import prepare_step
from agent.gripper_open import OpenThenApproachStep
from agent.pick_execution import ApproachTrajectoryStep


class DemodayObserverTests(unittest.TestCase):
    def setUp(self):
        fixtures.BatteryPickPlanTests.setUp(self)
        self.store.state['battery_task_settings']={'vision_mode':'plan_f','pickup_flow':'demoday'}
        self.store.state['battery_flow']={'clearance_mm':50.}
        self.tools.vision_mode='plan_f';self.tools.pick_setup=self.setup
        self.tools._pick_model=self.model
        p=policy()
        self.tools.backends=SimpleNamespace(policies={'coarse':p['coarse']})
        frame=copy.deepcopy(self.frame);frame['camera_id']=np.array('d435');frame['id']=np.array('b'*32)
        blob=io.BytesIO();np.savez(blob,**frame)
        self.head=save_frame(self.store,blob.getvalue(),source='fixture',camera='d435',
            calibration_sha256=hashlib.sha256(D435_CALIBRATION.read_bytes()).hexdigest())['observation_id']
        evidence=dict(status='localized',camera='d435',observation_id=self.head,
            location=dict(surface_base_mm=[500,-250,750],surface_bounds_p90_base_mm=[[460,-290,690],[540,-210,810]]))
        atomic_json(self.store.path/'head.json',evidence)
        self.store.state['battery_observations'][self.head]='head.json'
        self.store.state['latest_battery_observations']['d435']=self.head
        self.store.state['mission'].update(stage='HEAD_LOCALIZED',plan=None)

    def test_observer_uses_plan_f_approach_review_execution_and_arrival(self):
        with patch('agent.grasp_tools.plan_coarse',side_effect=AssertionError('Legacy coarse planner used')):
            result=self.tools.execute('plan_coarse_alignment',{'observation_id':self.head},'observer')
        self.assertTrue(result['ok'],result)
        plan=self.store.state['mission']['plan']
        self.assertEqual(plan['purpose'],'demoday_observer')
        self.assertEqual(self.store.state['mission']['stage'],'PICK_APPROACH_PLANNED')
        self.assertEqual(plan['motion_scope'],'approach')
        proof=review_plan('execute_battery_approach',plan,environment_clear=True)
        self.assertTrue(proof['ik_checked'] and proof['collision_free'],proof)
        plan.update({k:True for k in ['executable','ik_checked','collision_checked','collision_free','environment_collision_checked']})
        p=policy()
        controller=SimpleNamespace(motion_valid=lambda token:True,clock=lambda:1.,
            snapshot=lambda:{},models={'right':self.model},
            config={'arms':{'right':{'gripper_limits_raw':[-3.14,0.],'gripper_open_raw':-3.14}}})
        with patch('agent.battery_execution.CoarseAlignmentStep',side_effect=AssertionError('Legacy arrival used')):
            step=prepare_step('execute_battery_approach',plan,controller,'owned',
                policies={'pick':p['pick']},pick_setup=self.setup,preflight=lambda *args:True)
        self.assertIsInstance(step,OpenThenApproachStep)
        self.assertIsInstance(step.approach,ApproachTrajectoryStep)
        self.assertEqual(step.monitor.arrival_mode,'reference_settled')
        self.assertEqual(step.monitor.arm_policy['tolerance'],[10.,10.,10.,3.,3.,3.])
        np.testing.assert_allclose(plan['lift_rad'],self.lift)
        self.tools.config.motion_enabled=True
        self.tools._save_pick_plan(plan)
        self.tools.backends.available=lambda operation:True
        self.tools.backends.invoke=lambda operation,payload,request_id:dict(status='completed',
            execution_id=request_id,data=dict(arrival_mode='reference_settled',reference_settled=True,
            new_observation_required=True,return_trace_rad=[self.q.tolist()]))
        result=self.tools.execute('execute_battery_approach',{'plan_id':plan['plan_id']},'observer-move')
        self.assertTrue(result['ok'],result)
        self.assertEqual(self.store.state['mission']['stage'],'PICK_AT_PREGRASP')


if __name__=='__main__':unittest.main()
