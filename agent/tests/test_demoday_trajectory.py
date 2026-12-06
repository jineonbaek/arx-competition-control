"""Retained-reference binding with the failed run's measured J6 gap; no robot IO."""
import copy
import unittest
from types import SimpleNamespace
import numpy as np
from agent.demoday_trajectory import prepare_trajectory


class DemoDayTrajectoryTests(unittest.TestCase):
    def setUp(self):
        self.actual=np.radians([27.7255,15.8572,37.124,-19.7259,26.7419,-4.8413])
        self.held=np.radians([27.6566,16.0509,37.3061,-18.6626,27.8319,-1.1186])
        self.driver=dict(driver_instance='driver',command_epoch=7,joint_reference_rad=self.held.tolist())
        self.plan=dict(interpolation='segment_quintic_scalar',time_from_start_s=[0.,2.],
            joint_waypoints_rad=[self.actual.tolist(),(self.actual+.01).tolist()])
        self.checks=[];self.clear=True;self.events=[]
        self.model=SimpleNamespace(reach=1.,check=self.check,
            wrist_transform=lambda q,h:np.eye(4))
        self.ctrl=SimpleNamespace(adapter=SimpleNamespace(trajectory_status=lambda side:copy.deepcopy(self.driver)),
            models={'right':self.model},config={'arms':{'right':dict(
                joint_limits_deg=[[-180,180]]*6,trajectory_policy=dict(tracking_tolerance_deg=10.))}},
            snapshot=lambda:dict(arms={'right':dict(joints=self.actual.tolist())},body=dict(height=5.324)))
        self.timing=dict(joint_speed_deg_s=[5.]*6,joint_acceleration_deg_s2=[12.]*6,
            tcp_speed_mm_s=20.,tcp_acceleration_mm_s2=40.)

    def check(self,a,b,h):
        self.checks.append((a,b,h));return dict(clear=self.clear)

    def prepare(self):
        return prepare_trajectory(self.ctrl,self.plan,timing_limits=self.timing,tcp=np.eye(4),
            record=self.events.append)

    def test_failed_run_gap_is_bound_without_resetting_held_reference_or_speeding_up(self):
        original=copy.deepcopy(self.plan)
        plan,driver=self.prepare()
        np.testing.assert_allclose(plan['joint_waypoints_rad'][0],self.held)
        np.testing.assert_allclose(np.diff(plan['joint_waypoints_rad'],axis=0),np.diff(original['joint_waypoints_rad'],axis=0))
        self.assertEqual(plan['reference_policy'],'demoday_tracking')
        self.assertGreaterEqual(plan['time_from_start_s'][-1],2.)
        self.assertEqual(driver,self.driver)
        self.assertEqual(self.plan,original)
        self.assertEqual(len(self.checks),2)
        self.assertAlmostEqual(self.events[0]['offset_deg'][5],3.7227,places=4)

    def test_excessive_deflection_or_shifted_collision_never_returns_a_plan(self):
        self.held[5]=self.actual[5]+np.radians(10.1)
        self.driver['joint_reference_rad']=self.held.tolist()
        with self.assertRaises(ValueError):self.prepare()
        self.driver['joint_reference_rad']=self.actual.tolist();self.clear=False
        with self.assertRaisesRegex(ValueError,'sweep'):self.prepare()

    def test_adjusted_path_still_respects_joint_limits(self):
        self.ctrl.config['arms']['right']['joint_limits_deg'][5]=[-5.,-2.]
        with self.assertRaises(ValueError):self.prepare()

    def test_execution_assembly_opts_in_only_for_demoday(self):
        from web.tests.test_battery_step_preparation import PreparationTests
        from agent.battery_execution import prepare_step
        f=PreparationTests();f.setUp()
        f.plan['start_joints_rad'][0]-=.001
        f.plan['approach']['start_rad']=f.plan['start_joints_rad'][:]
        args=dict(policies=f.policies,pick_setup=f.setup,preflight=f.preflight)
        ordinary=prepare_step('execute_battery_approach',f.plan,f.c,f.f.token,**args)
        demo=prepare_step('execute_battery_approach',f.plan,f.c,f.f.token,demoday=True,**args)
        self.assertIsNone(ordinary.approach.prepare_trajectory)
        self.assertTrue(callable(demo.approach.prepare_trajectory))
        self.assertEqual(f.f.adapter.calls,[])
