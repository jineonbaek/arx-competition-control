"""Competition scheduling and ownership with inert modules and fake robot IO."""
import math
import tempfile
import threading
import time
import unittest
from pathlib import Path
from unittest.mock import Mock

from test_control import Controller, FakeAdapter, configured, Rejected
from competition_task import CompetitionTask, STAGES
from control import LEFT_HOLD_2_JOINTS_DEG, RIGHT_AVOIDANCE_JOINTS_DEG
from competition_modules import GraspModule, CarryReceiptModule, QwenRecovery
from battery_task import BatteryTask


class Module:
    stop_preposition_lift = GraspModule.stop_preposition_lift

    def __init__(self, trace, name, status='completed'):
        self.trace, self.name, self.status = trace, name, status
        self.recoveries = {}
        self.can_resume = True
        self.stop_fails = False
        self.on_start = lambda context: None

    def start(self, context):
        self.trace.append(('start', self.name, context['request_id'], context['token']))
        self.on_start(context)
        return dict(status=self.status, reason='fixture failure')

    def inspect(self, context):
        self.trace.append(('inspect', self.name, context['request_id'], context['token']))
        return dict(status=self.status, can_resume=self.can_resume, reason='fixture state')

    def stop(self, context):
        if self.stop_fails: raise ValueError('stop fixture failed')
        self.status = 'stopped'
        return dict(stopped=True)

    def resume(self, context):
        self.trace.append(('resume', self.name, context['request_id'], context['token']))
        self.status = 'completed'
        return dict(status='completed')


class CompetitionTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.adapter = FakeAdapter()
        self.controller = Controller(configured(), self.adapter)
        self.controller.update_body(5., [0.]*4, 0., 0., 0.)
        for side in ('left', 'right'):
            self.controller.update_arm(side, [0.]*6, -1., [0.]*6)
        original_arm = self.adapter.arm
        def arm(side, joints, gripper, tcp, mode, **kwargs):
            original_arm(side, joints, gripper, tcp, mode, **kwargs)
            self.controller.update_arm(side, list(joints), gripper, list(tcp))
        self.adapter.arm = arm
        self.trace = []
        self.modules = {key:Module(self.trace, key) for key, _ in STAGES}
        self.modules['navigate_place'].navigation = True
        self.recovery = Mock()
        self.recovery.decide.return_value = dict(name='stop', reason='不能确定恢复方式')
        self.task = CompetitionTask(self.controller, self.temp.name, modules=self.modules, recovery=self.recovery)
        self.addCleanup(self.task.close)

    def action(self, action, request=None):
        body = dict(action=action, request_id=request or action+str(time.monotonic_ns()))
        if action != 'stop':
            body.update(expected_epoch=self.controller.command_epoch, environment_clear=True)
        return self.task.action('browser', body)

    def wait(self, status):
        deadline = time.monotonic()+3
        while time.monotonic() < deadline:
            view = self.task.snapshot()
            if view['status'] == status and (status in ('running','recovering') or not self.task.active['worker'].is_alive()):
                return view
            time.sleep(.01)
        self.fail(str(self.task.snapshot()))

    def test_fixed_sequence_keeps_one_owner_and_normal_path_never_calls_model(self):
        self.assertEqual(self.adapter.calls, [])
        self.action('start')
        view = self.wait('completed')
        starts = [row for row in self.trace if row[0] == 'start']
        self.assertEqual([r[1] for r in starts], [k for k, _ in STAGES])
        self.assertIs(starts[1][3], starts[2][3])
        self.assertIsNone(starts[3][3])
        self.assertIsNotNone(starts[4][3])
        self.assertTrue(all(t['status']=='completed' for t in view['tasks']))
        self.assertFalse(self.controller.snapshot()['motion_reserved'])
        self.assertFalse(view['control_owned'])
        self.recovery.decide.assert_not_called()
        fixed = [call for call in self.adapter.calls if call[0]=='arm']
        self.assertEqual(len(fixed), 2)
        self.assertEqual(fixed[0][1][1], [math.radians(value) for value in LEFT_HOLD_2_JOINTS_DEG])
        self.assertEqual(fixed[0][1][2], 0)
        self.assertEqual(fixed[1][1][1], [math.radians(value) for value in RIGHT_AVOIDANCE_JOINTS_DEG])
        self.assertEqual(fixed[1][1][2], -1.)

    def test_lowering_starts_after_carry_and_does_not_wait_before_navigation(self):
        self.modules['carry'].status='running'
        self.modules['navigate_place'].status='running'
        self.action('start')
        deadline=time.monotonic()+2
        while not any(row[:2]==('start','carry') for row in self.trace) and time.monotonic()<deadline:
            time.sleep(.01)
        self.assertNotIn(('lift',(0.,)),self.adapter.calls)
        def check_navigation(context):
            self.assertIn(('lift',(0.,)),self.adapter.calls)
            self.assertEqual(self.controller.snapshot()['body']['height'],5.)
        self.modules['navigate_place'].on_start=check_navigation
        self.modules['carry'].status='completed'
        deadline=time.monotonic()+2
        while not any(row[:2]==('start','navigate_place') for row in self.trace) and time.monotonic()<deadline:
            time.sleep(.01)
        self.assertTrue(any(row[:2]==('start','navigate_place') for row in self.trace))
        self.assertEqual(self.adapter.calls.count(('lift',(0.,))),1)
        self.action('stop');self.wait('paused')
        self.assertIn(('lift',(5.,)),self.adapter.calls)
        self.action('continue');self.wait('completed')
        self.assertEqual(self.adapter.calls.count(('lift',(0.,))),1)

    def test_demoday_leaves_right_arm_at_current_pose_without_avoidance_check(self):
        original_snapshot=self.controller.snapshot
        initial_right=original_snapshot()['arms']['right']['joints']
        def snapshot():
            value=original_snapshot()
            value.pop('right_avoidance_preset')
            return value
        self.controller.snapshot=snapshot
        self.task.action('browser',dict(action='start',request_id='demoday-no-right-preset',
            expected_epoch=self.controller.command_epoch,environment_clear=True,mode='demoday'))
        self.wait('completed')
        arms=[call for call in self.adapter.calls if call[0]=='arm']
        self.assertEqual(len(arms),1)
        self.assertEqual(arms[0][1][1],[math.radians(value) for value in LEFT_HOLD_2_JOINTS_DEG])
        self.assertEqual(original_snapshot()['arms']['right']['joints'],initial_right)
        events=[row['event'] for row in self.task.active['logs']]
        self.assertIn('left_hold_ready',events)
        self.assertNotIn('right_avoidance_requested',events)
        self.assertNotIn('right_avoidance_ready',events)
        self.assertEqual([row[1] for row in self.trace if row[0]=='start'],[key for key,_ in STAGES])

    def test_failed_carry_never_requests_lowering(self):
        self.modules['carry'].status='failed'
        self.action('start');self.wait('needs_attention')
        self.assertNotIn(('lift',(0.,)),self.adapter.calls)
        self.assertFalse(any(row[:2]==('start','navigate_place') for row in self.trace))

    def test_map_start_prewarms_grasp_while_navigation_is_running(self):
        battery=Mock();battery.lock=threading.RLock();battery.task_settings={'lift_target_rad':5.52}
        self.task.register('pick',GraspModule(battery))
        self.modules['navigate_pick'].navigation=True
        self.modules['navigate_pick'].status='running'
        self.action('start')
        deadline=time.monotonic()+2
        while not battery.prewarm.called and time.monotonic()<deadline:time.sleep(.01)
        battery.prewarm.assert_called_once()
        battery.start_owned.assert_not_called()
        while ('lift',(5.52,)) not in self.adapter.calls and time.monotonic()<deadline:time.sleep(.01)
        self.assertIn(('lift',(5.52,)),self.adapter.calls)
        while not any(row[:2]==('start','navigate_pick') for row in self.trace) and time.monotonic()<deadline:time.sleep(.01)
        arm_indices = [i for i, call in enumerate(self.adapter.calls) if call[0]=='arm']
        lift_index = self.adapter.calls.index(('lift',(5.52,)))
        self.assertTrue(arm_indices and lift_index < min(arm_indices))
        self.assertEqual(self.adapter.calls.count(('lift',(5.52,))),1)
        self.assertEqual(self.task.active['competition_token'].prestarted_lift_target, 5.52)
        self.action('stop');self.wait('paused')
        battery.discard_prewarm.assert_called()
        self.assertIn(('lift',(5.0,)),self.adapter.calls)

    def test_lift_starts_during_arm_preparation_and_stop_cleans_it_up(self):
        battery=Mock();battery.lock=threading.RLock();battery.task_settings={'lift_target_rad':5.52}
        self.task.register('pick',GraspModule(battery))
        self.modules['navigate_pick'].navigation=True
        self.modules['navigate_pick'].status='running'
        # Acknowledge arm dispatch without moving the simulated joints: the
        # lift must already be ascending while both presets are still pending.
        self.adapter.arm=lambda *args,**kwargs:self.adapter.calls.append(('arm',args))
        self.action('start')
        deadline=time.monotonic()+2.
        while len([c for c in self.adapter.calls if c[0]=='arm'])<2 and time.monotonic()<deadline:time.sleep(.01)
        self.assertEqual(self.adapter.calls.count(('lift',(5.52,))),1)
        self.assertFalse(any(row[:2]==('start','navigate_pick') for row in self.trace))
        self.assertFalse(self.controller.snapshot()['left_fixed_hold2']['arrived'])
        self.action('stop');self.wait('paused')
        self.assertIn(('lift',(5.0,)),self.adapter.calls)
        self.assertFalse(self.controller.snapshot()['motion_reserved'])
        self.assertFalse(self.task.snapshot()['control_owned'])

    def test_pick_start_failure_stops_prepositioned_lift_before_releasing_control(self):
        battery=Mock();battery.lock=threading.RLock();battery.task_settings={'lift_target_rad':5.52}
        battery.start_owned.side_effect=ValueError('fixture start failure')
        self.task.register('pick',GraspModule(battery))
        self.modules['navigate_pick'].navigation=True
        self.action('start');self.wait('needs_attention')
        self.assertIn(('lift',(5.52,)),self.adapter.calls)
        self.assertIn(('lift',(5.0,)),self.adapter.calls)
        self.assertFalse(self.controller.snapshot()['motion_reserved'])
        self.assertFalse(self.task.snapshot()['control_owned'])

    def test_missing_navigation_is_not_faked_and_releases_control(self):
        self.task.modules.pop('navigate_pick')
        self.action('start')
        view = self.wait('needs_attention')
        self.assertIn('能力未接入', view['reason'])
        self.assertFalse(view['control_owned'])
        self.assertEqual(self.trace, [])
        self.assertEqual(self.adapter.calls, [])

    def test_other_task_ownership_is_not_reported_as_manual_available(self):
        token=self.controller.reserve_motion(self.controller.command_epoch)
        try:
            view=self.task.snapshot()
            self.assertFalse(view['manual_available'])
            self.assertFalse(view['can_start'])
            self.assertFalse(view['control_owned'])
        finally:self.controller.release_motion(token)

    def test_stop_resume_checks_same_request_and_never_restarts_completed_actions(self):
        module = self.modules['navigate_place']
        module.status = 'running'
        self.action('start')
        deadline = time.monotonic()+2
        while not any(r[:2]==('start','navigate_place') for r in self.trace) and time.monotonic()<deadline: time.sleep(.01)
        self.action('stop')
        paused = self.wait('paused')
        self.assertEqual([t['status'] for t in paused['tasks'][:3]], ['completed']*3)
        self.assertFalse(paused['control_owned'])
        self.assertFalse(self.controller.snapshot()['motion_reserved'])
        self.action('continue')
        self.wait('completed')
        self.assertEqual([r[1] for r in self.trace if r[0]=='start'], [k for k, _ in STAGES])
        resume = next(r for r in self.trace if r[0]=='resume')
        start = next(r for r in self.trace if r[:2]==('start','navigate_place'))
        self.assertEqual(resume[2], start[2])
        self.assertIsNone(resume[3])
        self.assertTrue(any(r[:2]==('inspect','navigate_place') for r in self.trace))

    def test_completed_receipt_racing_stop_is_preserved(self):
        self.modules['navigate_pick'].on_start = lambda c:c['cancelled'].set()
        self.action('start')
        view = self.wait('paused')
        self.assertEqual(view['tasks'][0]['status'], 'completed')
        self.action('continue')
        self.wait('completed')
        self.assertEqual(sum(r[:2]==('start','navigate_pick') for r in self.trace), 1)

    def test_unknown_state_after_manual_changes_does_not_replay(self):
        module = self.modules['navigate_pick'];module.status='running'
        self.action('start');self.wait('running');self.action('stop');self.wait('paused')
        module.status='unknown';module.can_resume=False
        self.action('continue')
        self.wait('needs_attention')
        self.assertEqual(sum(r[:2]==('start','navigate_pick') for r in self.trace), 1)
        self.assertFalse(any(r[0]=='resume' for r in self.trace))

    def test_model_selects_only_registered_recovery_then_checks_original_receipt(self):
        original = self.modules['navigate_pick'];original.status='failed'
        recovery = Module(self.trace, 'recover_navigation')
        recovery.on_start=lambda c:setattr(original, 'status', 'completed')
        original.recoveries={'recover_navigation':recovery}
        self.recovery.decide.return_value=dict(name='recover_navigation',reason='已有恢复能力')
        self.action('start');self.wait('completed')
        self.recovery.decide.assert_called_once()
        self.assertIn('recover_navigation', [r[1] for r in self.trace if r[0]=='start'])
        self.assertEqual(sum(r[:2]==('start','navigate_pick') for r in self.trace), 1)
        self.assertFalse(self.controller.snapshot()['motion_reserved'])

    def test_unregistered_model_choice_cannot_dispatch_any_recovery(self):
        self.modules['navigate_pick'].status='failed'
        self.recovery.decide.return_value=dict(name='invented_motion',reason='invalid')
        self.action('start');self.wait('needs_attention')
        self.assertEqual([r[1] for r in self.trace if r[0]=='start'], ['navigate_pick'])
        self.assertFalse(self.controller.snapshot()['motion_reserved'])

    def test_controller_fault_still_allows_read_only_model_analysis(self):
        module=self.modules['navigate_pick'];module.status='failed'
        module.on_start=lambda c:self.controller.interrupt_motion(c['token'])
        self.action('start');self.wait('needs_attention')
        self.recovery.decide.assert_called_once()
        self.assertTrue(self.recovery.decide.call_args.args[0]['robot']['motion_interrupted'])
        self.assertFalse(self.controller.snapshot()['motion_reserved'])

    def test_stop_during_model_call_discards_late_answer(self):
        self.modules['navigate_pick'].status='failed'
        recovery = Module(self.trace,'recover_late')
        self.modules['navigate_pick'].recoveries={'recover_late':recovery}
        entered, release = threading.Event(), threading.Event()
        def decide(*args):
            entered.set();release.wait(3)
            return dict(name='recover_late',reason='late')
        self.recovery.decide.side_effect=decide
        self.action('start');self.assertTrue(entered.wait(2))
        self.action('stop');self.wait('paused')
        self.assertFalse(self.controller.snapshot()['motion_reserved'])
        release.set();time.sleep(.05)
        self.assertFalse(any(r[:2]==('start','recover_late') for r in self.trace))

    def test_failed_stop_is_explicit_and_retry_stop_returns_manual_control(self):
        module=self.modules['navigate_pick'];module.status='failed';module.stop_fails=True
        self.action('start');view=self.wait('needs_attention')
        self.assertTrue(view['control_owned'])
        self.assertIn('控制权待清理',view['reason'])
        module.stop_fails=False
        self.action('stop');view=self.wait('paused')
        self.assertFalse(view['control_owned'])
        self.assertFalse(self.controller.snapshot()['motion_reserved'])

    def test_duplicate_start_single_dispatch_and_shared_browser_stop(self):
        module=self.modules['navigate_pick'];module.status='running'
        body=dict(action='start',request_id='one',expected_epoch=0,environment_clear=True)
        first=self.task.action('A',body);again=self.task.action('A',body)
        self.assertEqual(first['run_id'],again['run_id'])
        with self.assertRaises(Rejected):self.task.action('A',dict(body,action='continue'))
        self.task.action('B',dict(action='stop',request_id='cross-session'))
        self.wait('paused')
        self.assertLessEqual(sum(r[0]=='start' for r in self.trace),1)

    def test_new_controller_instance_does_not_resume_saved_run(self):
        self.action('start');self.wait('completed')
        calls = list(self.adapter.calls)
        restored=CompetitionTask(self.controller,self.temp.name)
        self.assertEqual(restored.snapshot()['status'],'idle')
        self.assertEqual(self.adapter.calls,calls)

    def test_borrowed_grasp_keeps_parent_token_and_details_until_parent_finishes(self):
        class Flow:
            def run(self):return dict(status='completed')
        factory=lambda *args:Flow();factory.task_settings={'lift_target_rad':5.52}
        task=BatteryTask(Path(self.temp.name)/'grasp',self.controller,factory)
        self.addCleanup(task.close)
        carry=self.modules['carry'];carry.status='running'
        self.task.register('pick',GraspModule(task))
        self.action('start')
        deadline=time.monotonic()+2
        while self.task.snapshot()['phase']!='carry' and time.monotonic()<deadline:time.sleep(.01)
        self.assertEqual(task.snapshot('viewer')['status'],'completed')
        self.assertIsNotNone(task.result()['run_id'])
        self.assertTrue(self.controller.snapshot()['motion_reserved'])
        self.action('stop');self.wait('paused')
        self.assertFalse(self.controller.snapshot()['motion_reserved'])

    def test_grasp_stop_preserves_gripper_and_never_homes_or_powers_off(self):
        class Flow:
            def __init__(self,store):self.store=store
            def run(self):
                while not self.store.cancelled:time.sleep(.01)
                return dict(status='cancelled')
        factory=lambda store,*args:Flow(store);factory.task_settings={'lift_target_rad':5.52}
        battery=BatteryTask(Path(self.temp.name)/'grasp',self.controller,factory)
        self.addCleanup(battery.close)
        self.task.register('pick',GraspModule(battery))
        self.action('start')
        deadline=time.monotonic()+2
        while not battery.active and time.monotonic()<deadline:time.sleep(.01)
        self.action('stop');self.wait('paused')
        self.assertFalse(self.controller.snapshot()['motion_reserved'])
        for name, args in self.adapter.calls:
            if name=='arm' and args[1] != [math.radians(value) for value in LEFT_HOLD_2_JOINTS_DEG]:
                self.assertEqual(args[2], 0 if args[0]=='left' else -1.)
            self.assertNotEqual(name,'mode')


class RecoveryModelTests(unittest.TestCase):
    def test_grasp_stop_retry_releases_only_after_ack_and_fresh_rest(self):
        from concurrent.futures import Future
        from types import SimpleNamespace
        from unittest.mock import patch

        now = 100.
        adapter = FakeAdapter()
        adapter.pending_arm_stops = {}
        driver = dict(driver_instance='right-test', command_epoch=1, status='failed',
                      ready=True, enabled=True, manual_joint_active=False,
                      reference_from_trajectory=False)
        adapter.trajectory_status = lambda side: dict(driver)
        accepted = False
        advancing = False

        def stop(side):
            driver['command_epoch'] += 1
            future = Future()
            future.set_result(SimpleNamespace(success=accepted))
            adapter.pending_arm_stops[side] = future

        adapter.arm_stop = stop
        config = configured()
        for side in ('right', 'left'):
            config['arms'][side]['stop_service'] = '/test/' + side
        controller = Controller(config, adapter, lambda: now)

        def sample(delay=0.):
            nonlocal now
            now += delay
            controller.update_body(5., [0.] * 4, 0., 0., 0.)
            controller.update_arm('left', [0.] * 6, -1., [0.] * 6)
            if advancing or delay == 0.:
                controller.update_arm('right', [0.] * 6, -1., [0.] * 6)

        sample()
        token = controller.reserve_motion(controller.command_epoch)
        controller.begin_contact_stop(token)
        controller.interrupt_motion(token)
        battery = SimpleNamespace(lock=threading.RLock())
        grasp = GraspModule(battery)
        worker = threading.Thread()
        worker.start()
        worker.join()
        with tempfile.TemporaryDirectory() as folder, patch('control.time.sleep', side_effect=sample):
            grasp.runs['pick'] = dict(store=SimpleNamespace(path=Path(folder)), runner=None, worker=worker)
            context = dict(request_id='pick', controller=controller, token=token)
            with self.assertRaises(Rejected):
                grasp.stop(context)
            with self.assertRaises(Rejected):
                controller.release_motion(token)
            accepted = True
            with self.assertRaises(Rejected):
                grasp.stop(context)
            with self.assertRaises(Rejected):
                controller.release_motion(token)
            advancing = True
            sample()
            self.assertEqual(grasp.stop(context), dict(stopped=True))
            controller.release_motion(token)
            self.assertFalse(controller.snapshot()['motion_reserved'])

    def test_demoday_grasp_adapter_selects_dedicated_flow_and_prepositions_552(self):
        battery=Mock();battery.lock=threading.RLock();battery.task_settings={'lift_target_rad':12.52}
        grasp=GraspModule(battery);controller=Mock()
        grasp.preposition_lift(controller,'lease',mode='demoday')
        controller.submit_competition_lift.assert_called_once_with({'type':'lift','target':5.52},'lease')
        grasp.start(dict(request_id='demo-pick',cancelled=threading.Event(),token='lease',
                         environment_clear=True,competition_mode='demoday'))
        battery.start_owned.assert_called_once_with('lease',True,demoday=True)

    def test_carry_is_same_run_receipt_only_and_never_sends_another_movement(self):
        import types
        battery=Mock();battery.lock=threading.RLock()
        store=types.SimpleNamespace(state={'mission':{'stage':'CARRY_READY'}})
        grasp=GraspModule(battery)
        grasp.runs['competition-x:pick']=dict(store=store,flow={'status':'completed'},run_id='grasp-x')
        carry=CarryReceiptModule(grasp)
        self.assertEqual(carry.start({'run_id':'competition-x'})['status'],'completed')
        self.assertEqual(carry.start({'run_id':'competition-other'})['status'],'failed')
        store.state['mission'].clear()
        self.assertEqual(carry.start({'run_id':'competition-x'})['status'],'failed')
        battery.start_owned.assert_not_called()

    def test_qwen_is_only_a_registered_task_selector(self):
        advisor=QwenRecovery(Mock())
        advisor.client=Mock()
        advisor.client.complete.return_value=dict(tool_calls=[dict(function=dict(
            name='select_recovery', arguments='{"name":"resume_extract","reason":"原目标明确"}'))])
        self.assertEqual(advisor.decide({'stage':'pick'},['resume_extract'])['name'],'resume_extract')
        self.assertFalse(advisor.client.complete.call_args.kwargs['parallel_tool_calls'])
        advisor.client.complete.return_value['tool_calls'][0]['function']['arguments']='{"name":"invented","reason":"bad"}'
        with self.assertRaises(Exception):advisor.decide({},['resume_extract'])
