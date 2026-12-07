import sys
import tempfile
import time
import unittest
import uuid
import json
import threading
from types import SimpleNamespace
from pathlib import Path
from test_control import Controller,FakeAdapter,configured,Rejected
from navigation_session import NavigationSession

sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'navigation/polarbear_adapt'))
try:
    from task_client import TaskClient
    from task_handoff import HandoffHub
    from task_http import TaskServer
except ImportError:HandoffHub=None


class DemoDaySavedRouteTests(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory();self.addCleanup(self.temp.cleanup)
        self.saved=dict(schema_version=2,route_id=str(uuid.uuid4()),map_id='map',points=[
            dict(type='task',point_id=p,id=p,pose=[1.,0.,0.]) for p in ('point_1','point_2')])
        self.path=Path(self.temp.name)/'129-lab-demo-route.json'
        self.path.write_text(json.dumps(self.saved))
        self.view=dict(available=True,status='已取消 0/0',definition=dict(route_id='empty',map_id='map',points=[]))
        self.live=dict(route_id='empty',map_id='map',running=False,state='cancelled')
        self.sent=[]
        def command(action,ident,route_id=None,**kwargs):
            self.sent.append((action,kwargs))
            self.view.update(definition=kwargs['definition'],status='待开始 0/2')
            self.live.update(route_id=self.saved['route_id'],state='draft')
        route=SimpleNamespace(snapshot=lambda:dict(route=self.view),command=command,receipt=lambda ident:dict(status='published'))
        client=SimpleNamespace(state=lambda:dict(route=self.live,task=None))
        self.session=NavigationSession(None,route,client,demoday_route=self.path)
        self.context=dict(run_id='test',cancelled=threading.Event())

    def test_saved_route_restored_without_starting_or_changing_saved_file(self):
        original=self.path.read_bytes()
        self.session.load_demoday_route(self.context['run_id'], self.context['cancelled'])
        self.assertEqual(self.view['definition'],self.saved)
        self.assertEqual([a for a,_ in self.sent],['load'])
        self.session.load_demoday_route(self.context['run_id'], self.context['cancelled'])
        self.assertEqual(len(self.sent),1)
        self.assertEqual(self.path.read_bytes(),original)

    def test_running_route_or_wrong_map_is_never_replaced(self):
        for change in (dict(running=True),dict(map_id='other')):
            with self.subTest(change=change):
                self.live.update(change)
                if 'map_id' in change:self.view['definition']['map_id']='other'
                with self.assertRaises(ValueError):self.session.load_demoday_route(self.context['run_id'], self.context['cancelled'])
                self.assertEqual(self.sent,[])
                self.live.update(running=False,map_id='map')


class RouteCompletionDecisionTests(unittest.TestCase):
    def fixture(self,route_changes=None,task_changes=None,status='特殊直线段：忽略代价地图，保留急停/定位保护  7/7'):
        from types import SimpleNamespace
        live_route=dict(route_id='route',map_id='map',state='completed',running=False,index=7,point_count=7)
        live_route.update(route_changes or {})
        task=dict(status='acknowledged',outcome='completed',mission_id='mission',visit_id='visit',point_id='point_2')
        task.update(task_changes or {})
        session=object.__new__(NavigationSession)
        session.scope='competition';session.route_id='route';session.map_id='map';session.mission='mission'
        session.visit=dict(visit_id='visit');session.prepared_definition=dict(points=[{} for _ in range(7)])
        session.start_id='start';session.latest=dict(route=live_route,task=task)
        session.route=SimpleNamespace(snapshot=lambda:dict(route=dict(available=True,status=status)),receipt=lambda ident:dict(status='published'))
        session.complete_visit=lambda context:None
        session.check=lambda:None
        closed=[];session.close=lambda:closed.append(True)
        class CancelAfterObservation:
            def __init__(self):self.count=0
            def wait(self,seconds):self.count+=1;return self.count>1
        return session,dict(cancelled=CancelAfterObservation(),run_id='test'),closed

    def test_completed_route_hands_off_despite_descriptive_status_label(self):
        session,context,closed=self.fixture()
        session.complete_route(context)
        self.assertEqual(closed,[True])

    def test_completion_label_cannot_override_wrong_route_or_incomplete_receipt(self):
        cases=[({'route_id':'other'},{}),({'map_id':'other'},{}),({'state':'running','running':True},{}),
               ({'index':6},{}),({}, {'mission_id':'other'}),({}, {'visit_id':'other'})]
        for route,task in cases:
            with self.subTest(route=route,task=task):
                session,context,closed=self.fixture(route,task,status='全部到达并停稳 7/7')
                with self.assertRaises(ValueError):session.complete_route(context)
                self.assertEqual(closed,[])


class Route:
    def __init__(self,hub):
        self.hub=hub;self.sent=[]
        self.definition=dict(route_id=str(uuid.uuid4()),map_id='map',points=[
            dict(type='task',point_id=p,id=p,pose=[1.,0.,0.]) for p in ('point_1','point_2')])
        self.status='待开始 0/2';self.results={};self.online=True
        self.hub.set_route(self.definition,state='draft',running=False,index=0)
    def snapshot(self):
        return dict(route=dict(available=self.online,definition=self.definition,status=self.status,drive_status=''))
    def command(self,action,ident,route_id=None):
        self.sent.append((action,ident));self.results[ident]=dict(status='published')
        self.status='执行中 0/2' if action=='start' else '已取消 0/0'
        if action=='clear':self.hub.cancel()
    def receipt(self,ident):return self.results.get(ident)


@unittest.skipIf(HandoffHub is None,'Navigation counterpart is maintained/deployed separately')
class NavigationSessionTests(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory();self.addCleanup(self.temp.cleanup)
        self.hub=HandoffHub(Path(self.temp.name)/'journal.json');self.server=TaskServer(self.hub,0)
        self.addCleanup(self.server.close)
        self.ctrl=Controller(configured(),FakeAdapter());self.ctrl.update_body(5.,[0.]*4,0.,0.,0.)
        self.lease=self.ctrl.reserve_competition(0)
        import threading
        self.context=dict(run_id='competition-test',request_id='nav-one',competition_token=self.lease,
                          controller=self.ctrl,cancelled=threading.Event(),token=None)
        self.route=Route(self.hub)
        self.session=NavigationSession(self.ctrl,self.route,TaskClient('http://127.0.0.1:'+str(self.server.port)))
        self.addCleanup(self.session.close)
    def arrive(self,point,mission=None):
        return self.hub.begin(dict(mission_id=mission or str(uuid.uuid4()),point_id=point,
             route_point_id=point,map_id='map',goal_pose=[1.,0.,0.],arrival_pose=[1.,0.,0.],pose_stamp_ns=1))
    def poll(self,stage,expected):
        end=time.monotonic()+2
        while time.monotonic()<end:
            result=stage.inspect(self.context)
            if result['status']==expected:return result
            time.sleep(.02)
        self.fail(str(result))

    def test_real_protocol_arrival_accept_complete_and_cancel_without_manual_gap(self):
        self.assertFalse(self.hub.state()['worker_ready']);self.assertEqual(self.route.sent,[])
        self.ctrl.set_competition_navigation(self.lease,True)
        first=self.session.stage('point_1');first.start(self.context)
        self.assertTrue(self.hub.state()['worker_ready']);self.assertEqual(len(self.route.sent),1)
        visit=self.arrive('point_1');self.poll(first,'completed')
        self.ctrl.set_competition_navigation(self.lease,False)
        token=self.ctrl.reserve_motion(self.ctrl.command_epoch,competition=self.lease)
        self.context['token']=token;self.session.before_work(self.context,'pick')
        self.assertEqual(self.hub.state()['task']['status'],'running')
        with self.assertRaises(Rejected):self.ctrl.submit(dict(type='lift',target=5.),'manual')
        self.ctrl.release_motion(token);self.context['token']=None
        self.ctrl.set_competition_navigation(self.lease,True)
        original_event=self.session.client.event;completion_ids=[]
        def uncertain_reply(*args,**kwargs):
            result=original_event(*args,**kwargs)
            if args[1]=='complete':
                completion_ids.append(kwargs['request_id'])
                if len(completion_ids)==1:raise TimeoutError('response lost after server accepted')
            return result
        self.session.client.event=uncertain_reply
        second=self.session.stage('point_2');second.start(self.context)
        self.assertEqual(self.hub.state()['task']['status'],'resume_pending')
        self.assertEqual(len(completion_ids),2)
        self.assertEqual(completion_ids[0],completion_ids[1])
        self.hub.acknowledge(visit['visit_id'])
        self.arrive('point_2',visit['mission_id']);self.poll(second,'completed')
        self.assertTrue(self.session.stop(self.context)['stopped'])
        self.assertEqual(self.hub.state()['task']['status'],'cancelled')
        self.assertFalse(self.hub.state()['task']['navigation_ready'])
        self.assertEqual([x[0] for x in self.route.sent],['start','clear'])
        self.ctrl.release_competition(self.lease)

    def test_wrong_place_or_mission_never_reports_arrival(self):
        self.ctrl.set_competition_navigation(self.lease,True)
        first=self.session.stage('point_1');first.start(self.context)
        self.arrive('point_2')
        with self.assertRaisesRegex(ValueError,'地点|到访'):self.poll(first,'completed')
        self.session.stop(self.context);self.ctrl.release_competition(self.lease)

    def test_demoday_stop_retains_route_and_does_not_send_clear(self):
        self.context['competition_mode']='demoday'
        self.session.prepare(self.context)
        self.session.begin(self.context)
        visit=self.arrive('point_1')
        self.poll(self.session.stage('point_1'),'completed')
        original=self.route.definition.copy()
        def command(action,ident,route_id=None,**kwargs):
            self.route.sent.append((action,ident));self.route.results[ident]=dict(status='published')
            self.route.status='已取消 0/2'
            self.hub.set_route(self.route.definition,state='cancelled',running=False,index=0)
            self.hub.cancel()
        self.route.command=command
        state=self.session.client.state
        def acknowledge_cancel():
            task=self.hub.state().get('task') or {}
            if task.get('status')=='cancelled':self.hub.acknowledge(task['visit_id'])
            return state()
        self.session.client.state=acknowledge_cancel
        self.assertTrue(self.session.stop(self.context)['stopped'])
        self.assertEqual([a for a,_ in self.route.sent],['start','stop'])
        self.assertEqual(self.route.definition,original)
        self.assertEqual(self.hub.state()['task']['status'],'acknowledged')
        self.ctrl.release_competition(self.lease)

    def test_failed_route_and_late_accept_do_not_replay_start(self):
        first=self.session.stage('point_1');first.start(self.context)
        self.route.status='已取消 0/0'
        self.assertEqual(first.inspect(self.context)['status'],'failed')
        self.assertEqual(len(self.route.sent),1)
        self.session.stop(self.context)
        with self.assertRaises(ValueError):first.resume(self.context)
        self.ctrl.release_competition(self.lease)

    def test_offline_or_busy_route_cannot_register_worker_or_send_start(self):
        self.route.online=False
        with self.assertRaises(ValueError):self.session.stage('point_1').start(self.context)
        self.assertFalse(self.hub.state()['worker_ready']);self.assertEqual(self.route.sent,[])
        self.ctrl.release_competition(self.lease)

    def test_failed_navigation_cancel_keeps_exclusion_and_can_retry_stop(self):
        self.session.stage('point_1').start(self.context)
        original=self.route.command
        def reject(action,ident,route_id=None):self.route.results[ident]=dict(status='rejected',reason='cancel unavailable')
        self.route.command=reject
        with self.assertRaisesRegex(ValueError,'cancel unavailable'):self.session.stop(self.context)
        self.assertTrue(self.ctrl.snapshot()['competition_reserved'])
        with self.assertRaises(Rejected):self.ctrl.reserve_motion(self.ctrl.command_epoch)
        self.route.command=original
        self.assertTrue(self.session.stop(self.context)['stopped'])
        self.ctrl.release_competition(self.lease)

    def run_total(self,place=True,stop_in_pick=False):
        import threading
        from competition_task import CompetitionTask
        from test_competition_task import Module
        self.ctrl.release_competition(self.lease)
        for side in ('left','right'):
            self.ctrl.update_arm(side,[0.]*6,-1.,[0.]*6)
        send=self.ctrl.adapter.arm
        def reflect(side,joints,gripper,tcp,mode,**options):
            send(side,joints,gripper,tcp,mode,**options)
            self.ctrl.update_arm(side,list(joints),gripper,list(tcp))
        self.ctrl.adapter.arm=reflect
        trace=[];checked=[]
        modules={key:Module(trace,key) for key in ['pick','carry','place']}
        if not place:modules.pop('place')
        modules['navigate_pick']=self.session.stage('point_1')
        modules['navigate_place']=self.session.stage('point_2')
        def check_work(ctx):
            checked.append((self.hub.state()['task']['point_id'],self.hub.state()['task']['status']))
            with self.assertRaises(Rejected):self.ctrl.submit(dict(type='lift',target=5.),'manual')
        modules['pick'].on_start=check_work
        if stop_in_pick:modules['pick'].status='running'
        task=CompetitionTask(self.ctrl,Path(self.temp.name)/'total',modules=modules,navigation=self.session)
        self.session.finish_forward=lambda context:dict(status='completed',output_ended=True)
        self.addCleanup(task.close)
        finish=threading.Event();errors=[]
        def virtual_navigation():
            number=0
            while not finish.wait(.01):
                state=self.hub.state();visit=state.get('task')
                if self.route.sent and state['worker_ready'] and number==0:
                    self.arrive('point_1');number=1
                elif visit and visit['status']=='resume_pending':
                    self.assertFalse(self.ctrl.snapshot()['motion_reserved'])
                    with self.assertRaises(Rejected):self.ctrl.submit(dict(type='lift',target=5.),'manual')
                    self.hub.acknowledge(visit['visit_id'])
                    if number==1:self.arrive('point_2',visit['mission_id']);number=2
                    else:
                        self.route.status='全部到达并停稳 2/2'
                        self.hub.set_route(self.route.definition,state='completed',running=False,index=len(self.route.definition['points']))
        def run_navigation():
            try:virtual_navigation()
            except BaseException as error:errors.append(error)
        t=threading.Thread(target=run_navigation,daemon=True);t.start()
        task.action('browser',dict(action='start',request_id='total',expected_epoch=self.ctrl.command_epoch,environment_clear=True))
        end=time.monotonic()+4
        while time.monotonic()<end:
            view=task.snapshot()
            if stop_in_pick and any(x[0]=='point_1' for x in checked):
                task.action('browser',dict(action='stop',request_id='stop'));stop_in_pick=False
            if not task.active['worker'].is_alive():break
            time.sleep(.01)
        finish.set();t.join(1)
        if errors:raise errors[0]
        self.assertFalse(task.active['worker'].is_alive(),str(task.snapshot()))
        return task.snapshot(),trace,checked

    def test_total_sequence_real_handoff_never_opens_manual_between_jobs(self):
        view,trace,checked=self.run_total()
        self.assertEqual(view['status'],'completed',view)
        self.assertEqual([x[1] for x in trace if x[0]=='start'],['pick','carry','place'])
        self.assertEqual(checked,[('point_1','running')])
        self.assertTrue(view['manual_available'])
        self.assertFalse(self.ctrl.snapshot()['competition_reserved'])

    def test_missing_place_cancels_route_and_returns_manual_without_fake_complete(self):
        view,trace,_=self.run_total(place=False)
        self.assertEqual(view['status'],'needs_attention',view)
        self.assertIn('能力未接入',view['reason'])
        self.assertIsNone(self.hub.state()['task'])
        self.assertEqual(self.route.sent,[])
        self.assertTrue(view['manual_available'])

    def test_stop_during_grasp_cancels_navigation_too(self):
        view,trace,_=self.run_total(stop_in_pick=True)
        self.assertEqual(view['status'],'paused',view)
        self.assertEqual([x[1] for x in trace if x[0]=='start'],['pick'])
        self.assertEqual([x[0] for x in self.route.sent],['start','clear'])
        self.assertTrue(view['manual_available'])
