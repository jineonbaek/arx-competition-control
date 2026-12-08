"""Plan F observation recovery. Constructing/importing sends no commands.

All effects use the existing reserved driver and its original execution checks.
"""
import copy
import time
import numpy as np
from .grasp_path import TimedJointPath
from .storage import atomic_json

POINT3_JOINTS_DEG=(15.,32.,45.,-13.,16.,-90.)
NON_RECOVERABLE={'execution_unknown','execution_timeout','cancelled','interrupted',
                 'control_lost','ownership_lost','capability_unavailable',
                 'recovery_required','invalid_flow'}


class FeedbackNotReady(ValueError):
    pass


def simplify_trace(points,tolerance=np.radians(.15)):
    """Keep measured endpoints and turns for the return route."""
    q=np.asarray(points,float)
    if q.ndim!=2 or q.shape[1:]!=(6,) or not len(q) or not np.isfinite(q).all():
        raise ValueError('Finite measured six-axis trace required')
    # Iterative RDP avoids recursion limits on long approach histories.
    keep={0,len(q)-1};stack=[(0,len(q)-1)]
    while stack:
        a,b=stack.pop()
        if b-a<2:continue
        delta=q[b]-q[a];length=float(delta@delta)
        frac=np.clip((q[a+1:b]-q[a])@delta/length,0,1) if length else np.zeros(b-a-1)
        errors=np.max(np.abs(q[a+1:b]-(q[a]+frac[:,None]*delta)),axis=1)
        i=int(np.argmax(errors))+a+1
        if errors[i-a-1]>tolerance:keep.add(i);stack.extend(((a,i),(i,b)))
    result=[]
    for i in sorted(keep):
        if not result or not np.array_equal(result[-1],q[i]):result.append(q[i].tolist())
    return result


class GraspRecovery:
    def __init__(self,backend,*,environment_clear):
        self.backend=backend;self.store=backend.store;self.controller=backend.controller
        self.token=backend.token;self.environment_clear=environment_clear is True
        self.directory=backend.directory/'grasp-recovery';self.directory.mkdir(exist_ok=True)

    @property
    def state(self):return self.store.state['grasp_recovery']

    def _snapshot(self):
        c=self.controller;s=c.snapshot();now=c.clock()
        if (self.store.cancelled or self.backend.cancelled() or getattr(self.backend,'cancelled_here',False)
                or not c.motion_valid(self.token)
                or s.get('contact_stop_pending') or s.get('motion_interrupted') is not False
                or s.get('chassis_active') is not False):raise ValueError('Recovery ownership or stop state invalid')
        arm=s.get('arms',{}).get('right',{});body=s.get('body',{});caps=s.get('capabilities',{})
        q=np.asarray(arm.get('joints'),float);lift=body.get('height')
        p=self.backend.policies['pick'];stamps=np.asarray([arm.get('received'),body.get('received')],float)
        max_age=p['arm_policy']['max_age_s']
        if (q.shape!=(6,) or not np.isfinite(q).all() or arm.get('fresh') is not True
                or not np.isfinite(stamps[0]) or not 0<=now-stamps[0]<=max_age):
            raise FeedbackNotReady('等待新鲜右臂反馈')
        if (type(lift) not in (int,float) or not np.isfinite(lift) or not 0<=lift<=18
                or body.get('fresh') is not True or not np.isfinite(stamps[1])
                or not 0<=now-stamps[1]<=max_age):
            raise FeedbackNotReady('等待有效的升降反馈')
        if np.ptp(stamps)>p['max_pair_skew_s']:
            raise FeedbackNotReady('等待右臂与升降反馈同步')
        for capability,label in (('right:arm.wrist','右腕'),('right:gripper','右夹爪')):
            reason=caps.get(capability)
            if reason!='':raise FeedbackNotReady(f'{label}：{reason or "能力反馈不可用"}')
        return s,q,float(lift),float(stamps.min())

    def capture(self,*,retry=False):
        if 'grasp_recovery' in self.store.state:
            if self.state.get('run_id')!=self.store.state['run_id']:raise ValueError('Point 2 belongs to another run')
            return copy.deepcopy(self.state['point2'])
        wait=getattr(self.backend,'_wait_for_feedback',None)
        if not retry and wait is not None:wait(paired=True)
        timeout=self.backend.policies['coarse']['lift_policy']['timeout_s'] if retry else 0.
        deadline=time.monotonic()+timeout
        last_reason=None
        while True:
            try:
                _,q,lift,stamp=self._snapshot()
                break
            except FeedbackNotReady as error:
                if not retry:raise
                reason=str(error)
                if reason!=last_reason:
                    self.store.event('grasp_start_wait',dict(name='抓取起始姿态等待：'+reason))
                    last_reason=reason
                if time.monotonic()>=deadline:
                    raise ValueError(f'等待抓取起始姿态超时（{timeout:g} 秒）：{reason}') from error
                time.sleep(.05)
        point=dict(joints_rad=q.tolist(),lift_rad=lift,sample_time=stamp)
        self.store.state['grasp_recovery']=dict(run_id=self.store.state['run_id'],point2=point,
            attempt=0,status='ready',outbound_trace=[q.tolist()])
        self.store.save();self.store.event('grasp_point2',dict(name='记录本轮抓取起始姿态，用于沿原路退出',**point))
        return copy.deepcopy(point)

    def record_approach(self,data):
        request=data.get('execution_id')
        recorded=self.state.setdefault('recorded_approaches',{})
        if request and request in recorded:return True
        trace=data.get('return_trace_rad')
        if trace:
            trace=simplify_trace(trace)
            self.state.update(outbound_trace=simplify_trace(self.state['outbound_trace']+trace),
                              last_approach_end=trace[-1])
        if request:recorded[request]=True
        self.store.save()
        self.store.event('grasp_arrival',dict(name='抓取轨迹结束，记录实际误差',
            **{k:data.get(k) for k in ('arrival_mode','pose_reached','reference_settled',
                                      'position_error_mm','orientation_error_deg','lift_offset_rad')}))
        return True

    def recover(self,reason,request_id=None):
        wait=getattr(self.backend,'_wait_for_feedback',None)
        if wait is not None:wait(paired=True)
        previous=self.state.get('last_recovery')
        if request_id and previous and previous.get('request_id')==request_id:return copy.deepcopy(previous)
        origin=np.asarray(self.state['point2']['joints_rad'],float)
        attempt=self.state['attempt']+1
        target=np.radians(POINT3_JOINTS_DEG)
        journal=self.directory/f'attempt-{attempt}.json'
        intent=dict(attempt=attempt,request_id=request_id,reason=str(reason)[:300],target_joints_rad=target.tolist())
        self.state.update(status='moving',attempt=attempt)
        self.store.save();atomic_json(journal,dict(status='unknown',**intent))
        self.store.event('grasp_pose_retry',dict(name=f'重试 {attempt}：返回预观察点 3',**intent))
        try:
            _,current,_,_=self._snapshot()
            reverse=simplify_trace([current.tolist()]+list(reversed(self.state['outbound_trace']))+[origin.tolist()])
            self._move(reverse)
            _,at_origin,_,_=self._snapshot()
            trace=self._move([at_origin.tolist(),target.tolist()])
            intent['completed_at']=time.time()
            self.state.update(status='ready',outbound_trace=simplify_trace([origin.tolist()]+trace),last_recovery=copy.deepcopy(intent),
                              last_approach_end=trace[-1])
            atomic_json(journal,dict(status='completed',**intent));self.store.save()
            self.store.event('grasp_pose_retry',dict(name='预观察点 3 到位，从新画面重新开始抓取流程',**intent))
            return intent
        except Exception:
            self.state['status']='unknown'
            # Stop before persisting diagnostics: disk failure cannot suppress it.
            # An uncertain effect must not free the motion token for another command.
            self.controller.begin_contact_stop(self.token)  # shared unresolved-stop latch
            self.controller.interrupt_motion(self.token)
            try:self.controller.submit({'type':'arm.stop','arm':'right'},self.token)
            except Exception:pass
            try:self.store.save()
            except OSError:pass  # The pre-effect journal remains unknown.
            raise

    def _move(self,points):
        """Return using the existing driver trajectory completion receipt."""
        wait=getattr(self.backend,'_wait_for_feedback',None)
        if wait is not None:wait(paired=True)
        _,q,lift,_=self._snapshot()
        points=simplify_trace([q.tolist()]+points)
        path=np.asarray(points,float)
        model=self.controller.models['right']
        p=self.backend.policies['pick']
        tcp=np.asarray(self.backend.pick_setup['T_wrist_from_tool'],float)
        def guard(snapshot,now):
            self._snapshot()
            return True
        if len(path)>1:
            timed=TimedJointPath(path,model.reach+np.linalg.norm(tcp[:3,3]),
                tcp_position=lambda a:(model.wrist_transform(a,lift)@tcp)[:3,3],
                **self.backend.pick_setup['timing_limits'])
            plan=dict(interpolation='segment_quintic_scalar',time_from_start_s=timed.times.tolist(),joint_waypoints_rad=path.tolist())
            self.controller.start_trajectory('right',plan,self.token,preflight=guard)
            deadline=time.monotonic()+float(timed.times[-1])+p['arm_policy']['timeout_s']
            trace=[q.tolist()]
            while True:
                guard(None,None)
                if time.monotonic()>=deadline:raise ValueError('Recovery trajectory timeout')
                r=self.controller.poll_trajectory(self.token,preflight=guard)
                _,actual,_,_=self._snapshot();trace.append(actual.tolist())
                if r['status']=='reference_complete':break
                if r['status'] not in ('running','awaiting_driver_status'):raise ValueError('Unknown recovery trajectory receipt')
                time.sleep(.02)
        else:trace=[q.tolist()]
        return simplify_trace(trace)
