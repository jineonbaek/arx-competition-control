"""Opt-in execution stages for the battery workflow.

The existing preview registry stays read-only. A deterministic backend must be
explicitly injected before the fixed lift and adaptive pick stages can execute.
"""
import copy
import hashlib
import json
from .fast_pick import direct_plan, stopped_for_fast_pick
from .contracts import AgentError, object_schema
from .grasp_tools import WorkflowTools, WORKFLOW_TOOLS
from .tools import ToolRegistry, TEXT
from .mission import Mission
from .battery_pick_plan import plan as plan_battery_pick, materialize, planning_model
from .grasp_refinement import assess
from .storage import atomic_json
from .grasp_path import plan_correction
from web.src.handeye_column import ColumnModel
from .grasp_geometry import ROOT

EXECUTION_TOOLS=WORKFLOW_TOOLS|{'execute_coarse_alignment','get_execution_status','plan_battery_pick','execute_battery_approach','execute_pick','capture_grasp_scene','verify_hold','stow_for_carry','return_to_carry','close_centered_handle'}


class BatteryExecutionTools(WorkflowTools):
    observation_limit=3
    schemas={k:v for k,v in WorkflowTools.schemas.items() if k in WORKFLOW_TOOLS}
    schemas.update(capture_grasp_scene=object_schema(),verify_hold=object_schema(),plan_battery_pick=object_schema({'observation_id':TEXT},['observation_id']),
                   close_centered_handle=object_schema({'plan_id':TEXT},['plan_id']),
                   execute_battery_approach=object_schema({'plan_id':TEXT},['plan_id']),
                   execute_pick=ToolRegistry.schemas['execute_pick'],
                   stow_for_carry=object_schema({'plan_id':TEXT},['plan_id']),
                   return_to_carry=object_schema({'plan_id':TEXT},['plan_id']),
                   execute_coarse_alignment=object_schema({'plan_id':TEXT},['plan_id']),
                   get_execution_status=ToolRegistry.schemas['get_execution_status'])
    descriptions={k:v for k,v in WorkflowTools.descriptions.items() if k in WORKFLOW_TOOLS}
    descriptions.update(close_centered_handle='Close at the taught fast point after the current Qwen jaw-region report; no arm motion.',
        capture_grasp_scene='Freeze D405 RGB-D without movement.',verify_hold='Confirm retention from fresh right-gripper feedback and the configured caught-battery range.',plan_battery_pick='Plan insertion along the battery approach axis from this run reviewed D405 preview. Uses only locally configured calibrated TCP and limits; returns TCP pending when absent. No movement or execution permission.',
        execute_battery_approach='Execute a locally verified approach or bounded correction, then require a new D405 scene. Never closes the gripper.',
        execute_pick=ToolRegistry.descriptions['execute_pick'],
        stow_for_carry='After confirmed grasp, keep the gripper closed, arm joints and lift unchanged; reverse the chassis 200 mm and stop.',
        return_to_carry='Keep the gripper closed and lift unchanged; return right J1-J5 to 0 degrees and J6 to -90 degrees using the existing trajectory and arrival policy.',
        execute_coarse_alignment='Execute only the stored verified coarse plan. '
        'Wait for its existing receipt, then capture a new D405 observation. Never retry motion with a new call ID.',
        get_execution_status=ToolRegistry.descriptions['get_execution_status'])

    def __init__(self,config,store,observations=None,backends=None,*,allowed_tools=None,pick_setup=None,refinement_policy=None):
        if config.services or (config.motion_enabled and backends is None):
            raise ValueError('An explicitly prepared local execution backend is required')
        if allowed_tools is None:
            allowed_tools=EXECUTION_TOOLS
            if store.state.get('battery_task_settings',{}).get('pickup_flow')!='competition_fast':
                allowed_tools=allowed_tools-{'close_centered_handle'}
        ToolRegistry.__init__(self,config,store,observations,backends,allowed_tools=allowed_tools)
        self.pick_setup=copy.deepcopy(pick_setup)
        self.refinement_policy=copy.deepcopy(refinement_policy)
        self.vision_mode=store.state.get('battery_task_settings',{}).get('vision_mode','d405')
        self.progress=lambda stage:None

    def fixed_coarse_plan(self):
        return self.backends.fixed_coarse_plan()

    def fixed_pick_plan(self):
        return self.backends.fixed_pick_plan()

    def _wrist_stage(self):
        mission=self.store.state['mission']
        return 'PICK_AT_PREGRASP' if mission.get('approach_plan') or mission.get('refinement_reference') else 'COARSE_ALIGNED'

    def _observation_budget_key(self,camera):
        if camera!='d405':return camera
        barrier=self.store.state['mission'].get('evidence_barriers',{}).get(self._wrist_stage(),{})
        return camera+':'+str(barrier.get('completed_at','missing'))

    def _observation_limit(self,camera):
        if camera=='d405' and self._wrist_stage()=='PICK_AT_PREGRASP':
            return None
        if camera=='d405' and self.store.state.get('mission',{}).get('stage')=='COARSE_ALIGNED':
            return 12
        from .codex_recovery import CURRENT
        return max(8,self.observation_limit) if CURRENT.get() else self.observation_limit

    def _save_pick_plan(self,result):
        path=self.store.path/result['result_file']
        atomic_json(path,result)
        self.store.state.update(battery_pick_plan=result['result_file'],
            battery_pick_plan_sha256=hashlib.sha256(path.read_bytes()).hexdigest())
        self.store.save()

    def replan_cached_target(self,source,call_id):
        cached=self.store.state['battery_flow']['target_cache'][source]
        result=plan_battery_pick(self,cached['plan']['observation_id'],call_id,
                                self.pick_setup,cached=cached)
        result.update(plan_id='pick_'+hashlib.sha256((self.store.state['run_id']+':'+call_id).encode()).hexdigest()[:24],
                      cached_target=dict(source=source,source_plan_id=cached['plan']['plan_id']))
        self.store.state['mission'].update(stage='PICK_PLANNED',plan=copy.deepcopy(result))
        self._save_pick_plan(result)
        return result

    def _receipt(self,name,arguments,receipt,*,physical,request_id,original_call=None):
        try:
            return super()._receipt(name,arguments,receipt,physical=physical,
                                    request_id=request_id,original_call=original_call)
        except AgentError as error:
            data=receipt.get('data',{})
            if error.code=='backend_rejected' and data.get('feedback_replan_required'):
                self.store.state['feedback_restart']=copy.deepcopy(data)
                if original_call is not None:
                    self.store.state['calls'][original_call['call_id']]['result']['error']['code']='feedback_replan_required'
                raise AgentError('feedback_replan_required','反馈恢复，已停止的轨迹改走点3重新规划') from error
            raise

    def _operation(self,name,arguments,call_id,mission):
        if name=='close_centered_handle':
            report=self.store.state.get('fast_handle_center',{})
            plan=mission.data.get('plan') or {}
            if (self.store.state.get('battery_task_settings',{}).get('pickup_flow')!='competition_fast'
                    or report.get('centered') is not True or plan.get('kind')!='stationary_handle_close'
                    or plan.get('observation_id')!=report.get('observation_id')
                    or arguments['plan_id']!=plan.get('plan_id')):
                raise AgentError('plan_missing','Current fast-mode handle-center report required')
        if name in ('stow_for_carry','return_to_carry') and arguments['plan_id']!=(mission.data.get('plan') or {}).get('plan_id'):
            raise AgentError('plan_missing','抽出和运输姿态动作必须使用本轮夹取计划')
        if name in ('execute_battery_approach','execute_pick'):
            mission.require(('PICK_PLANNED',) if name=='execute_pick' else
                            ('PICK_APPROACH_PLANNED','PICK_CORRECTION_PLANNED'))
            plan=mission.data.get('plan') or {}
            if arguments['plan_id']!=plan.get('plan_id'):
                raise AgentError('plan_missing','必须使用本阶段已保存的计划')
            try:
                path=(self.store.path/self.store.state['battery_pick_plan']).resolve()
                if not path.is_relative_to(self.store.path):raise ValueError('invalid path')
                blob=path.read_bytes()
                if (hashlib.sha256(blob).hexdigest()!=self.store.state.get('battery_pick_plan_sha256')
                        or json.loads(blob)!=plan):raise ValueError('plan changed')
                setup_digest=hashlib.sha256(json.dumps(self.pick_setup,sort_keys=True,allow_nan=False).encode()).hexdigest()
                if plan['pick_setup_sha256']!=setup_digest:raise ValueError('TCP changed')
            except (OSError,ValueError,KeyError,TypeError) as error:
                raise AgentError('plan_changed','计划或 TCP 已变化，必须重新观察和规划') from error
            fixed=plan.get('vision_mode')=='fixed'
            cached=plan.get('cached_target')
            if cached:
                original=self.store.state['battery_flow']['target_cache'][cached['source']]['plan']
                if (self.vision_mode!='plan_f' or cached['source_plan_id']!=original['plan_id']
                        or plan['observation_id']!=original['observation_id']
                        or plan['preview_sha256']!=original['preview_sha256']):
                    raise AgentError('plan_changed','缓存目标不属于本轮已保存的结果')
            camera='d435' if plan.get('vision_mode')=='d435' else 'd405'
            if not fixed and not cached and plan.get('observation_id')!=self._localized(camera):
                raise AgentError('stale_observation','计划不再对应最新 '+camera.upper()+' 观察')
            if (not fixed and not cached and camera=='d405'
                    and not (self.vision_mode=='plan_f' and self._wrist_stage()=='COARSE_ALIGNED')):
                self._post_stage_observation(plan['observation_id'],self._wrist_stage(),camera)
            if (plan.get('arm')!='right' or any(plan.get(k) is not True for k in
                    ('executable','ik_checked','collision_checked','collision_free','environment_collision_checked'))):
                raise AgentError('plan_not_verified','缺少完整路径、环境碰撞或执行适配证据')
            if (name=='execute_pick' and not fixed and camera=='d405'
                    and not cached
                    and not (direct_plan(plan) and stopped_for_fast_pick(self.store))
                    and plan.get('refinement',{}).get('status')!='aligned'):
                raise AgentError('reobservation_required','必须先到预抓位，再用新画面确认对位')
        elif name=='execute_coarse_alignment':
            mission.require(('COARSE_PLANNED',))
            plan=mission.data.get('plan') or {}
            if arguments['plan_id']!=plan.get('plan_id'):
                raise AgentError('plan_missing','粗对位计划不是本轮已保存的计划')
            coarse_camera='d405' if self.vision_mode=='plan_f' else 'd435'
            if plan.get('vision_mode')!='fixed' and plan.get('observation_id')!=self._localized(coarse_camera):
                raise AgentError('stale_observation','粗对位计划不再对应最新头部观察')
            if (plan.get('arm')!='right'
                    or any(plan.get(k) is not True for k in
                           ('executable','ik_checked','collision_checked','collision_free',
                            'environment_collision_checked'))
                    or plan.get('lift',{}).get('fixed') is not True
                    or plan.get('observer',{}).get('status')!='fixed_observer_candidate'):
                raise AgentError('plan_not_verified','固定升降或观察姿态缺少立柱、现场清空或执行适配证据')
        return super()._operation(name,arguments,call_id,mission)

    def _perception(self,name,a,call_id):
        if name not in ('observe_battery','preview_battery_grasp'):
            return super()._dispatch(name,a,call_id)
        camera=(a['camera'] if name=='observe_battery' else
                self.store.observation(a['observation_id']).get('camera_id','d405'))
        attempts=[]
        retryable={'target_not_found','recognition_rejected','depth_rejected',
                   'pose_rejected','handoff_rejected'}
        stage=self.store.state.get('mission',{}).get('stage')
        offsets=(self.backends.observer_search_offsets()
                 if camera=='d405' and stage=='COARSE_ALIGNED' and self.vision_mode!='plan_f'
                 and hasattr(self.backends,'observer_search_offsets') else [])
        search_index=0
        current=dict(a);attempt_id=call_id
        while True:
            if self.store.cancelled:raise AgentError('cancelled','观察定位已取消')
            result=super()._dispatch(name,current,attempt_id)
            attempts.append(dict(status=result.get('status'),observation_id=result.get('observation_id'),
                                 message=result.get('message','')))
            if self.store.cancelled:raise AgentError('cancelled','观察定位已取消')
            if result.get('status') not in retryable:break
            if result.get('status')=='target_not_found' and offsets:
                if search_index>=len(offsets):break
                self.progress('observer_search_'+str(search_index+1))
                try:self.backends.adjust_observer_search(call_id,search_index,offsets[search_index])
                except Exception as error:
                    raise AgentError('observer_search_failed',str(error)[:180]) from error
                search_index+=1
                attempt_id=call_id+'_search_'+str(search_index)
                continue
            used=self.store.state.get('battery_observation_attempts',{}).get(self._observation_budget_key(camera),0)
            limit=self._observation_limit(camera)
            retry_limit=self.observation_limit if limit is None else limit
            if (limit is not None and used>=limit) or len(attempts)>=retry_limit:break
            self.progress('reobserve_'+camera)
            # External call IDs cannot contain '/', so retries cannot overwrite their artifacts.
            attempt_id=call_id+'/retry_'+str(len(attempts))
            if name=='preview_battery_grasp' and camera=='d405':
                observe_args={'camera':'d405'}
                if (result.get('status')=='pose_rejected'
                        and self.store.state.get('battery_task_settings',{}).get('pickup_flow')=='demoday'):
                    observe_args.update(force_qwen=True,observation_id=current['observation_id'])
                    self.store.event('demoday_observer',dict(
                        name='CAD 复核失败，立即调用 D405 Qwen 在当前图像重新选择电池',
                        observation_id=current['observation_id']))
                observed=self._dispatch('observe_battery',observe_args,attempt_id)
                if observed.get('status')!='localized':
                    attempts.extend(observed['recovery']['attempts'])
                    result=observed
                    break
                current['observation_id']=observed['observation_id']
        result=dict(result,recovery=dict(attempts=attempts,
            exhausted=result.get('status') in retryable))
        self.store.event('perception_recovery',dict(tool=name,call_id=call_id,**result['recovery']))
        return result

    def _dispatch(self,name,a,call_id):
        state=self.store.state;mission=Mission(state['mission'])
        plan_b=self.vision_mode=='d435'
        plan_f=self.vision_mode=='plan_f'
        head=(name=='observe_battery' and (a['camera']=='d435' or
              (plan_f and a['camera']=='d405' and mission.stage in ('IDLE','HEAD_LOCALIZED','COARSE_PLANNED'))))
        wrist=name=='observe_battery' and a['camera']=='d405' and not head
        if plan_b and name=='preview_battery_grasp':
            mission.require(('HEAD_LOCALIZED',))
            if a['observation_id']!=self._localized('d435'):
                raise AgentError('stale_observation','必须使用本轮最新 D435 定位')
            return self._perception(name,a,call_id)
        if wrist or (not plan_b and name in ('preview_battery_grasp','plan_battery_pick')):
            mission.require(('COARSE_ALIGNED','PICK_AT_PREGRASP','PICK_APPROACH_PLANNED',
                             'PICK_CORRECTION_PLANNED','PICK_PLANNED'))
            coarse=mission.data.get('plan') or {}
            if (mission.stage=='COARSE_ALIGNED'
                    and coarse.get('observer',{}).get('status')=='fixed_observer_candidate'):
                state['coarse_observer_plan']=copy.deepcopy(coarse)
                state.pop('observer_search_origin',None)
            mission.data.update(stage=self._wrist_stage(),plan=None)
            state.pop('battery_pick_plan_sha256',None)
            self.store.save()
            if (name!='observe_battery'
                    and not (plan_f and self._wrist_stage()=='COARSE_ALIGNED')):
                self._post_stage_observation(a['observation_id'],self._wrist_stage(),'d405')
        elif plan_b and name=='plan_battery_pick':
            mission.require(('COARSE_ALIGNED',))
            mission.data.update(stage='COARSE_ALIGNED',plan=None)
            state.pop('battery_pick_plan_sha256',None)
            self.store.save()
        if name=='plan_battery_pick':
            state.pop('battery_pick_plan',None)
            self.store.save()
            camera='d435' if plan_b else 'd405'
            if a['observation_id']!=self._localized(camera):
                raise AgentError('stale_observation','必须使用本轮最新 '+camera.upper()+' 定位')
            try:
                result=plan_battery_pick(self,a['observation_id'],call_id,self.pick_setup,defer_motion=plan_f)
                result['plan_id']='pick_'+hashlib.sha256((state['run_id']+':'+call_id).encode()).hexdigest()[:24]
                if result['status']!='tcp_pending':
                    previous=mission.data.get('approach_plan') or mission.data.get('refinement_reference')
                    if plan_f and mission.data.get('point3_refinement') and not previous:
                        # Fresh target reference at the reached taught pose; no approach was executed.
                        mission.data['refinement_reference']=copy.deepcopy(result)
                        result['refinement']=dict(status='reference_recorded',executable=False)
                        next_stage='PICK_AT_PREGRASP'
                    elif (plan_f and not previous and stopped_for_fast_pick(self.store)
                            and result.get('vision_mode') == 'd405'):
                        materialize(self,result,self.pick_setup,'insertion')
                        result['pickup_flow'] = 'fast'
                        next_stage = 'PICK_PLANNED'
                    elif plan_b:
                        next_stage='PICK_PLANNED'
                    elif previous:
                        result['refinement']=(assess(result,previous,self.refinement_policy,
                            corrections=mission.data.get('pick_corrections',0),
                            total_mm=mission.data.get('pick_correction_mm',0)) if self.refinement_policy is not None
                            else dict(status='policy_pending',executable=False))
                        if result['refinement']['status']=='correction_required':
                            if plan_f:materialize(self,result,self.pick_setup,'correction')
                            else:
                                limits=json.loads((ROOT/'web/config/control.json').read_text())['arms']['right']['joint_limits_deg']
                                result['correction']=plan_correction(planning_model(self),result['start_joints_rad'],
                                    result['lift_rad'],result['T_wrist_from_tool'],
                                    result['refinement']['correction_target_base_from_tool'],limits,
                                    timing_limits=self.pick_setup['timing_limits'])
                        elif plan_f and result['refinement']['status']=='aligned':
                            materialize(self,result,self.pick_setup,'insertion')
                        next_stage={'aligned':'PICK_PLANNED','correction_required':'PICK_CORRECTION_PLANNED'}.get(
                            result['refinement']['status'],'PICK_AT_PREGRASP')
                    else:
                        if plan_f:materialize(self,result,self.pick_setup,'approach')
                        next_stage='PICK_APPROACH_PLANNED'
                    mission.data.update(stage=next_stage,plan=copy.deepcopy(result) if next_stage!='PICK_AT_PREGRASP' else None)
                self._save_pick_plan(result)
                return result
            except (OSError,ValueError,KeyError,TypeError) as error:
                state.pop('battery_pick_plan',None);state.pop('battery_pick_plan_sha256',None)
                mission.data.update(stage=self._wrist_stage(),plan=None)
                raise AgentError('pick_plan_failed','抓取规划证据或参数无效：'+str(error)[:180]) from error
        if head:
            mission.require(('IDLE','HEAD_LOCALIZED','COARSE_PLANNED'))
            state.pop('coarse_observer_plan',None);state.pop('observer_search_origin',None)
            mission.data.update(stage='IDLE',plan=None)
            self.store.save()
        elif name=='plan_coarse_alignment':
            mission.require(('HEAD_LOCALIZED','COARSE_PLANNED'))
            state.pop('coarse_observer_plan',None);state.pop('observer_search_origin',None)
            mission.data.update(stage='HEAD_LOCALIZED',plan=None)
            self.store.save()
            if state.get('battery_task_settings',{}).get('pickup_flow')=='demoday':
                from .demoday_observer import plan
                result=plan(self,a['observation_id'],call_id)
                mission.data.update(stage='PICK_APPROACH_PLANNED',plan=copy.deepcopy(result))
                self.store.save()
                return result
        result=self._perception(name,a,call_id)
        if head and result.get('status')=='localized':
            mission.data['stage']='HEAD_LOCALIZED'
        elif name=='plan_coarse_alignment':
            ident=hashlib.sha256((state['run_id']+':'+call_id).encode()).hexdigest()[:24]
            result=dict(result,plan_id='coarse_'+ident,arm='right')
            mission.data.update(stage='COARSE_PLANNED',plan=copy.deepcopy(result))
        elif wrist and not (self.vision_mode=='plan_f' and self._wrist_stage()=='COARSE_ALIGNED'):
            try:self._post_stage_observation(result['observation_id'],self._wrist_stage(),'d405')
            except AgentError:
                state.get('latest_battery_observations',{}).pop('d405',None)
                state.pop('grasp_preview',None)
                raise
        return result
