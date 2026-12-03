"""D435-guided camera positioning, planned and executed as a Plan F approach."""
import hashlib
import json
import numpy as np
from .battery_pick_plan import planning_model
from .grasp_geometry import ROOT, rigid, validate_frame
from .grasp_path import plan_insert
from .grasp_scene import CALIBRATION, frame_path
from .observer_pose import observer_candidates


def plan(registry,observation_id,call_id):
    store=registry.store
    registry._localized('d435')
    evidence=json.loads((store.path/store.state['battery_observations'][observation_id]).read_text())
    with np.load(frame_path(store,observation_id),allow_pickle=False) as archive:
        frame={key:archive[key] for key in archive.files}
    validate_frame(frame)
    location=evidence['location'];model=planning_model(registry)
    q=np.asarray(frame['joints'],float);lift=float(frame['lift_rad'])
    setup=registry.pick_setup;tcp=rigid(setup['T_wrist_from_tool'])
    calibration=json.loads(CALIBRATION.read_text())
    handeye=rigid(calibration['T_right_link26_from_D405_color'])
    limits=json.loads((ROOT/'web/config/control.json').read_text())['arms']['right']['joint_limits_deg']
    target=np.asarray(location['surface_base_mm'])/1000
    bounds=np.asarray(location['surface_bounds_p90_base_mm'])/1000
    observer=dict(registry.backends.policies['coarse']['observer_search'],start_z_mm=target[2]*1000)
    clearance=store.state['battery_flow']['clearance_mm']
    for wrist,distance in observer_candidates(model,q,lift,target,bounds,
            calibration['camera']['intrinsics'],handeye,observer):
        tool=wrist@tcp;pre=tool[:3,3]*1000
        end=pre+clearance*tool[:3,0]
        try:
            motion=plan_insert(model,q,lift,pre,end,tool[:3,:3],tcp,limits,
                               timing_limits=setup['timing_limits'],approach_only=True)
        except ValueError:
            continue
        result=dict(motion,plan_id='observer_'+hashlib.sha256((store.state['run_id']+':'+call_id).encode()).hexdigest()[:24],
            purpose='demoday_observer',arm='right',vision_mode='d435',observation_id=observation_id,
            start_joints_rad=q.tolist(),lift_rad=lift,T_wrist_from_tool=tcp.tolist(),
            R_base_from_tool=tool[:3,:3].tolist(),calibration_id=setup['calibration_id'],
            pick_setup_sha256=hashlib.sha256(json.dumps(setup,sort_keys=True,allow_nan=False).encode()).hexdigest(),
            contact_path=dict(pre_mm=pre.tolist(),end_mm=end.tolist()),
            arrival_mode='reference_settled',observer_distance_base_x_mm=distance*1000,
            result_file='observer-plans/'+call_id+'/result.json')
        (store.path/result['result_file']).parent.mkdir(parents=True,exist_ok=True)
        registry._save_pick_plan(result)
        return result
    raise ValueError('D435 target has no observation approach accepted by the Plan F planner')
