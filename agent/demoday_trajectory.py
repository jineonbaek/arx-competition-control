"""Bind Demo Day references to the held command using the existing tracking bound."""
import numpy as np
from .grasp_path import TimedJointPath
from .held_placement_geometry import loaded_trajectory_plan


def prepare_trajectory(controller,plan,*,timing_limits,tcp,record):
    driver=controller.adapter.trajectory_status('right')
    state=controller.snapshot();q=state['arms']['right']['joints'];height=state['body']['height']
    config=controller.config['arms']['right']
    bound=config['trajectory_policy']['tracking_tolerance_deg']
    adjusted,offset=loaded_trajectory_plan(plan,q,driver or {},config['joint_limits_deg'],max_offset_deg=bound)
    points=adjusted['joint_waypoints_rad'];model=controller.models['right']
    chain=[q]+points
    if not all(model.check(a,b,height)['clear'] for a,b in zip(chain,points)):
        raise ValueError('DemoDay retained-reference arm sweep rejected')
    tcp=np.asarray(tcp,float)
    path=TimedJointPath(points,model.reach+np.linalg.norm(tcp[:3,3]),
        tcp_position=lambda angles:(model.wrist_transform(angles,height)@tcp)[:3,3],**timing_limits)
    # Recheck FK timing after the shift, preserving any longer original segment.
    durations=np.maximum(np.diff(path.times),np.diff(plan['time_from_start_s']))
    adjusted['time_from_start_s']=np.r_[0.,np.cumsum(durations)].tolist()
    adjusted['reference_policy']='demoday_tracking'
    record(dict(driver_instance=driver['driver_instance'],command_epoch=driver['command_epoch'],
        measured_joints_rad=list(q),held_reference_rad=driver['joint_reference_rad'],
        first_command_rad=points[0],offset_deg=np.degrees(offset).tolist(),
        tracking_limit_deg=bound))
    return adjusted,driver
