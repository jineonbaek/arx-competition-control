"""Fresh independent reception must survive a busy main callback queue."""
import time,unittest
from unittest.mock import patch
from types import SimpleNamespace as NS
import numpy as np
from geometry_msgs.msg import Pose,PoseArray,TwistStamped
from nav_msgs.msg import OccupancyGrid,Odometry
from std_msgs.msg import Bool,String
from rclpy.time import Time
from chassis_pose_policy import SnapshotLease
from goal_drive import Driver
from mppi_goal_drive import MppiDriver


class Inputs(MppiDriver):
 def __init__(self):
  self.samples={};self.tf_receiver=NS(input_snapshot=lambda:self.samples.copy())
  self.pose_snapshot=None;self.pose_lease=SnapshotLease(max_age_ns=1_000_000_000)
  self.sensor={};self.sensor_received={};self.grids={};self.mppi_received={}
  self.poly=np.array([[-.1,-.1],[.1,-.1],[.1,.1],[-.1,.1]])
 def get_clock(self):return NS(now=lambda:NS(nanoseconds=20_000_000_000))
 def pose_message(self,source):
  m=PoseArray();m.header.frame_id='map';m.header.stamp=Time(nanoseconds=round(source*1e9)).to_msg()
  for _ in range(2):p=Pose();p.orientation.w=1.;m.poses.append(p)
  return m


class ExecutorInputs(unittest.TestCase):
 def promote(self,n):
  with patch('axis_trial.AxisTrial.spin'),patch('mppi_goal_drive.rclpy.ok',return_value=False):n.spin(.01)

 def test_fresh_source_replaces_expired_main_queue_copy(self):
  n=Inputs();Driver.receive_chassis_snapshot(n,n.pose_message(18.8))
  n.samples={'pose':(10.,n.pose_message(19.8))}
  self.promote(n)
  self.assertAlmostEqual(n.motion_poses()[2],19.8)

 def test_expired_or_future_independent_source_is_still_rejected(self):
  for source in (18.999,20.01):
   n=Inputs();n.samples={'pose':(10.,n.pose_message(source))}
   self.promote(n)
   with self.assertRaisesRegex(ValueError,'motion_pose_stale_or_invalid'):n.motion_poses()

 def test_invalid_source_withdraws_and_old_frame_cannot_revive(self):
  n=Inputs();n.samples={'pose':(10.,n.pose_message(19.8))};self.promote(n);n.motion_poses()
  invalid=n.pose_message(19.9);invalid.poses=[];n.samples={'pose':(10.1,invalid)}
  self.promote(n)
  with self.assertRaisesRegex(ValueError,'motion_pose_stale_or_invalid'):n.motion_poses()
  n.samples={'pose':(10.2,n.pose_message(19.8))}
  self.promote(n)
  with self.assertRaisesRegex(ValueError,'motion_pose_stale_or_invalid'):n.motion_poses()
  n.samples={'pose':(10.3,n.pose_message(19.9))};self.promote(n);self.assertAlmostEqual(n.motion_poses()[2],19.9)

 def test_final_proof_keeps_same_source_requirement(self):
  n=Inputs();n.samples={'pose':(10.,n.pose_message(19.8))};self.promote(n);source=n.motion_poses()[2]
  n.samples={'pose':(10.1,n.pose_message(19.9))}
  n.refresh_inputs();n.validate_motion_proof(source)
  self.promote(n)
  with self.assertRaisesRegex(ValueError,'motion_pose_changed_during_proof'):n.validate_motion_proof(source)

 def test_receipt_times_and_source_stamps_are_not_refreshed_by_consumption(self):
  n=Inputs();odom=Odometry();odom.header.stamp=Time(nanoseconds=19_800_000_000).to_msg()
  sdk=TwistStamped();sdk.header.stamp=odom.header.stamp
  n.samples={'odom':(9.5,odom),'sdk':(9.6,sdk),'status':(9.7,String(data='velocity_stale')),'inputs':(9.8,Bool(data=False))}
  n.refresh_inputs();n.refresh_inputs()
  self.assertEqual(n.sensor_received['/localization/odometry'],9.5)
  self.assertEqual(n.sensor['/localization/odometry'],odom.header.stamp)
  self.assertEqual(n.mppi_received['sdk'],(9.6,sdk))
  self.assertEqual(n.mppi_received['status'][1].data,'velocity_stale')
  self.assertFalse(n.mppi_received['inputs'][1].data)

 def test_costmaps_keep_original_frames_source_times_and_obstacles(self):
  n=Inputs()
  for frame in ('map','odom'):
   m=OccupancyGrid();m.header.frame_id=frame;m.header.stamp=Time(nanoseconds=19_800_000_000).to_msg()
   m.info.width=m.info.height=3;m.info.resolution=1.;m.info.origin.orientation.w=1.;m.data=[0]*9;m.data[4]=100
   n.samples['map' if frame=='map' else 'odom_grid']=(10.,m)
  n.refresh_inputs(include_geometry=True)
  for frame in ('map','odom'):
   stamp,grid=n.grids[frame];self.assertEqual(stamp,n.samples['map' if frame=='map' else 'odom_grid'][1].header.stamp)
   self.assertEqual(grid.inspect([1.5,1.5,0.])['lethal'],1)

 def test_map_replacement_waits_for_spin_boundary(self):
  n=Inputs();m=OccupancyGrid();m.header.frame_id='map';m.header.stamp=Time(nanoseconds=19_800_000_000).to_msg()
  m.info.width=m.info.height=3;m.info.resolution=1.;m.info.origin.orientation.w=1.;m.data=[0]*9
  n.samples={'map':(10.,m)};n.refresh_inputs(include_geometry=True);before=n.grids['map']
  newer=OccupancyGrid();newer.header=m.header;newer.info=m.info;newer.data=[100]*9
  n.samples={'map':(10.1,newer)};n.refresh_inputs();self.assertIs(n.grids['map'],before)
  n.refresh_inputs(include_geometry=True);self.assertEqual(n.grids['map'][1].inspect([1.5,1.5,0.])['lethal'],1)

 def test_ros_reception_advances_without_spinning_main_node_and_still_expires(self):
  import rclpy
  from rclpy.context import Context
  from rclpy.node import Node
  from rclpy.qos import QoSProfile,DurabilityPolicy
  from tf2_ros import Buffer
  from executor_tf import TFReceiver
  context=Context();rclpy.init(context=context,domain_id=199)
  producer=Node('executor_input_test',context=context);receiver=None
  try:
   qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
   pub=producer.create_publisher(PoseArray,'/executor_input_test/pose',qos)
   receiver=TFReceiver(Buffer(),context,input_topics=[('pose',PoseArray,'/executor_input_test/pose',qos)])
   n=Inputs();n.tf_receiver=receiver;n.get_clock=producer.get_clock
   now=producer.get_clock().now().nanoseconds
   Driver.receive_chassis_snapshot(n,n.pose_message((now-1_200_000_000)/1e9))
   end=time.monotonic()+5
   while pub.get_subscription_count()==0 and time.monotonic()<end:time.sleep(.02)
   self.assertGreater(pub.get_subscription_count(),0)
   for _ in range(10):
    msg=n.pose_message(producer.get_clock().now().nanoseconds/1e9)
    pub.publish(msg);time.sleep(.04)
   self.assertIsNone(n.pose_snapshot)
   self.promote(n)
   source=n.motion_poses()[2]
   self.assertLess(producer.get_clock().now().nanoseconds/1e9-source,.3)
   time.sleep(1.05)
   with self.assertRaisesRegex(ValueError,'motion_pose_stale_or_invalid'):n.motion_poses()
  finally:
   if receiver is not None:receiver.close()
   producer.destroy_node();context.shutdown()


if __name__=='__main__':unittest.main()
