"""Remote ordinary stops must not suppress safe travel; near-body proofs remain."""
import unittest
from types import SimpleNamespace as NS
import numpy as np
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from rclpy.time import Time
from path_audit import AuditGrid
from goal_drive import Driver
from mppi_goal_drive import MppiDriver

class Node(MppiDriver):
 def __init__(self):
  self.target=np.array([2.,0.,0.]);self.mp=np.zeros(3);self.seq=self.seen=1
  self.waypoints=NS(route=NS(running=True,target_index=0,points=[{'type':'stop'}],required_task_ids=lambda:set(),vias=lambda:[]))
  a=np.zeros((100,200),dtype=np.int8);a[50,150]=100
  poly=np.array([[-.1,-.1],[.1,-.1],[.1,.1],[-.1,.1]])
  g=AuditGrid(a,[-1.,-1.],.02,poly);self.grids={'map':(None,g),'odom':(None,g)}
  self.require_dual_origin=self.require_bottom_mark=self.watch_slam=False
  self.route=None;self.request=1.;self.failure=None
 def now(self):return 10.
 def stale_inputs(self):return []
 def motion_poses(self):return self.mp.copy(),self.mp.copy(),9.9
 def cancel(self,why):self.failure=why;self.route=None
 def message(self):
  m=Path();m.header.frame_id='map';m.header.stamp=Time(nanoseconds=10_000_000_000).to_msg()
  # Planner may end at a nearby collision-free pose within its original tolerance.
  for x in np.arange(0.,1.961,.02):
   p=PoseStamped();p.pose.position.x=float(x);p.pose.orientation.w=1.;m.poses.append(p)
  return m

class RemoteStop(unittest.TestCase):
 def test_far_stop_occupied_can_accept_safe_prefix_and_keep_exact_target(self):
  n=Node();Driver.receive(n,n.message())
  self.assertIsNone(n.failure);self.assertIsNotNone(n.route)
  np.testing.assert_array_equal(n.route[-1],n.target)
  self.assertIsNotNone(n.grids['map'][1].inspect(n.target)['first_cell'])
  Driver.checked(n)
 def test_near_stop_still_blocks(self):
  n=Node();n.mp=np.array([1.5,0.,0.])
  with self.assertRaisesRegex(ValueError,'goal_blocked'):Driver.checked(n)
  Driver.receive(n,n.message());self.assertIsNone(n.route);self.assertIsNotNone(n.failure)
 def test_current_body_collision_still_blocks_even_with_remote_stop(self):
  n=Node();n.grids['map'][1].grid[50,50]=100
  with self.assertRaisesRegex(ValueError,'map_footprint_blocked'):Driver.checked(n)
  Driver.receive(n,n.message());self.assertIsNone(n.route)
 def test_remote_obstacle_is_not_ignored_on_near_prefix(self):
  n=Node();n.grids['map'][1].grid[50,65]=100
  Driver.receive(n,n.message());self.assertIsNone(n.route)
 def test_task_handoff_and_single_goal_keep_original_policy(self):
  for kind,running in [('task',True),('stop',False)]:
   n=Node();n.waypoints.route.points[0]['type']=kind;n.waypoints.route.running=running
   with self.assertRaisesRegex(ValueError,'goal_blocked'):Driver.checked(n)
   Driver.receive(n,n.message());self.assertIsNone(n.route)
 def test_other_task_in_route_keeps_original_policy(self):
  n=Node();n.waypoints.route.required_task_ids=lambda:{'point_1'}
  with self.assertRaisesRegex(ValueError,'goal_blocked'):Driver.checked(n)
 def test_base_driver_keeps_original_terminal_policy(self):
  n=Node();self.assertTrue(Driver.goal_occupancy_required(n,n.mp))
 def test_missing_authoritative_pose_cannot_enable_deferral(self):
  n=Node()
  def invalid():raise ValueError('motion_pose_stale_or_invalid')
  n.motion_poses=invalid
  Driver.receive(n,n.message());self.assertIsNone(n.route);self.assertEqual(n.failure,'terminal_sweep_blocked')

if __name__=='__main__':unittest.main()
