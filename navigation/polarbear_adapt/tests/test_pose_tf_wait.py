"""A TF arrival race must not turn an unexpired real measurement into empty pose."""
import copy,unittest
from types import SimpleNamespace as NS
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.time import Time
from tf2_ros import ExtrapolationException,ConnectivityException
from chassis_pose import PoseAuthority
from chassis_pose_policy import PosePolicy


class Authority:
 publish=PoseAuthority.publish
 publish_invalid=PoseAuthority.publish_invalid
 def __init__(self):
  self.tick=20_000_000_000;self.policy=PosePolicy();self.latest=Odometry();self.latest.pose.pose.orientation.w=1.
  self.awaiting=None;self.after=None;self.last_valid=None;self.sent=[];self.pub=NS(publish=self.sent.append)
  self.transform=TransformStamped();self.transform.transform.rotation.w=1.
  self.error=None;self.buffer=NS(lookup_transform=self.lookup)
 def get_clock(self):return NS(now=lambda:Time(nanoseconds=self.tick))
 def lookup(self,*args):
  if self.error:raise self.error
  return self.transform
 def good(self):
  for age in (.4,.3,.2):
   self.latest.header.stamp=Time(nanoseconds=self.tick-round(age*1e9)).to_msg();self.publish()
  return copy.deepcopy(self.sent[-1])


class PoseTFWait(unittest.TestCase):
 def test_future_tf_race_keeps_original_valid_source_and_recovery_count(self):
  n=Authority();before=n.good();self.assertEqual(len(before.poses),2)
  n.latest.header.stamp=Time(nanoseconds=19_900_000_000).to_msg()
  n.error=ExtrapolationException('Requested time is one microsecond newer than latest transform')
  count=n.policy.count;n.publish()
  self.assertEqual(n.sent[-1],before);self.assertEqual(n.policy.count,count)
  n.error=None;n.publish();self.assertEqual(len(n.sent[-1].poses),2)
  self.assertEqual(n.sent[-1].header.stamp,n.latest.header.stamp)

 def test_tf_wait_does_not_refresh_timestamp_or_extend_one_second_budget(self):
  n=Authority();before=n.good();n.error=ExtrapolationException('TF not received yet')
  n.tick=20_800_000_000;n.publish();self.assertEqual(n.sent[-1],before)
  n.tick=20_800_000_001;n.publish();self.assertEqual(n.sent[-1].poses,[])
  self.assertIsNone(n.last_valid)

 def test_missing_connectivity_and_invalid_quaternion_still_withdraw_immediately(self):
  for error in (ConnectivityException('missing map alignment'),ValueError('invalid alignment')):
   n=Authority();n.good();n.error=error;n.publish()
   self.assertEqual(n.sent[-1].poses,[]);self.assertFalse(n.policy.valid)

 def test_startup_and_reset_cannot_use_previous_valid_snapshot(self):
  n=Authority();n.error=ExtrapolationException('startup TF unavailable');n.publish();self.assertEqual(n.sent[-1].poses,[])
  n=Authority();n.good();n.policy.reset();n.publish_invalid();n.error=ExtrapolationException('relocalizing');n.publish()
  self.assertEqual(n.sent[-1].poses,[]);self.assertIsNone(n.last_valid)

 def test_clock_reversal_still_invalidates_cached_source(self):
  n=Authority();n.good();n.error=ExtrapolationException('TF delayed');n.tick-=1;n.publish()
  self.assertEqual(n.sent[-1].poses,[])


if __name__=='__main__':unittest.main()
