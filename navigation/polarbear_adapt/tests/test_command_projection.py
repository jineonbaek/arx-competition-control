"""A blocked combined effort can retain a fully audited subset of its axes."""
import json,math,unittest
from pathlib import Path
import numpy as np
from path_audit import AuditGrid
from mppi_trial.speed_profile import safe_command,command_sweeps,command_audit

class CommandProjection(unittest.TestCase):
 def grid(self):
  c=json.loads(Path(__file__).resolve().parents[1].joinpath('footprint.json').read_text())
  poly=np.array(c['polygon_m']);poly+=np.sign(poly)*c['padding_m']
  a=np.zeros((300,400),dtype=np.int8);origin=np.array([-7.,-4.]);xy=np.array([-5.09,-1.45]);i,j=np.floor((xy-origin)/.02).astype(int);a[j,i]=100
  return AuditGrid(a,origin,.02,poly)
 def setUp(self):
  self.pose=np.array([-4.943047272892702,-2.1259078258463666,.9881758917300484])
  self.command=np.array([.14,.09,.08]);self.measured=np.zeros(3)
 def test_blocked_combined_command_retains_only_safe_requested_axes(self):
  grid=self.grid();scenes=[('map',grid,self.pose),('odom',grid,self.pose)]
  self.assertTrue(any(command_audit(grid,s)['first'] for s in command_sweeps(self.pose,self.command,self.measured)))
  result=safe_command(scenes,self.command,self.measured)
  self.assertGreater(np.linalg.norm(result),0.)
  self.assertTrue(np.all((result==0.)|(result==self.command)))
  for sweep in command_sweeps(self.pose,result,self.measured):self.assertIsNone(command_audit(grid,sweep)['first'])
 def test_clear_command_is_unchanged(self):
  grid=self.grid();grid.grid[:]=0
  np.testing.assert_array_equal(safe_command([('map',grid,self.pose)],self.command,self.measured),self.command)
 def test_measured_collision_cannot_be_removed_by_projection(self):
  grid=self.grid();measured=np.array([.25,.2,0.])
  with self.assertRaisesRegex(ValueError,'map_sweep_blocked'):
   safe_command([('map',grid,self.pose)],self.command,measured)
 def test_unknown_and_second_map_are_still_blocking(self):
  free=self.grid();free.grid[:]=0;blocked=self.grid();blocked.grid[:]=-1
  with self.assertRaisesRegex(ValueError,'odom_sweep_blocked'):
   safe_command([('map',free,self.pose),('odom',blocked,self.pose)],self.command,self.measured)

if __name__=='__main__':unittest.main()
