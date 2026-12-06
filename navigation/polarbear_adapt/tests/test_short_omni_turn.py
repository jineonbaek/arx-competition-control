"""A real near-T1 turn obstruction has a free translate-then-turn connection."""
import json,unittest
from pathlib import Path
from types import SimpleNamespace as NS
import numpy as np
from rclpy.time import Time
from path_audit import AuditGrid,planar
from plan_only import Planner

class ShortOmniTurn(unittest.TestCase):
 def setUp(self):
  c=json.loads(Path(__file__).resolve().parents[1].joinpath('footprint.json').read_text())
  poly=np.array(c['polygon_m']);poly+=np.sign(poly)*c['padding_m']
  origin=np.array([-7.,-4.]);a=np.zeros((300,400),dtype=np.int8)
  i,j=np.floor((np.array([-4.23,-2.55])-origin)/.02).astype(int);a[j,i]=100
  self.grid=AuditGrid(a,origin,.02,poly)
  self.start=np.array([-4.6431683461534625,-2.5213187672064996,1.8469767900786838])
  self.goal=np.array([-4.667799964905653,-2.9283139636030238,.23433709095773927])
  self.paths=[];self.reports=[];self.vias=[]
  self.n=NS(vias=lambda:self.vias,dock=None,path_pub=NS(publish=lambda m:self.paths.append(m)),mark=lambda *a:None,report=lambda *a,**k:self.reports.append((a,k)),get_clock=lambda:NS(now=lambda:NS(to_msg=lambda:Time(nanoseconds=10_000_000_000).to_msg())))
 def run_path(self):return Planner.short_omni_path(self.n,self.start,self.goal,self.grid,{})
 def test_translation_then_turn_avoids_real_intermediate_rotation_collision(self):
  self.assertIsNotNone(self.grid.along([self.start,self.goal])['first'])
  self.assertTrue(self.run_path());poses=np.array([planar(p.pose) for p in self.paths[-1].poses])
  self.assertIsNone(self.grid.along(poses)['first']);np.testing.assert_allclose(poses[-1],self.goal)
  turning=poses[np.abs(poses[:,2]-self.start[2])>1e-8]
  np.testing.assert_allclose(turning[:,:2],np.tile(self.goal[:2],(len(turning),1)))
 def test_unknown_space_and_all_blocked_connections_are_rejected(self):
  self.grid.grid[:]=-1;self.assertFalse(self.run_path());self.assertEqual(self.paths,[])
 def test_vias_docking_and_long_routes_still_use_existing_planner(self):
  self.vias=[{'id':'via'}];self.assertFalse(self.run_path());self.vias=[]
  self.n.dock=self.goal;self.assertFalse(self.run_path());self.n.dock=None
  self.goal=np.array([-4.,-1.,0.]);self.assertFalse(self.run_path())

if __name__=='__main__':unittest.main()
