"""Full-route geometry must run outside the ROS/control interpreter's GIL."""
import os,time,unittest
import numpy as np
from async_path_audit import AsyncAuditor,AuditPending
from path_audit import AuditGrid


class AuditProcess(unittest.TestCase):
 def test_worker_has_independent_interpreter(self):
  auditor=AsyncAuditor()
  try:self.assertNotEqual(auditor.executor.submit(os.getpid).result(timeout=10),os.getpid())
  finally:auditor.close()

 def test_free_blocked_and_unknown_results_match_original_geometry(self):
  auditor=AsyncAuditor();poly=np.array([[-.1,-.1],[.1,-.1],[.1,.1],[-.1,.1]])
  route=np.array([[0.,0.,0.],[.6,0.,.2]])
  try:
   for owner,value in enumerate((0,100,-1)):
    data=np.zeros((100,100),dtype=np.int8);data[50,65]=value
    grid=AuditGrid(data,[-1,-1],.02,poly);expected=grid.along(route)
    end=time.monotonic()+10
    while True:
     try:result=auditor.check(grid,route,'map',owner);break
     except AuditPending:
      self.assertLess(time.monotonic(),end);time.sleep(.01)
    self.assertEqual(result,expected)
   changed=data.copy();changed[50,65]=0;grid=AuditGrid(changed,[-1,-1],.02,poly)
   self.assertIsNone(auditor.cached(grid,route,'map',2))
  finally:auditor.close()


if __name__=='__main__':unittest.main()
