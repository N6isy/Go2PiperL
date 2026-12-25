import math
import pytest
from piper_l_task.bench_j1_turn import BenchJ1Turn
from piper_l_task.lifecycle import Snapshot

def test_guard_preserves_actual_triggering_axis_and_frame_before_raising():
 class Rig:
  t=10.
  def read(self,_):return Snapshot((self.t,)*16,(0.,)*6,(0.,)*6,(0.,0.,0.,0.,math.radians(27.8),0.),(True,)*6,ctrl_mode=1,motion_mode=1)
  def sleep(self,dt):self.t+=dt
 r=Rig();events=[];p=BenchJ1Turn(r,r.read,clock=lambda:r.t,sleep=r.sleep,emit=lambda phase,s:events.append((phase,s)))
 with pytest.raises(RuntimeError,match='J5 reported speed'):p.wait(lambda _:True,timeout=1)
 assert events[0][0]=='SPEED_SAMPLE_PENDING'
 trigger=[s for phase,s in events if phase=='REPORTED_SPEED_LIMIT_EXCEEDED']
 assert len(trigger)==1
 assert math.degrees(trigger[0].velocities[4])==pytest.approx(27.8)
 assert r.t>=10.03  # Real distinct source frames, not the first poll.
