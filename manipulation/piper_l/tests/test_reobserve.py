import json
from pathlib import Path
import numpy as np
import pytest
from piper_l_task.model import PiperLModel
from piper_l_task.reobserve import upward_path

def test_upward_path_preserves_horizontal_position_and_moves_away_from_table():
 root=Path(__file__).resolve().parents[1];m=PiperLModel(flange_from_tcp=json.loads((root/'config/tcp_nominal_stock.json').read_text())['flange_from_tcp'])
 q=np.radians([90,109.259,-90.589,.945,74.776,3.254]);start=m.fk(q);n=np.array([0.,0.,1.]);path=upward_path(m,q,n,.018)
 assert m.fk(path[-1])[2,3]-start[2,3]==pytest.approx(.018,abs=.001)
 assert all(np.linalg.norm(m.fk(p)[:2,3]-start[:2,3])<.001 for p in path)
 for rise in (-.01,0,.03,float('nan')):
  with pytest.raises(ValueError):upward_path(m,q,n,rise)
