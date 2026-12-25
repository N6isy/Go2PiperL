import numpy as np
import pytest
from piper_l_task.live_monitor import probe_depth,model_clearances

def test_probe_reports_out_of_domain_without_extrapolating():
    p={'valid_raw_depth_m':[.209,.269],'depth_multiplier':1.022899}
    raw=np.full((20,20),200,dtype=np.uint16)
    assert probe_depth(raw,10,10,.001,p)['corrected_mm'] is None
    raw[:]=250;d=probe_depth(raw,10,10,.001,p)
    assert d['raw_mm']==250 and d['corrected_mm']==pytest.approx(255.72475)
    raw[:]=0;assert probe_depth(raw,10,10,.001,p)['raw_mm'] is None
    with pytest.raises(ValueError):probe_depth(raw,-1,10,.001,p)

def test_clearance_uses_table_plane_not_optical_depth():
    class Model:
        def fk(self,q):
            t=np.diag([1.,-1.,-1.,1.]);t[2,3]=.12;return t
    d=model_clearances(Model(),[],{'normal':[0,0,1],'offset_m':.02})
    assert d['tip_to_table_mm']==pytest.approx(140)
    assert d['tool_tilt_deg']==0
