"""Offline structural tests; no ROS or physical robot needed."""
import importlib.util
import json
from pathlib import Path
import sys
import types
import numpy as np
import hashlib
import pytest
from piper_l_task.cube_grasp import cube_from_report


def load_checker():
    path=Path(__file__).resolve().parents[1]/'tools/check_full_grasp_moveit.py'
    spec=importlib.util.spec_from_file_location('check_full_grasp_moveit',str(path))
    module=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class FakeModel:
    def validate(self,q):
        if len(q)!=6 or not all(np.isfinite(q)):raise ValueError('bad joints')
        return np.array(q,dtype=float)


def test_fixed_zucchini_command_models_conditional_contact_and_keeps_real_command():
    checker=load_checker()
    p=json.loads((Path(__file__).resolve().parent/'fixtures'/'proposal.json').read_text())
    p['cube']=dict(class_name='zucchini',contact_width_m=.031)
    p['stages'][4]['target_width_m']=.006
    stages=checker.dense_phases(p,FakeModel())
    close=next(s for s in stages if s['name']=='close_on_cube')
    assert close['width']==pytest.approx(.029)
    assert min(close['widths'])==pytest.approx(.029)
    assert p['stages'][4]['target_width_m']==.006
    p['stages'][4]['target_width_m']=.018
    with pytest.raises(ValueError):checker.dense_phases(p,FakeModel())


def test_bowl_zero_close_models_rim_contact_and_keeps_empty_closure_unverified():
    checker=load_checker()
    p=json.loads((Path(__file__).resolve().parent/'fixtures'/'proposal.json').read_text())
    p['cube']=dict(class_name='bowl',contact_width_m=.009)
    p['stages'][4]['target_width_m']=0.
    stages=checker.dense_phases(p,FakeModel())
    close=next(s for s in stages if s['name']=='close_on_cube')
    assert close['width']==pytest.approx(.007)
    assert p['stages'][4]['target_width_m']==0.
    p['stages'][4]['target_width_m']=.002
    with pytest.raises(ValueError,match='fixed D1'):checker.dense_phases(p,FakeModel())


def test_original_proposal_structure():
    checker=load_checker()
    proposal=json.loads((Path(__file__).resolve().parent/'fixtures'/'proposal.json').read_text())
    stages=checker.dense_phases(proposal,FakeModel())
    assert len(stages)==9
    assert sum(len(s['dense']) for s in stages)>124
    assert stages[0]['width']==.06
    assert stages[4]['width']==.048
    assert stages[7]['width']==.06
    assert all(len(s['dense'])>0 for s in stages)


def test_discontinuous_phase_rejected():
    checker=load_checker()
    proposal=json.loads((Path(__file__).resolve().parent/'fixtures'/'proposal.json').read_text())
    proposal['stages'][2]['from_joints_rad'][0]+=0.02
    try:checker.dense_phases(proposal,FakeModel())
    except ValueError as exc:assert 'phase start' in str(exc)
    else:raise AssertionError('discontinuous start was accepted')


def test_oversized_joint_step_rejected():
    checker=load_checker()
    proposal=json.loads((Path(__file__).resolve().parent/'fixtures'/'proposal.json').read_text())
    proposal['stages'][1]['command_joints_rad'][0][0] += 0.1
    try:checker.dense_phases(proposal,FakeModel())
    except ValueError as exc:assert '1deg' in str(exc)
    else:raise AssertionError('unbounded command accepted')


def test_unreviewed_force_rejected():
    checker=load_checker()
    proposal=json.loads((Path(__file__).resolve().parent/'fixtures'/'proposal.json').read_text())
    proposal['stages'][4]['force_n']=10
    try:checker.dense_phases(proposal,FakeModel())
    except ValueError as exc:assert 'force' in str(exc)
    else:raise AssertionError('unreviewed force accepted')


def test_dynamic_checker_uses_full_cube_not_narrow_depth_patch_and_rejects_shrunk_proposal(tmp_path):
    checker=load_checker();checker.ROOT=tmp_path
    (tmp_path/'config').mkdir();tcp=tmp_path/'config/tcp_nominal_stock.json';tcp.write_text('{}')
    mesh=tmp_path/'mount.stl';mesh.write_text('dummy')
    cam=tmp_path/'camera.json';cam.write_text(json.dumps(dict(boxes=[{}],meshes=[dict(mesh_file=str(mesh))])))
    obj=dict(target_class='yellow_cube',status='GEOMETRY_PROPOSAL_ONLY',
        table=dict(normal=[0,0,1],offset_m=0,support_ratio=1,p95_residual_m=.001),
        object_geometry=dict(surface_center_m=[0,.3,.05],axis=[1,0,0],width_m=.05),
        geometry_quality=dict(top_sides_m=[.0503,.0349,.0503,.0349]))
    report=tmp_path/'object.json';report.write_text(json.dumps(obj))
    proposal=dict(kind='PIPER_L_FULL_GRASP_OFFLINE_PROPOSAL',units='m_rad',schema_version=2,
        hardware_execution_permitted=False,stage_count=9,stages=[dict(phase=n) for n in checker.DYNAMIC_PHASES],
        source_files_sha256={'config/tcp_nominal_stock.json':checker.sha(tcp),'object.json':checker.sha(report)},
        cube=cube_from_report(obj))
    p=tmp_path/'proposal.json';p.write_text(json.dumps(proposal))
    values=checker.verify_source(p,report,cam)
    assert values[-1]==pytest.approx(.0503)
    proposal['cube']['dimensions_m'][1]=.0349;p.write_text(json.dumps(proposal))
    with pytest.raises(ValueError,match='differs'):checker.verify_source(p,report,cam)


def test_call_validity_batch_preserves_exact_order_and_fails_closed_on_timeout():
    checker = load_checker()
    pending = []

    class FakeFuture:
        def __init__(self, idx, never_done=False):
            self.idx = idx
            self.never_done = never_done
            self._done = False

        def done(self):
            return self._done

        def result(self):
            return dict(index=self.idx) if self._done else None

    class FakeClient:
        def __init__(self, stall_at=None, drop_once_at=None):
            self.stall_at = stall_at
            self.drop_once_at = drop_once_at
            self.dropped_already = set()
            self.max_unfinished_seen = 0

        def call_async(self, req):
            active = sum(1 for f in pending if not f.done() and not f.never_done)
            self.max_unfinished_seen = max(self.max_unfinished_seen, active + 1)
            drop_this = (req == self.drop_once_at and req not in self.dropped_already)
            if drop_this:
                self.dropped_already.add(req)
            fut = FakeFuture(req, never_done=(req == self.stall_at or drop_this))
            pending.append(fut)
            return fut

    clock = [0.0]
    client = FakeClient(drop_once_at=13)

    def spin_once(dt):
        clock[0] += dt
        for f in pending:
            if not f.never_done:
                f._done = True

    reqs = list(range(70))
    out = checker.call_validity_batch(
        spin_once, client, reqs, batch_size=32, timeout_sec=0.2, monotonic_fn=lambda: clock[0]
    )
    # 即使传入 batch_size=32 也必须硬限幅 <=6（< ROS2 depth=10），且单次丢包 #13 自动重试自愈
    assert client.max_unfinished_seen <= 6
    assert 13 in client.dropped_already
    assert [r['index'] for r in out] == reqs

    pending.clear()
    stall_client = FakeClient(stall_at=5)
    with pytest.raises(TimeoutError, match='timed out'):
        checker.call_validity_batch(
            spin_once, stall_client, list(range(10)), batch_size=6, timeout_sec=0.1, monotonic_fn=lambda: clock[0]
        )
