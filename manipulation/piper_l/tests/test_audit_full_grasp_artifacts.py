"""Offline checks, no CAN/SDK required. Run from repo root with pytest or unittest."""
import copy
import importlib.util
import json
import math
from pathlib import Path
import unittest
import tempfile

SCRIPT = Path(__file__).resolve().parents[1] / 'tools' / 'audit_full_grasp_artifacts.py'
spec = importlib.util.spec_from_file_location('audit_full_grasp_artifacts',SCRIPT)
audit = importlib.util.module_from_spec(spec)
spec.loader.exec_module(audit)

class TestOfflineAudit(unittest.TestCase):
    def setUp(self):
        self.proposal=json.loads((Path(__file__).parent / "fixtures" / "20261030_offline_proposal.json").read_text())

    def test_bad_joint_step_rejected(self):
        if not self.proposal: self.skipTest('Review fixture not installed')
        p=copy.deepcopy(self.proposal)
        arm=next(s for s in p['stages'] if s['type']=='ARM_JOINT_PROPOSAL')
        arm['command_joints_rad'][0][0]+=math.radians(5)
        with self.assertRaises(ValueError):audit.check_proposal(p)

    def test_valid_review_proposal(self):
        if not self.proposal:self.skipTest('Review fixture not installed')
        out=audit.check_proposal(self.proposal)
        self.assertEqual(out['arm_command_count'],124)

    def test_changed_historical_source_rejected(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp)
            (root/'sample.txt').write_text('original')
            p={'source_files_sha256':{str(i):'0'*64 for i in ['sample.txt','a','b','c']}}
            with self.assertRaises((FileNotFoundError,ValueError)):
                audit.validate_source_hashes(p,root)

    def test_observing_is_not_equivalent_to_disabled(self):
        h=dict(fault=None,missing=[],stale=[],controller_raw=[1,0,1,0,0,0,0],
             driver_flags={str(i):64 for i in range(1,7)},
             joint_pairs_deg={'2A5':[0,0], '2A6':[0,0], '2A7':[0,0]},
             gripper=['width',.0946,0.,0],lifecycle={'state':'observing'})
        p={'start_joints_rad':[0]*6,'initial_gripper_width_m':.0946}
        r=audit.audit_feedback(h,p)
        self.assertNotIn('ARM_SIX_AXES_NOT_CONFIRMED_ENABLED',r['blockers'])
        self.assertIn('GRIPPER_NOT_ENABLED',r['blockers'])

if __name__=='__main__':unittest.main()
