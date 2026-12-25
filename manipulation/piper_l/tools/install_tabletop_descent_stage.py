#!/usr/bin/env python3
"""One-time, fail-closed installation for a supervised first-descent bench stage.

No SDK or CAN access. Checks exact source anchors, creates backups, compiles before
replacing the original. Never modifies existing hover/collision code semantics.
"""
import argparse
import ast
import datetime
from pathlib import Path
import shutil
import sys

ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / 'tools/run_bench_home.py'


def replace_once(src, needle, replacement):
    count = src.count(needle)
    if count != 1:
        raise RuntimeError(f'expected exact one anchor, got {count}: {needle[:120]!r}')
    return src.replace(needle, replacement, 1)


def patch(src):
    src = replace_once(src,
        'from piper_l_task.bench_tabletop_hover import BenchTabletopHover\n',
        'from piper_l_task.bench_tabletop_hover import BenchTabletopHover\n'
        'from piper_l_task.bench_tabletop_descent import BenchTabletopDescent\n'
        'from tools.prepare_tabletop_descent_manifest import verify as verify_descent_source\n')
    src = replace_once(src,
        "'tabletop-observe','tabletop-hover'), default='prepare')",
        "'tabletop-observe','tabletop-hover','tabletop-descent'), default='prepare')")
    src = replace_once(src,
        "    p.add_argument('--hover-plan',type=Path)\n",
        "    p.add_argument('--hover-plan',type=Path)\n"
        "    p.add_argument('--descent-plan',type=Path)\n")
    src = replace_once(src,
        "token = ('SUPERVISED_PIPER_L_TABLETOP_NO_CONTACT' if a.stage=='tabletop-hover' else",
        "token = ('SUPERVISED_PIPER_L_TABLETOP_DESCENT_10MM_NO_CONTACT' if a.stage=='tabletop-descent' else\n"
        "             'SUPERVISED_PIPER_L_TABLETOP_NO_CONTACT' if a.stage=='tabletop-hover' else")
    marker = "    if a.execute and (a.speed_percent != 1 or a.stage == 'home'):"
    validation = '''    descent=None
    if a.stage=='tabletop-descent':
        if a.descent_plan is None:
            p.error('separately reviewed first-descent manifest required')
        descent=json.loads(a.descent_plan.read_text(encoding='utf-8'))
        if (descent.get('kind')!='TABLETOP_FIRST_DESCENT_10MM_SUPERVISED'
            or descent.get('operation')!='FIRST_10MM_NO_CONTACT_DESCENT'
            or descent.get('units')!='m_rad' or descent.get('gripper_operation') is not False
            or descent.get('hardware_execution_permitted') is not False
            or descent.get('authorization')!='SUPERVISED ONLY; RUNNER MUST RECHECK FRESH STATE; NO AUTOMATIC EXECUTION'):
            p.error('only first10mm no-contact descent plan is supported')
        root=Path(__file__).resolve().parents[1]
        src_candidate=Path(descent['source_candidate']).resolve(strict=True)
        src_collision=Path(descent['collision_report']).resolve(strict=True)
        src_camera=Path(descent['camera_profile']).resolve(strict=True)
        if (hashlib.sha256(src_candidate.read_bytes()).hexdigest()!=descent['source_candidate_sha256']
            or hashlib.sha256(src_collision.read_bytes()).hexdigest()!=descent['collision_report_sha256']
            or hashlib.sha256(src_camera.read_bytes()).hexdigest()!=descent['camera_profile_sha256']):
            p.error('descent source/collision/camera hash changed')
        candidate=json.loads(src_candidate.read_text(encoding='utf-8'))
        check=json.loads(src_collision.read_text(encoding='utf-8'))
        candidate['_file']=src_candidate
        verify_descent_source(candidate,check,src_camera)
        candidate.pop('_file')
        for k in ('start_joints_rad','goal_joints_rad','command_joints_rad',
                  'gripper_width_m','camera_stamp_s','actual_descent_m',
                  'min_clearance_tcp_only_m','max_lateral_drift_m',
                  'max_orientation_change_deg'):
            if descent.get(k)!=candidate.get(k):
                p.error('descent reviewed candidate differs from execution manifest: '+k)
        if descent['source_sha256']!=candidate['source_sha256']:
            p.error('descent source hashes changed')
        for name,digest in descent['source_sha256'].items():
            path=(root/name).resolve()
            if not path.is_relative_to(root) or hashlib.sha256(path.read_bytes()).hexdigest()!=digest:
                p.error('descent calibration/geometry input changed: '+name)
        if (not math.isclose(descent['actual_descent_m'],.01,abs_tol=.0008)
            or descent['min_clearance_tcp_only_m'] < .075):
            p.error('descent corridor mismatch')
        # The operator has explicitly confirmed the static scene is unchanged.
        # A fresh CAN/joint/gripper start state and live camera are still mandatory.
'''
    src = replace_once(src, marker, validation + marker)
    src = replace_once(src,
        "            if a.stage=='tabletop-hover':\n                expected=hover['goal_joints_rad'] if a.hover_return else hover['start_joints_rad']\n                if (len(expected)!=6 or max(abs(a-b) for a,b in zip(s.joints,expected))>math.radians(.15)\n                    or gripper[0]!='width' or abs(gripper[1]-hover['gripper_width_m'])>.001):\n                    raise ValueError('actual arm/gripper differs from the reviewed no-contact hover start')",
        "            if a.stage in ('tabletop-hover','tabletop-descent'):\n"
        "                active_plan=hover if a.stage=='tabletop-hover' else descent\n"
        "                expected=(hover['goal_joints_rad'] if a.hover_return else hover['start_joints_rad']) if a.stage=='tabletop-hover' else descent['start_joints_rad']\n"
        "                if (len(expected)!=6 or max(abs(x-y) for x,y in zip(s.joints,expected))>math.radians(.15)\n"
        "                    or gripper[0]!='width' or abs(gripper[1]-active_plan['gripper_width_m'])>.001):\n"
        "                    raise ValueError('actual arm/gripper differs from reviewed no-contact path start')")
    src = replace_once(src,
        "            if a.stage=='tabletop-hover': pass\n",
        "            if a.stage in ('tabletop-hover','tabletop-descent'): pass\n")
    src = replace_once(src,
        "if name=='tabletop_view_ready' and a.stage=='tabletop-hover':",
        "if name=='tabletop_view_ready' and a.stage in ('tabletop-hover','tabletop-descent'):")
    src = replace_once(src,
        "                if a.stage=='tabletop-hover':\n                    grip=store.view()[0].get(GRIPPER_ID)\n                    if grip is None or grip.values[0]!='width' or abs(grip.values[1]-hover['gripper_width_m'])>.002:",
        "                if a.stage in ('tabletop-hover','tabletop-descent'):\n"
        "                    grip=store.view()[0].get(GRIPPER_ID)\n"
        "                    expected_width=(hover if a.stage=='tabletop-hover' else descent)['gripper_width_m']\n"
        "                    if grip is None or grip.values[0]!='width' or abs(grip.values[1]-expected_width)>.002:")
    src = replace_once(src,
        "policy = (BenchTabletopHover if a.stage=='tabletop-hover' else",
        "policy = (BenchTabletopDescent if a.stage=='tabletop-descent' else BenchTabletopHover if a.stage=='tabletop-hover' else")
    src = replace_once(src,
        "            if a.stage=='tabletop-hover': controller.hover(hover,reverse=a.hover_return)\n",
        "            if a.stage=='tabletop-hover': controller.hover(hover,reverse=a.hover_return)\n"
        "            elif a.stage=='tabletop-descent': controller.descend(descent)\n")
    src = replace_once(src,
        "emit('TABLETOP_VIEW_PAUSED_LAST_STATIONARY_TARGET_HELD' if a.stage=='tabletop-hover'\n                    else 'CALIBRATION_VIEW_PAUSED_LAST_STATIONARY_TARGET_HELD',{})",
        "emit('TABLETOP_DESCENT_VIEW_PAUSED_LAST_STATIONARY_TARGET_HELD' if a.stage=='tabletop-descent'\n"
        "                    else 'TABLETOP_VIEW_PAUSED_LAST_STATIONARY_TARGET_HELD' if a.stage=='tabletop-hover'\n"
        "                    else 'CALIBRATION_VIEW_PAUSED_LAST_STATIONARY_TARGET_HELD',{})")
    ast.parse(src)
    return src


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--apply',action='store_true')
    a=p.parse_args()
    original=SOURCE.read_text(encoding='utf-8')
    if 'tabletop-descent' in original:
        raise RuntimeError('descent stage already appears in runner; no automatic replacement')
    result=patch(original)
    if not a.apply:
        print('PREVIEW_OK: source anchors match, updated script parses; run --apply to install')
        return
    stamp=datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
    backup=SOURCE.with_suffix('.py.backup_first_descent_'+stamp)
    if backup.exists():
        raise FileExistsError(backup)
    shutil.copy2(SOURCE,backup)
    temp=SOURCE.with_suffix('.py.descent_tmp')
    if temp.exists():
        raise FileExistsError(temp)
    try:
        temp.write_text(result,encoding='utf-8')
        compile(temp.read_text(encoding='utf-8'),str(temp),'exec')
        temp.replace(SOURCE)
    except BaseException:
        temp.unlink(missing_ok=True)
        shutil.copy2(backup,SOURCE)
        raise
    print('INSTALLED. Original backed up at:',backup)
    print('NO HARDWARE COMMAND ISSUED')

if __name__=='__main__':
    main()
