#!/usr/bin/env python3
"""Offline native API candidates from existing task paths; no CAN or execution."""
import argparse,hashlib,json,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--task',type=Path,required=True)
    parser.add_argument('--sdk-site',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    task=args.task.resolve();task.relative_to(ROOT/'output')
    if args.output.exists():raise FileExistsError(args.output)
    sys.path.insert(0,str(args.sdk_site.resolve()))
    from piper_l_task.sdk_geometry import SdkGeometry
    from piper_l_task.sdk_native_motion import compile_request
    from piper_l_task.model import PiperLModel
    tcp=json.loads((ROOT/'config/tcp_nominal_stock.json').read_text())['flange_from_tcp']
    from pyAgxArm.utiles.tf import T16_to_pose6
    sdk=SdkGeometry(T16_to_pose6([x for row in tcp for x in row]));model=PiperLModel(flange_from_tcp=tcp)
    entries=[]
    for path in sorted(task.rglob('*.json')):
        if path.name.endswith('.camera.json'):continue
        try:data=json.loads(path.read_text())
        except (ValueError,OSError):continue
        if not isinstance(data,dict):continue
        segments=[]
        if data.get('command_joints_rad') and data.get('start_joints_rad'):
            phase='fine' if data.get('operation')=='LOCAL_NO_DESCENT_FINETUNE' else 'transit'
            segments.append((phase,data['start_joints_rad'],data['command_joints_rad']))
        for stage in data.get('stages',[]):
            if stage.get('command_joints_rad') and stage.get('from_joints_rad'):
                phase=stage['phase']
                if phase in ('approach_clearance','approach_gate','insert_to_side_grasp'):phase='descent'
                segments.append((phase,stage['from_joints_rad'],stage['command_joints_rad']))
        for phase,start,goals in segments:
            request=compile_request(start,goals,phase,model=model,sdk_geometry=sdk)
            entries.append(dict(source=str(path.relative_to(ROOT)),
                source_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),request=request))
    if not entries:raise ValueError('task has no checked-path-shaped motion inputs')
    result=dict(kind='SDK_NATIVE_TASK_OFFLINE_CANDIDATES',hardware_control_sent=False,
        hardware_execution_permitted=False,scene_collision_evidence_inherited=False,
        qualification='native controller path and mode transitions NOT physically qualified',entries=entries)
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    from collections import Counter
    print(json.dumps(dict(candidates=len(entries),backends=Counter(x['request']['backend']for x in entries),
        hardware_control_sent=False,output=str(args.output))))


if __name__=='__main__':main()
