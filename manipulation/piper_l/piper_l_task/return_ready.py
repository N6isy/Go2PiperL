"""Normal empty-arm return to forward zero. No hardware I/O."""
import json,math
from pathlib import Path

READY_DEG=(0,0,0,0,0,0)
OPERATION='NORMAL_EMPTY_RETURN_READY'


def completed_task(path,root):
    root=Path(root).resolve();path=Path(path).resolve();path.relative_to(root/'output')
    result=json.loads((path/'result.json').read_text())
    if (result.get('status') not in ('AUTOMATIC_PICK_CARRY_REPLACE_CYCLE_COMPLETED','AUTOMATIC_PICK_LIFT_REPLACE_CYCLE_COMPLETED')
            or result.get('automatic_object_follow_verified') is not True):raise ValueError('successful completed empty-arm task required')
    # A later EMPTY return planning failure does not undo the completed
    # release/retreat. The actual carry log below and fresh check_current still
    # reject a failed grasp, held payload, or a changed/partially returned pose.
    rows=[json.loads(s) for s in (path/'carry_execute.jsonl').read_text().splitlines()]
    phases={r.get('phase') for r in rows}
    if (any('FAILED' in p or p.startswith('FAULT_STOP') for p in phases if p)
        or not {'RELEASE_AT_ORIGINAL_SUPPORT_POSE','CARRY_RETURN_RETREAT_HELD','CARRY_RETURN_PLACED_RELEASED_RETREATED'}<=phases):
        raise ValueError('actual release and retreat evidence required; no held-payload return')
    end=next(r['data'] for r in reversed(rows) if r.get('phase')=='CARRY_RETURN_RETREAT_HELD')
    if (end.get('enabled')!=[True]*6 or (end.get('ctrl_mode'),end.get('arm_status'),end.get('motion_mode'))!=(1,0,1)):
        raise ValueError('last completed task not in healthy enabled CAN/J')
    proposal=json.loads((path/'carry_return.json').read_text())
    return result,proposal,end


def check_current(sample,end):
    if (sample.get('kind')!='STATIONARY_TABLETOP_RGBD' or len(sample.get('joints_rad',[]))!=6
        or max(abs(a-b) for a,b in zip(sample['joints_rad'],end['joints']))>math.radians(.15)
        or not .09<=sample['gripper_width_m']<=.1):
        raise ValueError('current pose/opening no longer matches the completed empty-arm retreat; do not use reboot recovery')


def joint_goals(start):
    # Keep a high compact intermediate pose before folding. The planner and
    # independent checker must accept every resulting path; no PTP shortcut.
    return [[start[0],math.radians(45),math.radians(-30),0.,math.radians(75),start[5]],
            [math.radians(v) for v in READY_DEG]]


def empty_obstacle(top,normal,radius_m,height_m):
    """Same conservative cylinder for planning and independent checking.

    Height is enlarged to at least50mm, never rejected for being a shorter
    known object or shrunk. The centre always follows the resulting height.
    Legacy cube field names remain accepted at the CLI/artifact boundary.
    """
    top=list(top);normal=list(normal);radius=float(radius_m);height=float(height_m)
    if (len(top)!=3 or len(normal)!=3 or not all(math.isfinite(v) for v in top+normal+[radius,height])
        or abs(sum(v*v for v in normal)-1)>.002001 or normal[2]<.99
        or not .036<=radius<=.15 or not .025<=height<=.10):
        raise ValueError('bounded empty-return object envelope required')
    height=max(.05,height)
    return dict(top=top,normal=normal,radius_m=radius,height_m=height,
        center=[t-.5*height*n for t,n in zip(top,normal)])
