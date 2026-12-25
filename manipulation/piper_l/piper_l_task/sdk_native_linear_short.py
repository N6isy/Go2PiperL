"""Bounded first MOVE_L test: base-Z +5mm and return, empty folded arm only."""
import math
from .side_observation import validate_front_short
from .sdk_native_motion import command_fingerprint,fingerprint


def validate(plan,sdk=None):
    validate_front_short(plan)
    if plan.get('commissioning_backend')!='sdk_native_linear_short' or plan.get('cartesian_test_distance_m')!=.005:
        raise ValueError('explicit5mm native linear test required')
    if sdk is None:
        from .sdk_geometry import geometry
        sdk=geometry()
    candidates=plan.get('native_short_requests',[])
    if len(candidates)!=2:raise ValueError('linear test requires outward and return')
    source=[list(plan['start_joints_rad'])]+plan['command_joints_rad']
    stitched=[]
    for index,r in enumerate(candidates):
        if (r.get('api'),r.get('motion_mode'),r.get('phase'),r.get('exit_handoff'))!=('move_l','l','lift' if index==0 else 'replace','measured_joint_target_then_J'):
            raise ValueError('linear test API/phase/handoff changed')
        path=r['source_path']
        if (fingerprint(path)!=r['source_path_sha256'] or command_fingerprint(r)!=r['command_sha256']
            or path[0]!=r['start_joints_rad'] or path[-1]!=r['goal_joints_rad']):
            raise ValueError('native linear request changed')
        stitched+=path if index==0 else path[1:]
        expected=sdk.fk(path[-1])
        if max(abs(a-b)for a,b in zip(expected,r['target']))>1e-6:
            raise ValueError('native MOVE_L target differs from SDK endpoint FK')
    if stitched!=source:raise ValueError('native linear source differs from collision-checked path')
    poses=[sdk.fk(q)for q in source];first=poses[0]
    for p in poses:
        if max(abs(p[i]-first[i])for i in (0,1,3,4,5))>2e-4 or not -2e-4<=p[2]-first[2]<=.0052:
            raise ValueError('linear test exceeds fixed-orientation vertical corridor')
    turn=len(candidates[0]['source_path'])-1
    if abs(poses[turn][2]-first[2]-.005)>2e-4:
        raise ValueError('native linear endpoint is not5mm above start')
    for a,b in zip(poses[:turn],poses[1:turn+1]):
        if b[2]<a[2]-1e-6:raise ValueError('outward path reverses')
    for a,b in zip(poses[turn:-1],poses[turn+1:]):
        if b[2]>a[2]+1e-6:raise ValueError('return path reverses')
    return candidates


def run(policy,plan):
    validate(plan)
    require_hardware_ready()


def require_hardware_ready():
    # Recorded real test: outward MOVE_L and L/J handoff passed, but returning
    # to folded joint-limit zero produced controller status0x04. The fallback
    # damping stop then caused a user-observed drop. Offline FK/collision cannot
    # qualify this controller boundary. Do not silently retry or change modes.
    raise ValueError('原生MOVE_L零位往返未通过：返回时控制器0x04目标角度超限，阻尼停止后实物下垂。'
                     '此实机入口已封锁；仅允许离线规划，需完成限位边界与故障保持验证后重新验收。')
