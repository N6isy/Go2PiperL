"""First native MOVE_J commissioning in the existing front short-test envelope.

This authorizes only two bounded test targets, NOT normal native grasp paths.
The caller must verify the fresh manifest, camera/mount/table collision proof
and operator session using the ordinary bench gates before calling run().
"""
import math
from .side_observation import validate_front_short
from .sdk_native_motion import fingerprint,command_fingerprint,execute
from .near_zero_feedback import NearZeroReference
from .bench_home import healthy


def requests(plan):
    validate_front_short(plan)
    start=plan['start_joints_rad'];goals=plan['command_joints_rad']
    turn=max(range(len(goals)),key=lambda i:max(abs(a-b)for a,b in zip(goals[i],start)))
    parts=[[start]+goals[:turn+1],[goals[turn]]+goals[turn+1:]]
    result=[]
    for points in parts:
        if len(points)<2:raise ValueError('native short test needs outward and return paths')
        # Verify a monotonic joint line, not merely endpoint bounds.
        from .trajectory_stream import distance_to_polyline
        if any(distance_to_polyline(q,[points[0],points[-1]])>1e-9 for q in points):
            raise ValueError('native short test must preserve checked joint line')
        r=dict(kind='SDK_NATIVE_MOTION_CANDIDATE',schema_version=1,backend='sdk_native',
            phase='transit',api='move_j',motion_mode='j',target=list(points[-1]),exit_handoff='remain_J',
            start_joints_rad=list(points[0]),goal_joints_rad=list(points[-1]),
            source_path=[list(q)for q in points],source_path_sha256=fingerprint(points),
            native_path_qualification_required=True,hardware_execution_permitted=False)
        r['command_sha256']=command_fingerprint(r);result.append(r)
    return result


def validate(plan):
    if plan.get('commissioning_backend')!='sdk_native_short':raise ValueError('explicit native short manifest required')
    expected=requests(plan)
    if plan.get('native_short_requests')!=expected:raise ValueError('native test targets differ from checked short path')
    return expected


def run(policy,plan):
    candidates=validate(plan)
    return run_validated(policy,plan,candidates,'SDK_NATIVE_SHORT_OUT_AND_BACK_VERIFIED')


def run_validated(policy,plan,candidates,event):
    policy.stream_phase='transit';policy.phase='sdk_native_short_preflight'
    s=policy.read(policy.phase);healthy(s);policy.reference=NearZeroReference(s)
    if max(policy.reference.endpoint_errors(s,plan['start_joints_rad']))>math.radians(.15):
        raise ValueError('native short test actual start changed')
    for index,r in enumerate(candidates):
        s=execute(policy,r,s,authorize=lambda item:item==candidates[index])
        policy.phase='sdk_native_short_hold';anchor=s.joints+s.motors;until=policy.clock()+1.
        while policy.clock()<until:
            s=policy.read(policy.phase);healthy(s)
            ready=policy.check_speed(s,reference_rate_deg_s=0.)
            if (not all(s.enabled) or (s.ctrl_mode,s.motion_mode)!=(1,1)
                or max(abs(a-b)for a,b in zip(s.joints+s.motors,anchor))>math.radians(.15)):
                raise RuntimeError('native short test hold not verified')
            policy.emit('SDK_NATIVE_SHORT_HOLD_SAMPLE',s);policy.sleep(.02)
        if not ready:raise RuntimeError('native short hold ends with unclassified speed')
    policy.emit(event,dict(scope=plan['commissioning_backend'],
        native_cartesian_qualified=False,full_grasp_authorized=False))
    return s
