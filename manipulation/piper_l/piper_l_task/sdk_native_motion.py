"""Native SDK motion seam. A checked streamed path is NOT a native permit.

Compile native candidates offline; execute only with an independent native-path
authorizer supplied by a commissioned caller. No SDK creation or CAN here.
"""
import hashlib
import json
import math
from .bench_failure import TrackingDeviation
from .bench_home import healthy
from .lifecycle import bounded
from .trajectory_stream import distance_to_polyline


LINEAR_PHASES=frozenset(('fine','descent','lift','replace','retreat'))


def fingerprint(points):
    return hashlib.sha256(json.dumps([list(q)for q in points],separators=(',',':')).encode()).hexdigest()


def command_fingerprint(request):
    fields={k:request[k]for k in ('api','motion_mode','target','source_path_sha256','phase','exit_handoff')}
    if request['api']=='move_l':fields['encoded_endpoint_check']=request.get('encoded_endpoint_check')
    return hashlib.sha256(json.dumps(fields,sort_keys=True,separators=(',',':')).encode()).hexdigest()


def compile_request(start,goals,phase,*,model,sdk_geometry):
    import numpy as np
    from scipy.spatial.transform import Rotation
    points=[tuple(bounded(start))]+[tuple(bounded(q))for q in goals]
    if len(points)<2:raise ValueError('native candidate needs a checked source path')
    poses=[model.fk(q)for q in points];first,last=poses[0],poses[-1]
    request=dict(schema_version=1,kind='SDK_NATIVE_MOTION_CANDIDATE',phase=phase,
        start_joints_rad=list(points[0]),goal_joints_rad=list(points[-1]),
        source_path_sha256=fingerprint(points),source_path=[list(q)for q in points],
        native_path_qualification_required=True,hardware_execution_permitted=False)
    if max(abs(a-b)for a,b in zip(points[0],points[-1]))<1e-10:
        # An excursion returning to its start cannot be replaced by a hold.
        if any(max(abs(a-b)for a,b in zip(q,points[0]))>1e-10 for q in points):
            return dict(request,backend='checked_stream',reason='source path contains an excursion')
        return dict(request,backend='stationary_hold',reason='all source points identical')
    if phase in LINEAR_PHASES:
        direction=last[:3,3]-first[:3,3];length=float(direction@direction)
        if length<1e-12:return dict(request,backend='checked_stream',reason='rotation-only Cartesian motion')
        fractions=[float((p[:3,3]-first[:3,3])@direction/length)for p in poses]
        residual=max(float(np.linalg.norm(p[:3,3]-(first[:3,3]+f*direction)))for p,f in zip(poses,fractions))
        rotation=max(float(Rotation.from_matrix(first[:3,:3].T@p[:3,:3]).magnitude())for p in poses)
        if residual>.002 or rotation>math.radians(.5) or any(b<a-1e-6 for a,b in zip(fractions,fractions[1:])):
            return dict(request,backend='checked_stream',reason='source is not monotonic fixed-orientation Cartesian line')
        tcp_pose=list(last[:3,3])+Rotation.from_matrix(last[:3,:3]).as_euler('xyz').tolist()
        flange=sdk_geometry.tcp_to_flange(tcp_pose)
        request.update(backend='sdk_native',api='move_l',motion_mode='l',target=flange,
            target_tcp_pose=tcp_pose,source_line_error_m=residual,source_rotation_span_rad=rotation)
        from .sdk_cartesian_guard import check_endpoint
        request['encoded_endpoint_check']=check_endpoint(flange,points[-1],sdk_geometry)
        if request['encoded_endpoint_check']['status']!='PASS':
            request.update(backend='native_blocked',reason=request['encoded_endpoint_check']['reason'])
    else:
        if any(distance_to_polyline(q,[points[0],points[-1]])>math.radians(.05)for q in points):
            return dict(request,backend='checked_stream',reason='source joint path has corners')
        delta=np.array(points[-1])-points[0];length=float(delta@delta)
        progress=[float((np.array(q)-points[0])@delta/length)for q in points]
        if any(b<a-1e-6 for a,b in zip(progress,progress[1:])):
            return dict(request,backend='checked_stream',reason='source joint path reverses')
        request.update(backend='sdk_native',api='move_j',motion_mode='j',target=list(points[-1]))
    request['exit_handoff']='measured_joint_target_then_J' if request['api']=='move_l' else 'remain_J'
    request['command_sha256']=command_fingerprint(request)
    return request


def execute(policy,request,snapshot,*,authorize):
    """One native target, continuously observed; no timeout retry or release.

    Authorizer must verify native-controller path/scene/firmware qualifications.
    Offline geometric similarity alone MUST NOT implement that authorization.
    """
    if request.get('kind')!='SDK_NATIVE_MOTION_CANDIDATE' or request.get('backend')!='sdk_native':
        raise ValueError('explicit native motion candidate required')
    api=request.get('api');mode=request.get('motion_mode')
    if (api,mode) not in (('move_j','j'),('move_l','l')):raise ValueError('unsupported native API/mode pair')
    points=[bounded(q)for q in request['source_path']]
    if fingerprint(points)!=request['source_path_sha256']:raise ValueError('native source path changed')
    if request.get('command_sha256')!=command_fingerprint(request):raise ValueError('native command changed')
    start=bounded(request['start_joints_rad']);goal=bounded(request['goal_joints_rad'])
    if points[0]!=start or points[-1]!=goal:raise ValueError('native endpoint differs from source path')
    target=list(request['target'])
    if len(target)!=6 or not all(map(math.isfinite,target)):raise ValueError('finite native target required')
    if api=='move_j' and tuple(target)!=goal:raise ValueError('native joint target differs from source')
    if api=='move_l':
        from .sdk_cartesian_guard import encoded_pose
        check=request.get('encoded_endpoint_check',{})
        if (check.get('status')!='PASS' or check.get('encoded_pose')!=encoded_pose(target)
            or check.get('seed_joints_rad')!=list(goal)):
            raise ValueError('native encoded Cartesian endpoint check missing/failed; no control sent')
    if request['exit_handoff']!=('measured_joint_target_then_J'if api=='move_l'else 'remain_J'):
        raise ValueError('native mode handoff differs from required policy')
    # No writes, speed/mode setters included, before independent authorization.
    if authorize is None or authorize(request) is not True:
        raise ValueError('native controller path qualification missing; no native command sent')
    healthy(snapshot)
    if not all(snapshot.enabled) or snapshot.ctrl_mode!=1 or snapshot.motion_mode!=1:
        raise ValueError('healthy CAN/J handoff required before native motion')
    if max(policy.reference.endpoint_errors(snapshot,start))>math.radians(.15):
        raise TrackingDeviation('native motion start changed')
    if not policy.port.tabletop_view_ready():raise TrackingDeviation('native motion camera unavailable')
    # Recheck fresh state AFTER potentially slow evidence verification.
    fresh=policy.read('sdk_native_preflight');healthy(fresh)
    if (not all(fresh.enabled) or (fresh.ctrl_mode,fresh.motion_mode)!=(1,1)
        or max(policy.reference.endpoint_errors(fresh,start))>math.radians(.15)):
        raise TrackingDeviation('native live handoff changed after authorization')
    policy.phase='sdk_native_'+request['phase']
    policy.call('set_speed_percent',policy.speed_percent)
    policy.call('set_motion_mode',mode)
    policy.call(api,target)
    at=policy.clock();policy.phase='sdk_native_'+request['phase']
    policy.emit('SDK_NATIVE_TARGET_SUBMITTED',dict(api=api,target=target,
        source_path_sha256=request['source_path_sha256'],arrival_verified=False))
    expected_mode=1 if mode=='j' else 2
    origin=fresh;motor_anchor=fresh.motors;progress_at=at
    def arrived(s):
        nonlocal progress_at,motor_anchor
        healthy(s)
        if not all(s.enabled) or (s.ctrl_mode,s.motion_mode)!=(1,expected_mode):
            raise TrackingDeviation('native SDK control mode changed')
        q=policy.reference.estimate(s)
        inferred=tuple(a+b-c for a,b,c in zip(start,s.motors,origin.motors))
        if max(distance_to_polyline(p,points)for p in (q,inferred))>math.radians(.5):
            raise TrackingDeviation('native SDK motion left independently checked joint corridor')
        ready=policy.check_speed(s)
        if not policy.port.tabletop_view_ready():raise TrackingDeviation('camera lost during native SDK motion')
        complete=max(policy.reference.endpoint_errors(s,goal))<=math.radians(.15)
        if complete or max(abs(a-b)for a,b in zip(s.motors,motor_anchor))>=math.radians(.1):
            progress_at=policy.clock();motor_anchor=s.motors
        elif policy.clock()-progress_at>3.:raise TrackingDeviation('native SDK motion has no encoder progress')
        return complete and ready and policy.port.native_motion_done()
    from .motion_speed import limits
    rate=math.radians(limits(policy.speed_percent,request['phase'])['rate_deg_s'])
    length=sum(max(abs(a-b)for a,b in zip(x,y))for x,y in zip(points,points[1:]))
    result=policy.wait(arrived,timeout=min(600.,10+4*length/rate),after=at)
    policy.emit('SDK_NATIVE_MEASURED_ENDPOINT',result)
    if mode=='l':
        # Existing hold/jaw/stop policies expect CAN/J. Never switch back to J
        # with the old pre-lift joint target still cached in the controller.
        # Native qualification MUST cover this target-before-mode transition.
        anchor=result.joints+result.motors
        hold_target=bounded(policy.reference.estimate(result))
        policy.phase='sdk_native_mode_handoff'
        policy.call('move_j',list(hold_target))
        policy.call('set_motion_mode','j');handoff_at=policy.clock()
        def handoff(s):
            healthy(s)
            if not all(s.enabled) or s.ctrl_mode!=1:raise TrackingDeviation('native handoff lost enable/control')
            if max(abs(a-b)for a,b in zip(s.joints+s.motors,anchor))>math.radians(.15):
                raise TrackingDeviation('native L/J handoff moved outside measured hold corridor')
            ready=policy.check_speed(s,reference_rate_deg_s=0.)
            return s.motion_mode==1 and ready and policy.port.native_motion_done()
        result=policy.wait(handoff,timeout=3.,after=handoff_at)
        policy.emit('SDK_NATIVE_J_MODE_HANDOFF_VERIFIED',result)
    # No reset, jaw command or retry is issued.
    return result
