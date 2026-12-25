"""D1 side handoff for PiPER coarse views, independent of target detection."""
import json,math,hashlib
from pathlib import Path

ROOT=Path(__file__).resolve().parents[1]
OBSERVE_OPERATION='D1_SIDE_COARSE_OBSERVE'
SHORT_OPERATION='D1_FRONT_FOLD_STREAM_QUALIFICATION'
FRONT_COARSE_JOINTS_DEG=(-6.471,93.798,-86.878,3.294,66.409,-9.123)


def settings(root=ROOT):
    d=json.loads((Path(root)/'config/side_observation.json').read_text())
    ready=d.get('ready_joints_deg')
    if (d.get('schema_version')!=1 or d.get('frame')!='piper_l_base'
        or not isinstance(ready,list) or len(ready)!=6 or any(not math.isfinite(v) for v in ready)
        or set(d.get('coarse_joints_deg',{}))!={'left','right'}
        or d.get('unobserved_object_height_m')!=.08 or d.get('maximum_camera_down_angle_deg')!=5.):
        raise ValueError('reviewed forward-ready/left/right coarse-view configuration required')
    for side,sign in (('left',1),('right',-1)):
        q=d['coarse_joints_deg'][side]
        if len(q)!=6 or not 70<=q[0]*sign<=110 or any(not math.isfinite(v) for v in q):raise ValueError('side top-down observation configuration required')
    return d


def registered_support(root=ROOT):
    root=Path(root);file=root/settings(root)['initial_scene'];d=json.loads(file.read_text())
    if (d.get('kind')!='REGISTERED_INITIAL_OBSERVATION_SCENE' or d.get('frame')!='piper_l_base'
        or d.get('use')!='INITIAL_OBSERVATION_ONLY' or d.get('requires_unchanged_base_and_support') is not True
        or d.get('grasp_geometry_valid') is not False):raise ValueError('registered initial observation environment required')
    # The registered installation model is self-contained configuration.
    # source_file/source_sha256 records provenance, not a runtime dependency
    # on a previous grasp's output directory or fixed object coordinates.
    table=d['support_table'];n=table['normal']
    if (len(n)!=3 or any(not math.isfinite(x) for x in n+[table['offset_m']])
        or abs(sum(x*x for x in n)-1)>.002 or n[2]<.99):raise ValueError('valid registered initial support required')

    if not qualified_support(table):
        raise ValueError('registered support measurement is not qualified')
    return table,[file]


def qualified_support(table):
    if table.get('source') == 'manual_go2_mode7_ground':
        height = table.get('ground_to_mount_plane_m')
        mount_z = table.get('mount_plane_z_in_base_link_m')
        if not all(
            isinstance(v, (int, float)) and math.isfinite(v)
            for v in (height, mount_z)
        ):
            return False
        return (
            height > 0
            and table.get('operating_mode') == 7
            and table.get('normal') == [0.0, 0.0, 1.0]
            and abs(table['offset_m'] - (height - mount_z)) < 1e-6
        )

    return (
        table.get('support_ratio', 0) >= .4
        and table.get('p95_residual_m', 1) <= .006
    )


def choose_side(value):
    values={'left':'left','左':'left','左侧':'left','right':'right','右':'right','右侧':'right','front':'front','前':'front','正前':'front','前方':'front','正前方':'front'}
    if not isinstance(value,str) or value.strip().lower() not in values:
        raise ValueError('物体方位必须为 left/左侧、right/右侧 或 front/正前方，以机械臂正向为准')
    return values[value.strip().lower()]


def ready_goal(root=ROOT):
    return [math.radians(x) for x in settings(root)['ready_joints_deg']]


def front_start(q,root=ROOT):
    target=ready_goal(root)
    tol=math.radians(0.8) if any(abs(v)>1e-3 for v in target) else math.radians(0.15)
    if len(q)!=6 or any(not math.isfinite(x) or abs(x-t)>tol for x,t in zip(q,target)):
        deg=[round(math.degrees(t),1) for t in target]
        raise ValueError(f'本流程从正面平衡准备位启动（目标 {deg}°）；请先运行 recover 恢复准备位')


def view_goal(side,root=ROOT):
    side=choose_side(side)
    if side=='front':
        settings(root)
        return [math.radians(x) for x in FRONT_COARSE_JOINTS_DEG]
    return [math.radians(x) for x in settings(root)['coarse_joints_deg'][side]]


def folded_path(start,side,*,short=False):
    front_start(start)
    if short:
        delta=[math.radians(x) for x in (0,2,-2,0,1,0)]
        fractions=[i/8 for i in range(1,9)]+[i/8 for i in range(7,-1,-1)]
        return [[a+f*d for a,d in zip(start,delta)] for f in fractions]
    from .hover_commands import sampled_path
    side=choose_side(side)
    goal=view_goal(side)
    if side=='front':
        return sampled_path(start,[goal])
    return sampled_path(start,[[math.copysign(math.pi/2,goal[0]),0.,0.,0.,0.,0.],goal])


def validate_front_short(plan):
    """New front-only start geometry; commissioned stream transport is unchanged."""
    if (plan.get('purpose')!='TRAJECTORY_STREAM_SHORT_COMMISSIONING'
        or plan.get('execution_mode')!='timed_stream' or plan.get('operation')!=SHORT_OPERATION):
        raise ValueError('explicit forward-only short qualification required')
    start=plan['start_joints_rad'];front_start(start);goals=plan['command_joints_rad']
    if not 1<=len(goals)<=40:raise ValueError('bounded short qualification required')
    for q in goals:
        if (len(q)!=6 or any(not math.isfinite(x) for x in q)
            or any(abs(q[i]-start[i])>1e-9 for i in (0,3,5))
            or not -1e-5<=q[1]-start[1]<=math.radians(2)+1e-9
            or not -math.radians(2)-1e-9<=q[2]-start[2]<=1e-5
            or not -1e-5<=q[4]-start[4]<=math.radians(1)+1e-9):
            raise ValueError('front short-path physical envelope exceeded')
    if max(abs(a-b) for a,b in zip(goals[-1],start))>1e-9:raise ValueError('front short qualification must return to start')


def plan_side_path(start,side,width,table):
    """Same model-only planner for live starts and explicitly synthetic audits."""
    front_start(start);goal=view_goal(side)
    from .ros_plan_only import plan_request
    from .hover_commands import sampled_path
    ready=ready_goal()
    if max(abs(v) for v in ready)<1e-3 and choose_side(side)!='front':
        waypoints=[
            dict(phase='folded_side_turn',joint_target=[math.copysign(math.pi/2,goal[0]),0,0,0,0,0]),
            dict(phase='side_top_down_coarse',joint_target=goal),
        ]
        expected_phases=['folded_side_turn','side_top_down_coarse']
    else:
        waypoints=[dict(phase='side_top_down_coarse',joint_target=goal)]
        expected_phases=['side_top_down_coarse']
    request=dict(frame='base_link',tcp_link='tcp_link',synthetic=False,start_joints_rad=list(start),
        gripper_opening_m=width,require_camera_housing=True,require_camera_mount=True,
        table_plane=table,include_trajectories=True,return_to_start=False,waypoints=waypoints)
    result=plan_request(request);points=[];previous=start
    if (result.get('execution_sent') is not False or result.get('full_state_collision_points',0)<1
        or [p.get('phase') for p in result.get('plans',[])]!=expected_phases):
        raise ValueError('complete offline side/top-view planning evidence required')
    for stage in result['plans']:
        points+=sampled_path(previous,stage['positions_rad']);previous=points[-1]
    points+=sampled_path(previous,[goal])
    if not 1<=len(points)<=250:raise ValueError('side top-down command budget exceeded')
    return request,result,points


def validate_unobserved_scene(plan):
    """The elevated table encloses all known objects before their detection.

    This permission is only for empty, no-contact initial top-down acquisition.
    It cannot replace the measured object model used for grasp/descent.
    """
    if plan.get('operation') not in (OBSERVE_OPERATION,SHORT_OPERATION):
        raise ValueError('unobserved-target scene restricted to side acquisition/short qualification')
    if plan.get('gripper_operation') is not False or plan.get('grasp_geometry_valid') is not False:
        raise ValueError('coarse-side observation cannot authorize jaw or grasp geometry')
    support=plan['support_table'];raised=plan['table'];height=plan['unobserved_object_height_m']
    registered,_=registered_support()
    if (height!=settings()['unobserved_object_height_m'] or support!=registered
        or not qualified_support(support)
        or len(support['normal'])!=3 or support['normal'][2]<.99
        or any(not math.isfinite(x) for x in support['normal']+[support['offset_m']])
        or raised['normal']!=support['normal']
        or abs(raised['offset_m']-(support['offset_m']-height))>1e-9):
        raise ValueError('registered initial support plus conservative unobserved-object slab required')
    front_start(plan['start_joints_rad'])
    side=choose_side(plan['target_side'])
    if plan['operation']==OBSERVE_OPERATION:
        goal=view_goal(side)
        if len(plan.get('goal_joints_rad',[]))!=6 or any(abs(a-b)>1e-9 for a,b in zip(plan['goal_joints_rad'],goal)):
            raise ValueError('coarse-view endpoint must match requested side')
        for q in plan['command_joints_rad']:
            if len(q)!=6 or any(not math.isfinite(x) for x in q):
                raise ValueError('coarse-side motion must remain in the checked side sector')
            if side=='front':
                if abs(q[0])>math.radians(35):
                    raise ValueError('coarse-front motion must remain in the checked front sector')
            else:
                sign=1 if side=='left' else -1
                if not -math.radians(5)<=sign*q[0]<=math.radians(110):
                    raise ValueError('coarse-side motion must remain in the checked side sector')
            from .lifecycle import bounded
            bounded(q)
    else:
        validate_front_short(plan)


def check_target_side(side,point):
    side=choose_side(side)
    if len(point)!=3 or any(not math.isfinite(x) for x in point):raise ValueError('finite coarse target required')
    if side=='front':
        if point[0]<=0.25 or abs(point[1])>0.35:
            raise ValueError('视觉目标不在机械臂正前方工作扇区；停止抓取')
        return
    if point[1]*(1 if side=='left' else -1)<=0:
        raise ValueError('视觉目标与输入的左/右方位不一致；停止，不跨侧抓取')
