#!/usr/bin/env python3
"""Offline MoveIt diagnostic screening of the nine-phase PiPER-L grasp proposal.

Reads proposal and known geometry. Does not connect CAN, SDK, controller, or camera.
Fails closed: contact and carried-object stages remain REVIEW_REQUIRED even if
MoveIt reports valid. Not an executable manifest or grasp permission.
"""
import argparse
import hashlib
import json
import math
import os
import sys
import time
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from piper_l_task.geometry import rotation_from_up
from piper_l_task.model import PiperLModel
from piper_l_task.object_grasp import body_from_report as cube_from_report
from piper_l_task.cube_contact import CubeContactModel, WORLD_CUBE, HELD_CUBE, TABLE, CARRIED
from piper_l_task.cube_grasp import MINIMUM_FINGER_SUPPORT_CLEARANCE_M
from piper_l_task.finger_contact_geometry import finger_support_clearance

PHASES = (
    'set_pregrasp_width', 'approach_45mm', 'approach_18mm',
    'insert_to_side_grasp', 'close_on_cube', 'lift_30mm_above_top',
    'replace_to_grasp_height', 'open_release', 'retreat_55mm',
)
DYNAMIC_PHASES = ('set_pregrasp_width','approach_clearance','approach_gate','insert_to_side_grasp','close_on_cube','lift','replace','open_release','retreat')
CARRY_RETURN_PHASES=('lift','carry','return_to_lift','replace','open_release','retreat')
CARRY_HELD_PHASES=('lift','carry')
CONTACT_PHASES = {'insert_to_side_grasp', 'close_on_cube',
                  'lift_30mm_above_top', 'replace_to_grasp_height',
                  'open_release', 'retreat_55mm'}
CARRIED_PHASES = {'lift_30mm_above_top', 'replace_to_grasp_height'}
CARRIED_HELD_PHASES = {'lift', 'carry'}


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def verify_source(proposal_path, object_report_path, camera_profile_path):
    p = json.loads(proposal_path.read_text(encoding='utf-8'))
    obj = json.loads(object_report_path.read_text(encoding='utf-8'))
    camera = json.loads(camera_profile_path.read_text(encoding='utf-8'))
    if p.get('kind') != 'PIPER_L_FULL_GRASP_OFFLINE_PROPOSAL' or p.get('units') != 'm_rad':
        raise ValueError('not a PiPER-L full-grasp offline proposal')
    if p.get('hardware_execution_permitted') is not False:
        raise ValueError('proposal hardware flag unexpectedly enabled')
    expected = (CARRY_HELD_PHASES if p.get('task_mode')=='carry-held' and p.get('schema_version')==3
        else CARRY_RETURN_PHASES if p.get('schema_version')==3
        else DYNAMIC_PHASES[:5] if p.get('task_mode')=='pick-carry-held' and p.get('schema_version')==2
        else DYNAMIC_PHASES if p.get('schema_version')==2 else PHASES)
    if p.get('stage_count') != len(expected) or [s.get('phase') for s in p['stages']] != list(expected):
        raise ValueError('unsupported phase order')
    if obj.get('target_class') not in ('yellow_cube','bowl','zucchini') or obj.get('status') != 'GEOMETRY_PROPOSAL_ONLY':
        raise ValueError('wrong/missing yellow cube report')
    if not camera.get('boxes') or not camera.get('meshes'):
        raise ValueError('missing camera housing or registered mount collision mesh')
    for mesh in camera['meshes']:
        if not Path(mesh['mesh_file']).is_file():
            raise FileNotFoundError('camera mount collision mesh not found')
    sources = p.get('source_files_sha256', {})
    if not isinstance(sources, dict) or not sources:
        raise ValueError('source SHA256 map missing')
    root_real = ROOT.resolve(strict=True)
    for rel, digest in sources.items():
        f = (ROOT / rel).resolve(strict=True)
        f.relative_to(root_real)
        if sha(f) != digest:
            raise ValueError('proposal source hash changed: ' + rel)
    # Only the reviewed base TCP can be used by this checker.
    tcp_path = ROOT / 'config/tcp_nominal_stock.json'
    if sources.get('config/tcp_nominal_stock.json') != sha(tcp_path):
        raise ValueError('TCP file not bound to proposal')
    # The proposal must use this exact object report, not one from a different observation.
    rel_obj = str(object_report_path.resolve(strict=True).relative_to(root_real))
    if sources.get(rel_obj) != sha(object_report_path):
        raise ValueError('object report does not match proposal')
    if obj['table']['support_ratio'] < .4 or obj['table']['p95_residual_m'] > .006:
        raise ValueError('table fit quality insufficient')
    n = np.array(obj['table']['normal'], dtype=float)
    n /= np.linalg.norm(n)
    top = np.array(obj['object_geometry']['surface_center_m'], dtype=float)
    h = float(top @ n + obj['table']['offset_m'])
    if p.get('schema_version') in (2,3):
        # Dynamic planning reconstructs a complete cube from the larger pair
        # of observed top-face sides. The depth-valid patch may be narrower
        # than the actual cube. Use that SAME full box, never the narrow patch
        # as a smaller obstacle or a second historical 40..60mm predicate.
        measured=cube_from_report(obj)
        if p['cube'].get('class_name','yellow_cube')!=measured.get('class_name','yellow_cube') or p['cube'].get('shape','box')!=measured.get('shape','box'):
            raise ValueError('object class/shape changed between proposal and report')
        for key in ('pose_base','dimensions_m','top_base_m','normal','table_offset_m'):
            if not np.allclose(p['cube'][key],measured[key],atol=1e-8,rtol=0):
                raise ValueError('proposal cube differs from independently reconstructed geometry: '+key)
        return p,obj,camera,np.array(measured['normal']),np.array(measured['top_base_m']),float(measured['dimensions_m'][2]),float(max(measured['dimensions_m'][:2]))
    if n[2] < .9 or not .04 <= h <= .07:
        raise ValueError('table normal or cube height implausible')
    sides = obj['geometry_quality']['top_sides_m']
    if len(sides) != 4 or not all(.04 <= x <= .06 for x in sides):
        raise ValueError('unverified top face dimensions')
    width = max(float(obj['object_geometry']['width_m']), *sides)
    if not .045 <= width <= .060:
        raise ValueError('cube width out of range')
    return p, obj, camera, n, top, h, width


def dense_phases(p, model):
    """Validate every commanded point and interpolate each segment by <=0.25deg."""
    last = np.asarray(model.validate(p['start_joints_rad']), dtype=float)
    current_width = float(p['initial_gripper_width_m'])
    if not (.0013333334 if p.get('cube',{}).get('class_name')=='bowl' else .006 if p.get('cube',{}).get('class_name')=='zucchini' else .03) <= current_width <= .1:
        raise ValueError('unexpected gripper opening')
    stages = []
    total = 0
    for stage in p['stages']:
        name = stage['phase']
        if stage['type'] == 'GRIPPER_PROPOSAL':
            if name not in ('set_pregrasp_width', 'close_on_cube', 'open_release'):
                raise ValueError('unexpected gripper phase')
            target = float(stage['target_width_m'])
            zucchini=p.get('cube',{}).get('class_name')=='zucchini'
            bowl=p.get('cube',{}).get('class_name')=='bowl'
            if not (0. if bowl else .006 if zucchini else .025) <= target <= .1 or stage.get('force_n') is not None:
                raise ValueError('out-of-range or unreviewed gripper force')
            if (zucchini or bowl) and name=='close_on_cube':
                from piper_l_task.object_profiles import profiles
                fixed=profiles()[p['cube']['class_name']]
                if abs(target-fixed['gripper_close_width_m'])>1e-9:
                    raise ValueError('closure must match fixed D1 class aperture')
                # Conditional PRECONTACT planning: the low-force jaw stalls on
                # the object, rather than interpenetrating it down to20mm.
                # No carry command uses this prediction: live contact + lift
                # evidence and a new plan at the measured aperture are required.
                observed=float(p['cube']['contact_width_m'])
                target=max(target,fixed['gripper_contact_min_width_m'],observed-min(.002,observed*.25))
            # Width changes are modeled at the stationary arm pose.
            count=max(1,math.ceil(abs(target-current_width)/.001))
            widths=np.linspace(current_width,target,count+1).tolist()
            current_width = target
            dense = [last.copy() for _ in widths]
        elif stage['type'] == 'ARM_JOINT_PROPOSAL':
            if name in ('set_pregrasp_width', 'close_on_cube', 'open_release'):
                raise ValueError('unexpected arm phase')
            start = np.asarray(model.validate(stage['from_joints_rad']), dtype=float)
            if np.max(np.abs(start-last)) > 1e-8:
                raise ValueError('phase start differs from previous endpoint: ' + name)
            points = stage.get('command_joints_rad')
            if not isinstance(points, list) or not points:
                raise ValueError('empty arm stage: ' + name)
            dense = [last.copy()]
            for qraw in points:
                q = np.asarray(model.validate(qraw), dtype=float)
                diff = float(np.max(np.abs(q-last)))
                if diff > math.radians(1) + 1e-8:
                    raise ValueError('command exceeds 1deg step in phase: ' + name)
                subdivisions = max(1, math.ceil(diff / math.radians(.25)))
                dense.extend(last + (q-last)*t/subdivisions for t in range(1, subdivisions+1))
                last = q
            goal = np.asarray(model.validate(stage['goal_joints_rad']),dtype=float)
            if np.max(np.abs(last-goal)) > 1e-8:
                raise ValueError('last command differs from phase endpoint: ' + name)
            total += len(points)
        else:
            raise ValueError('unsupported phase type')
        if stage['type']=='ARM_JOINT_PROPOSAL':widths=[current_width]*len(dense)
        stages.append(dict(name=name, kind=stage['type'], width=current_width, widths=widths, dense=dense))
    if total < 1 or total != p['command_count']:
        raise ValueError(f'joint command count mismatch: {total}')
    return stages


# ROS 2 Humble rmw_qos_profile_services_default uses KEEP_LAST depth=10;
# cap in-flight requests <= 6 so the service history cache never overflows.
VALIDITY_RPC_BATCH_SIZE = 6


def call_validity_batch(
    spin_once_fn,
    client,
    requests,
    *,
    batch_size=VALIDITY_RPC_BATCH_SIZE,
    timeout_sec=3.0,
     monotonic_fn=time.monotonic,
):
    """Pipeline GetStateValidity requests within ROS2 depth=10 queue with single-request retry fallback."""
    total = len(requests)
    if total == 0:
        return []
    step = max(1, min(int(batch_size), 6))
    responses = [None] * total
    for start in range(0, total, step):
        end = min(total, start + step)
        futures = [(idx, client.call_async(requests[idx])) for idx in range(start, end)]
        deadline = monotonic_fn() + timeout_sec
        while not all(f.done() for _, f in futures):
            if monotonic_fn() >= deadline:
                break
            spin_once_fn(0.005)
        for idx, f in futures:
            if f.done() and f.result() is not None:
                responses[idx] = f.result()
            else:
                rf = client.call_async(requests[idx])
                r_deadline = monotonic_fn() + timeout_sec
                while not rf.done():
                    if monotonic_fn() >= r_deadline:
                        raise TimeoutError('offline MoveIt service timed out')
                    spin_once_fn(0.01)
                res = rf.result()
                if res is None:
                    raise TimeoutError('offline MoveIt service timed out')
                responses[idx] = res
    return responses


def audit_moveit(stages, model, n, top, h, width, obj, camera):
    if os.environ.get('ROS_DOMAIN_ID') != '51' or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
        raise RuntimeError('offline ROS must use isolated domain 51 and localhost')
    from piper_l_task.offline_moveit_daemon import wait_for_active_lease
    wait_for_active_lease()
    import rclpy
    from geometry_msgs.msg import Pose
    from moveit_msgs.msg import CollisionObject, AttachedCollisionObject
    from moveit_msgs.srv import ApplyPlanningScene, GetStateValidity
    from rcl_interfaces.srv import GetParameters
    from shape_msgs.msg import SolidPrimitive

    rclpy.init()
    node = rclpy.create_node('piper_l_full_grasp_offline_screen')
    validity = node.create_client(GetStateValidity, '/piper_l/check_state_validity')
    scene_service = node.create_client(ApplyPlanningScene, '/piper_l/apply_planning_scene')
    def call_future(future):
        rclpy.spin_until_future_complete(node, future, timeout_sec=3.)
        if not future.done() or future.result() is None:
            raise TimeoutError('offline MoveIt service timed out')
        return future.result()
    def call(client, request):return call_future(client.call_async(request))
    def geom_pose(xyz, quat=None):
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = map(float, xyz)
        if quat is None: pose.orientation.w = 1.
        else:
            pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = map(float, quat)
        return pose
    table_rotation = Rotation.from_matrix(rotation_from_up(n)).as_quat()
    cube_geometry=cube_from_report(obj)
    grasp_q=(stages[0]['dense'][0] if stages[0]['name']=='lift'
        else next(s['dense'][-1] for s in stages if s['name']=='close_on_cube'))
    contacts=CubeContactModel(cube_geometry,model.fk(grasp_q))
    def collision_obj(name, shape, dims, center):
        co = CollisionObject(id=name, operation=CollisionObject.ADD)
        co.header.frame_id = 'base_link'
        co.primitives = [SolidPrimitive(type=shape, dimensions=[float(x) for x in dims])]
        co.primitive_poses = [geom_pose(center,table_rotation)]
        return co
    def apply_cube(visible):
        cube.operation = CollisionObject.ADD if visible else CollisionObject.REMOVE
        req = ApplyPlanningScene.Request()
        req.scene.is_diff = True
        req.scene.world.collision_objects = [cube]
        if not call(scene_service, req).success:
            raise RuntimeError('failed updating cube in offline scene')
    def make_held_cube(q):
        from piper_l_task.object_shapes import collision_object
        co=collision_object(cube_geometry,HELD_CUBE,'tcp_link',contacts.tcp_from_cube,padding=contacts.padding)
        attached = AttachedCollisionObject();attached.link_name='tcp_link';attached.object=co
        attached.touch_links=[]  # Inspect finger contacts individually below.
        return attached, None
    try:
        if not validity.wait_for_service(timeout_sec=8.) or not scene_service.wait_for_service(timeout_sec=8.):
            raise RuntimeError('offline MoveIt validity/scene service missing')
        if stages[0]['name']=='lift' and len(stages)==2:
            description=node.create_client(GetParameters,'/piper_l/move_group/get_parameters')
            if not description.wait_for_service(timeout_sec=3.):
                raise RuntimeError('cannot verify fixed Go2 body collision model')
            params=call(description,GetParameters.Request(names=['robot_description']))
            from piper_l_task.table_support import go2_body_is_fixed
            if not params.values or not go2_body_is_fixed(params.values[0].string_value):
                raise RuntimeError('Go2 fixed body collision envelope missing from carried-path model')

        offset = float(obj['table']['offset_m'])
        table = collision_obj(TABLE, SolidPrimitive.BOX,
            [2.,2.,.5], -(offset+.25-contacts.table_padding)*n)
        from piper_l_task.object_shapes import collision_object
        cube=collision_object(cube_geometry,WORLD_CUBE,'base_link',contacts.pose,padding=contacts.padding)
        req = ApplyPlanningScene.Request()
        req.scene.is_diff = True
        req.scene.world.collision_objects = [table,cube]
        if not call(scene_service,req).success:
            raise RuntimeError('offline table/cube collision scene failed')
        from piper_l_task.table_support import apply_fixed_table_support
        apply_fixed_table_support(node,lambda f:call_future(f),scene_service,table_name=TABLE)
        current_scene_has_cube = True
        held_obj = None
        held_radius = None
        results = []
        for stage in stages:
            name = stage['name']
            # Away from the verified local grasp patch, add10mm tabletop
            # uncertainty instead of extrapolating close-contact precision.
            extra=.010 if name in ('carry','return_to_lift') else 0.
            table.primitive_poses=[geom_pose(-(offset+.25-contacts.table_padding-extra)*n,table_rotation)]
            update=ApplyPlanningScene.Request();update.scene.is_diff=True;update.scene.world.collision_objects=[table]
            if not call(scene_service,update).success:raise RuntimeError('phase table margin update failed')
            should_attach = name in CARRIED or name in CARRIED_HELD_PHASES
            # At/after close, the cube is assumed attached only for simulation.
            # Remove it from world to avoid duplicate geometry; restore on release.
            if should_attach and current_scene_has_cube:
                apply_cube(False)
                current_scene_has_cube=False
            if not should_attach and not current_scene_has_cube:
                apply_cube(True)
                current_scene_has_cube=True
            if should_attach and held_obj is None:
                held_obj, held_radius = make_held_cube(stage['dense'][0])
            report = dict(phase=name, mode='CARRIED_MODEL' if should_attach else 'WORLD_CUBE',
                          points=len(stage['dense']),gripper_width_m=stage['width'],
                          invalid_states=0, expected_contact_states=0, examples=[], contact_review_required=name in CONTACT_PHASES or name in CARRIED)
            check_finger_clearance=(obj['target_class'] in ('yellow_cube','bowl')
                                    and name in ('insert_to_side_grasp','close_on_cube'))
            bowl_closing=obj['target_class']=='bowl' and name=='close_on_cube'
            if bowl_closing:
                report['bilateral_expected_contact_widths_m']=[]
            joint_names = [f'joint{i}' for i in range(1,7)] + ['gripper']
            stage_requests = []
            for k,q in enumerate(stage['dense']):
                request = GetStateValidity.Request()
                request.robot_state.joint_state.name = joint_names
                gap=stage['widths'][k]
                request.robot_state.joint_state.position = [float(x) for x in q] + [gap]
                if should_attach:
                    request.robot_state.attached_collision_objects = [held_obj]
                    request.robot_state.is_diff = True
                stage_requests.append(request)
            stage_responses = call_validity_batch(
                lambda dt: rclpy.spin_once(node, timeout_sec=dt),
                validity,
                stage_requests,
            )
            for k,(q,response) in enumerate(zip(stage['dense'], stage_responses)):
                gap=stage['widths'][k]
                constraints_ok=all(x.result for x in response.constraint_result)
                tcp=model.fk(q) if check_finger_clearance or response.contacts else None
                clearance_ok=True
                if check_finger_clearance:
                    clearance=finger_support_clearance(tcp,gap,contacts.n,contacts.offset)
                    report['minimum_finger_support_clearance_m']=min(
                        clearance,report.get('minimum_finger_support_clearance_m',float('inf')))
                    clearance_ok=clearance>=MINIMUM_FINGER_SUPPORT_CLEARANCE_M
                intentional=bool(response.contacts) and constraints_ok and all(
                    contacts.expected_contact(name,(c.contact_body_1,c.contact_body_2),
                        [c.position.x,c.position.y,c.position.z],c.depth,tcp,gap)
                    for c in response.contacts)
                if not response.valid and intentional:report['expected_contact_states']+=1
                if bowl_closing and intentional:
                    fingers={body for contact in response.contacts
                             for body in (contact.contact_body_1,contact.contact_body_2)}
                    if {'gripper_link1','gripper_link2'}<=fingers:
                        report['bilateral_expected_contact_widths_m'].append(gap)
                if not clearance_ok or (not response.valid and not intentional):
                    report['invalid_states'] += 1
                    if len(report['examples']) < 5:
                        report['examples'].append(dict(point_index=k,
                            finger_support_clearance_m=clearance if check_finger_clearance else None,
                            contacts=[(c.contact_body_1,c.contact_body_2) for c in response.contacts][:8],
                            contact_details=[dict(bodies=[c.contact_body_1,c.contact_body_2],position=[c.position.x,c.position.y,c.position.z],depth=c.depth,
                                tcp_local=(tcp[:3,:3].T@(np.array([c.position.x,c.position.y,c.position.z])-tcp[:3,3])).tolist()) for c in response.contacts][:8],
                            q_deg=np.degrees(q).round(3).tolist()))
            # Invalid states are blockers even in intended contact phases: no blanket ACM bypass.
            report['geometry_check'] = 'PASS' if report['invalid_states']==0 else 'COLLISION_OR_STATE_INVALID'
            results.append(report)
        blockers = []
        for row in results:
            if row['invalid_states']:
                blockers.append('MOVEIT_INVALID_'+row['phase'].upper())
        blockers += ['GRIPPER_ENABLE_AND_FORCE_UNCOMMISSIONED',
                     'FINGER_CONTACT_GEOMETRY_NOT_PHYSICALLY_VERIFIED',
                     'CARRIED_OBJECT_ATTACHMENT_NOT_PHYSICALLY_VERIFIED',
                     'PHYSICAL_TCP_NOT_CALIBRATED', 'LIVE_OBSERVATION_AND_CABLE_NOT_VERIFIED']
        return dict(status='BLOCKED_FOR_HARDWARE', valid_for_hardware=False,
            model_screening_completed=True, gripper_contact_approved=False,
            attached_object_approved=False, whole_path_checked_states=sum(s['points'] for s in results),
            object_geometry=cube_geometry.get('shape','observed_oriented_box'), cube_dimensions_m=contacts.dimensions.tolist(),
            object_padding_m=contacts.padding, table_padding_m=contacts.table_padding,
            contact_policy='phase/body/location/depth bounded; no global ACM bypass',
            scene_scope='arm + stock gripper + padded D435i + registered mount + padded table/oriented cube; USB cable unmodelled',
            stages=results, blockers=blockers)
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--proposal', type=Path, required=True)
    p.add_argument('--object-report',type=Path,required=True)
    p.add_argument('--camera-profile',type=Path,required=True)
    a=p.parse_args()
    prop, objpath, cam = [v.resolve(strict=True) for v in (a.proposal,a.object_report,a.camera_profile)]
    data, obj, camera, n, top, height, width = verify_source(prop,objpath,cam)
    tcp = json.loads((ROOT/'config/tcp_nominal_stock.json').read_text(encoding='utf-8'))
    model = PiperLModel(flange_from_tcp=tcp['flange_from_tcp'])
    stages = dense_phases(data,model)
    result = audit_moveit(stages,model,n,top,height,width,obj,camera)
    result.update(purpose='FULL_GRASP_PHASE_AWARE_OFFLINE_SCREENING',
        proposal_sha256=sha(prop),object_report_sha256=sha(objpath),
        camera_profile_sha256=sha(cam), hardware_control_sent=False,
        hardware_execution_permitted=False, collision_check_is_not_contact_permission=True)
    print(json.dumps(result,ensure_ascii=False))

if __name__=='__main__': main()
