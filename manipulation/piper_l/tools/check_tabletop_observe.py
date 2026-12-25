#!/usr/bin/env python3
"""Isolated MoveIt checks for fixed J5 observation path and estimated tabletop."""
import argparse,json,math,os,hashlib,time
from pathlib import Path
import sys
import numpy as np
from scipy.spatial.transform import Rotation
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from piper_l_task.bench_tabletop_observe import observe_path
from piper_l_task.geometry import rotation_from_up


def main():
    p=argparse.ArgumentParser(description=__doc__)
    inputs=p.add_mutually_exclusive_group(required=True);inputs.add_argument('--snapshot',type=Path);inputs.add_argument('--hover-manifest',type=Path)
    a=p.parse_args();d=json.loads((a.hover_manifest or a.snapshot).read_text())
    if a.hover_manifest:
        q=tuple(d['start_joints_rad']);path=d['command_joints_rad'];degree=None
        if d.get('operation')=='D1_MOVE_TOP_OBSERVE':
            from piper_l_task.top_observation import observation_joint_margin,OBSERVATION_JOINT_MARGIN_DEG
            from piper_l_task.model import PiperLModel
            if d.get('joint_interior_margin_deg')!=OBSERVATION_JOINT_MARGIN_DEG:
                raise ValueError('observation joint margin missing; replan from fresh observation')
            margin_model=PiperLModel(flange_from_tcp=np.eye(4))
            for point in [q]+path:observation_joint_margin(margin_model,point)
    else:
        q=tuple(d['joints_rad']);degree=d['goal_j5_deg'];path=observe_path(q,degree)
        if d.get('execution_mode')=='continuous_segments' and path:path=[path[-1]]
    if os.environ.get('ROS_DOMAIN_ID')!='51':raise RuntimeError('isolated domain51 required')
    from piper_l_task.offline_moveit_daemon import wait_for_active_lease
    wait_for_active_lease()
    import rclpy
    from moveit_msgs.srv import GetStateValidity,ApplyPlanningScene
    from moveit_msgs.msg import CollisionObject
    from shape_msgs.msg import SolidPrimitive
    from geometry_msgs.msg import Pose
    rclpy.init();node=rclpy.create_node('piper_l_table_observe_collision_check')
    check=node.create_client(GetStateValidity,'/piper_l/check_state_validity')
    apply=node.create_client(ApplyPlanningScene,'/piper_l/apply_planning_scene')
    def wait(f):
        rclpy.spin_until_future_complete(node,f,timeout_sec=3)
        if not f.done() or f.result() is None:raise TimeoutError('MoveIt service timeout')
        return f.result()
    try:
        if not check.wait_for_service(timeout_sec=8) or not apply.wait_for_service(timeout_sec=3):
            raise RuntimeError('isolated MoveIt scene services absent')
        n=np.array(d['table']['normal']);n/=np.linalg.norm(n);offset=d['table']['offset_m']
        # A conservative plane-wide slab, top5mm below the observed surface.
        # Physical clearance of the camera cable and mount remains manual.
        center=-(offset+.005+.25)*n
        rot=Rotation.from_matrix(rotation_from_up(n))
        pose=Pose();pose.position.x,pose.position.y,pose.position.z=map(float,center)
        pose.orientation.x,pose.orientation.y,pose.orientation.z,pose.orientation.w=map(float,rot.as_quat())
        table=CollisionObject(id='observed_table',operation=CollisionObject.ADD)
        table.header.frame_id='base_link';table.primitives=[SolidPrimitive(type=SolidPrimitive.BOX,dimensions=[2.,2.,.5])]
        table.primitive_poses=[pose]
        request=ApplyPlanningScene.Request();request.scene.is_diff=True
        request.scene.world.collision_objects=[table]
        static_scene_obstacles=()
        if a.hover_manifest and d.get('unobserved_target_envelope') is True:
            from piper_l_task.side_observation import validate_unobserved_scene
            validate_unobserved_scene(d)
            # The elevated support slab already encloses every known object
            # before localisation; no fabricated point obstacle is introduced.
        elif a.hover_manifest and d.get('target_body'):
            from piper_l_task.object_shapes import collision_object
            body=d['target_body']
            request.scene.world.collision_objects.append(collision_object(body,'no_contact_target','base_link',body['pose_base']))
            static_scene_obstacles=('no_contact_target',)
        elif a.hover_manifest:
            if d.get('operation')=='D1_MOVE_TOP_OBSERVE':
                from piper_l_task.observation_envelope import manifest_obstacle
                obstacle=manifest_obstacle(d)
            else:
                from piper_l_task.return_ready import empty_obstacle
                obstacle=empty_obstacle(d['cube_top_base_m'],n,
                    d.get('cube_envelope_radius_m',.036),d.get('cube_envelope_height_m',.05))
            cube=CollisionObject(id='no_contact_cube_envelope',operation=CollisionObject.ADD)
            cube.header.frame_id='base_link';cube.primitives=[SolidPrimitive(type=SolidPrimitive.CYLINDER,dimensions=[obstacle['height_m'],obstacle['radius_m']])]
            cp=Pose();center=obstacle['center']
            cp.position.x,cp.position.y,cp.position.z=map(float,center);cp.orientation=pose.orientation
            cube.primitive_poses=[cp];request.scene.world.collision_objects.append(cube)
            static_scene_obstacles=('no_contact_cube_envelope',)
        if not wait(apply.call_async(request)).success:raise RuntimeError('table scene not applied')
        from piper_l_task.table_support import apply_fixed_table_support
        apply_fixed_table_support(node,wait,apply,
            static_scene_obstacles=static_scene_obstacles)
        checked=0;previous=q
        joint_names=[f'joint{i}' for i in range(1,7)]+['gripper']
        all_points=[]
        all_requests=[]
        for target in [q]+path:
            count=max(1,math.ceil(max(abs(a-b) for a,b in zip(previous,target))/math.radians(.25)))
            for i in range(1,count+1):
                point=[a+(b-a)*i/count for a,b in zip(previous,target)]
                request=GetStateValidity.Request()
                request.robot_state.joint_state.name=joint_names
                request.robot_state.joint_state.position=point+[d['gripper_width_m']]
                all_points.append(point)
                all_requests.append(request)
            previous=target
        # ROS 2 Humble service default QoS is KEEP_LAST depth=10; cap in-flight <= 6 to prevent queue drop.
        batch_size=6
        for start_idx in range(0,len(all_requests),batch_size):
            chunk_pts=all_points[start_idx:start_idx+batch_size]
            chunk_reqs=all_requests[start_idx:start_idx+batch_size]
            futures=[check.call_async(req) for req in chunk_reqs]
            deadline=time.monotonic()+2.5
            while not all(f.done() for f in futures):
                if time.monotonic()>=deadline:break
                rclpy.spin_once(node,timeout_sec=0.005)
            for point,req,f in zip(chunk_pts,chunk_reqs,futures):
                if f.done() and f.result() is not None:
                    result=f.result()
                else:
                    result=wait(check.call_async(req))
                checked+=1
                if not result.valid:raise RuntimeError(str(dict(q_deg=np.degrees(point).tolist(),contacts=[(c.contact_body_1,c.contact_body_2) for c in result.contacts])))
        report=dict(valid=True,purpose='TABLETOP_HOVER_COMMANDS' if a.hover_manifest else 'TABLETOP_OBSERVE',start_q_deg=np.degrees(q).tolist(),
            execution_mode=d.get('execution_mode','incremental_1deg'),
            goal_j5_deg=degree,gripper_width_m=d['gripper_width_m'],checked_states=checked,
            table=d['table'],scope=('arm/gripper + padded D435i + registered mount + table + cube envelope; cable unmodelled' if a.hover_manifest else
                'official arm/gripper plus estimated tabletop; camera/mount/cable unmodelled'),hardware_execution=False)
        if a.hover_manifest:report['manifest_sha256']=hashlib.sha256(a.hover_manifest.read_bytes()).hexdigest()
        print(json.dumps(report),flush=True)
    finally:node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
