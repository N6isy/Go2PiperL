#!/usr/bin/env python3
"""Offline exact restart-policy simulation plus MoveIt arm/gripper collision checks."""
import argparse
import json
import math
import os
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from piper_l_task.bench_restart import BenchRestart,restart_start,recovery_segments
from piper_l_task.lifecycle import Snapshot
from piper_l_task.geometry import rotation_from_up


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--snapshot',required=True,type=Path)
    p.add_argument('--observation-fold',action='store_true')
    p.add_argument('--continuous-segments',action='store_true')
    a=p.parse_args(); data=json.loads(a.snapshot.read_text())
    q=tuple(math.radians(v) for v in data['q_deg']);restart_start(q)
    opening=data.get('opening_range_m')
    if opening is not None:
        if (a.observation_fold or a.continuous_segments or not data.get('camera_profile')
                or max(map(abs,q))>math.radians(.25) or len(opening)!=2
                or not 0<=opening[0]<=data['gripper_width_m']<=opening[1]<=.105):
            raise ValueError('verified zero pose and bounded gripper sweep required')
    class Simulation:
        t=10.
        def __init__(self):self.q=q;self.targets=[]
        def read(self,_):return Snapshot((self.t,)*16,self.q,self.q,(0.,)*6,(True,)*6,ctrl_mode=1,motion_mode=1)
        def sleep(self,dt):self.t+=dt
        def set_speed_percent(self,v):assert v==1
        def set_motion_mode(self,v):assert v=='j'
        def move_j(self,target):self.q=tuple(target);self.targets.append(self.q)
    sim=Simulation()
    policy=BenchRestart(sim,sim.read,clock=lambda:sim.t,sleep=sim.sleep,emit=lambda *_:None,speed_percent=1)
    if opening is not None:
        pass  # Fixed arm pose. Only the gripper moves through the checked range.
    elif a.continuous_segments:
        sim.targets=recovery_segments(q,(math.pi/2,0,0,0,0,0) if a.observation_fold else (0,)*6)
    elif a.observation_fold:policy.recover_observation()
    else:policy.incremental_zero(max_steps=policy.step_limit,hold_seconds=5)
    if os.environ.get('ROS_DOMAIN_ID')!='51':raise RuntimeError('offline domain51 required')
    import rclpy
    from moveit_msgs.srv import GetStateValidity,ApplyPlanningScene
    from moveit_msgs.msg import CollisionObject
    from shape_msgs.msg import SolidPrimitive
    from geometry_msgs.msg import Pose
    from scipy.spatial.transform import Rotation
    rclpy.init(); node=rclpy.create_node('piper_l_restart_path_check')
    client=node.create_client(GetStateValidity,'/piper_l/check_state_validity')
    checked=0
    try:
        if not client.wait_for_service(timeout_sec=8):raise RuntimeError('isolated MoveIt service absent')
        if 'table' in data:
            import numpy as np
            plane=data['table'];n=np.asarray(plane['normal']);offset=plane['offset_m']
            pose=Pose();pose.position.x,pose.position.y,pose.position.z=map(float,-(offset+.005+.25)*n)
            pose.orientation.x,pose.orientation.y,pose.orientation.z,pose.orientation.w=map(float,Rotation.from_matrix(rotation_from_up(n)).as_quat())
            table=CollisionObject(id='observed_table',operation=CollisionObject.ADD);table.header.frame_id='base_link'
            table.primitives=[SolidPrimitive(type=SolidPrimitive.BOX,dimensions=[2.,2.,.5])];table.primitive_poses=[pose]
            apply=node.create_client(ApplyPlanningScene,'/piper_l/apply_planning_scene')
            if not apply.wait_for_service(timeout_sec=3):raise RuntimeError('table scene service absent')
            scene=ApplyPlanningScene.Request();scene.scene.is_diff=True;scene.scene.world.collision_objects=[table]
            f=apply.call_async(scene);rclpy.spin_until_future_complete(node,f,timeout_sec=3)
            if not f.done() or f.result() is None or not f.result().success:raise RuntimeError('table scene update failed')
        def check(point,width):
            nonlocal checked
            request=GetStateValidity.Request()
            request.robot_state.joint_state.name=[f'joint{i}' for i in range(1,7)]+['gripper']
            request.robot_state.joint_state.position=list(point)+[width]
            request.robot_state.is_diff=False
            future=client.call_async(request)
            rclpy.spin_until_future_complete(node,future,timeout_sec=3)
            if not future.done() or future.result() is None:raise TimeoutError('collision check timeout')
            checked+=1
            if not future.result().valid:
                raise RuntimeError(str(dict(q_deg=[math.degrees(v) for v in point],width_m=width,
                    contacts=[(c.contact_body_1,c.contact_body_2) for c in future.result().contacts])))
        if opening is not None:
            lo,hi=opening
            count=max(1,math.ceil((hi-lo)/.001))
            for i in range(count+1):
                check(q,lo+(hi-lo)*i/count)
            print(json.dumps(dict(valid=True,purpose='ZERO_GRIPPER_SWEEP',q_deg=data['q_deg'],
                                  opening_range_m=opening,checked_states=checked,hardware_execution=False)),flush=True)
            return
        previous=q
        for target in [q]+sim.targets:
            count=max(1,math.ceil(max(abs(a-b) for a,b in zip(previous,target))/math.radians(.25)))
            for i in range(1,count+1):
                point=tuple(a+(b-a)*i/count for a,b in zip(previous,target))
                check(point,data['gripper_width_m'])
            previous=target
        print(json.dumps(dict(valid=True,checked_states=checked,command_count=len(sim.targets),
            execution_mode='continuous_segments' if a.continuous_segments else 'incremental_1deg',
            start_q_deg=data['q_deg'],goal_q_deg=[90,0,0,0,0,0] if a.observation_fold else [0]*6,gripper_width_m=data['gripper_width_m'],
            scope=(('arm/gripper + registered camera/mount + estimated table; cable unmodelled' if 'table' in data else
                    'arm/gripper + registered camera/mount; table and cable unmodelled') if data.get('camera_profile') else
                'official arm/gripper self collision only; table, camera, cables not measured'),
            hardware_execution=False)),flush=True)
    finally:node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
