#!/usr/bin/env python3
"""Check all fixed small-wrist samples against isolated MoveIt self collision."""
import json
import math
import os
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from piper_l_task.calibration_sweep import POSES,wrist_path


def main():
    if os.environ.get('ROS_DOMAIN_ID')!='51': raise RuntimeError('offline domain51 required')
    import rclpy
    from moveit_msgs.srv import GetStateValidity
    rclpy.init()
    node=rclpy.create_node('piper_l_calibration_collision_check')
    client=node.create_client(GetStateValidity,'/piper_l/check_state_validity')
    checked=0
    q=(math.pi/2,0.,0.,0.,0.,0.)
    try:
        if not client.wait_for_service(timeout_sec=8.): raise RuntimeError('no isolated MoveIt service')
        for j4,j5,role in POSES:
            command_path=wrist_path(q,j4,j5,1.)
            dense=[q]
            previous=q
            for command in command_path:
                dense.extend([tuple((a+b)*.5 for a,b in zip(previous,command)),command])
                previous=command
            for target in dense:
                request=GetStateValidity.Request()
                request.robot_state.joint_state.name=[f'joint{i}' for i in range(1,7)]+['gripper']
                request.robot_state.joint_state.position=list(target)+[.0946]
                request.robot_state.is_diff=False
                future=client.call_async(request)
                rclpy.spin_until_future_complete(node,future,timeout_sec=3.)
                if not future.done() or future.result() is None: raise TimeoutError('state check timeout')
                checked+=1
                if not future.result().valid:
                    contacts=[(c.contact_body_1,c.contact_body_2) for c in future.result().contacts]
                    raise RuntimeError(str(dict(q_deg=[math.degrees(v) for v in target],contacts=contacts)))
                q=target
        print(json.dumps(dict(self_collision_checked_states=checked,valid=True,
            checked_scope='official arm and gripper meshes only; no measured camera/table/cable geometry',
            hardware_execution=False,poses=POSES)),flush=True)
    finally:
        node.destroy_node(); rclpy.shutdown()


if __name__=='__main__': main()
