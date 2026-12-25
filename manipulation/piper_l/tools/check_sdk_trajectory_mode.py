#!/usr/bin/env python3
"""Installed SDK packet-generation regression; never connects to CAN."""
import json
from importlib.metadata import version
from pyAgxArm import create_agx_arm_config,AgxArmFactory,ArmModel

def main():
    if version('pyAgxArm')!='1.0.0':raise RuntimeError('review SDK version first')
    arm=AgxArmFactory.create_arm(create_agx_arm_config(robot=ArmModel.PIPER_L,
        firmeware_version='v189',interface='socketcan',channel='can0'))
    # Fake transport is confined to this OFFLINE test. No connect() call.
    modes=[];targets=[]
    arm._send_msg=lambda msg:modes.append(type(msg).__name__)
    arm._send_msgs=lambda msgs:targets.append([type(msg).__name__ for msg in msgs])
    arm.set_speed_percent(1);arm.set_motion_mode('j')
    modes.clear();targets.clear()
    for _ in range(3):arm.move_j([0.,.1,-.1,0.,.1,0.])
    before=(len(modes),len(targets))
    assert before==(3,3)
    arm.set_auto_set_motion_mode_enabled(False)
    modes.clear();targets.clear()
    for _ in range(3):arm.move_j([0.,.1,-.1,0.,.1,0.])
    after=(len(modes),len(targets))
    assert after==(0,3)
    assert arm.get_auto_set_motion_mode_enabled() is False
    print(json.dumps(dict(status='PASS',default_auto_mode=dict(mode_messages=before[0],joint_batches=before[1]),
        explicit_mode_only=dict(mode_messages=after[0],joint_batches=after[1]),hardware_connected=False)))
if __name__=='__main__':main()
