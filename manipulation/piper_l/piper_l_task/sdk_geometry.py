"""Public pyAgxArm geometry APIs, with an unconnected math-only instance.

No connect, enable, query or movement. URDF remains the independent collision/IK
model. The installed SDK is reused; no SDK source or calibration is modified.
"""
import math
from functools import lru_cache


def pose6(value):
    values=list(map(float,value))
    if len(values)!=6 or not all(map(math.isfinite,values)):
        raise ValueError('six finite SDK coordinates required')
    if abs(values[3])>math.pi or abs(values[4])>math.pi/2 or abs(values[5])>math.pi:
        raise ValueError('SDK Euler range exceeded; refuse silent clamping')
    return values


class SdkGeometry:
    def __init__(self,tcp_offset=(0,0,0,0,0,0),*,arm=None):
        if arm is None:
            from importlib.metadata import version
            if version('pyAgxArm')!='1.0.0':raise ValueError('review changed SDK before geometry replacement')
            from pyAgxArm import create_agx_arm_config,AgxArmFactory,ArmModel
            arm=AgxArmFactory.create_arm(create_agx_arm_config(
                robot=ArmModel.PIPER_L,firmeware_version='v189',auto_connect=False))
        self.arm=arm
        self.arm.set_tcp_offset(pose6(tcp_offset))  # Local SDK math, no TX.

    def fk(self,joints):
        q=list(map(float,joints))
        if len(q)!=6 or not all(map(math.isfinite,q)):raise ValueError('six finite joints required')
        return pose6(self.arm.fk(q))

    def flange_to_tcp(self,pose):return pose6(self.arm.get_flange2tcp_pose(pose6(pose)))
    def tcp_to_flange(self,pose):return pose6(self.arm.get_tcp2flange_pose(pose6(pose)))


@lru_cache(maxsize=4)
def geometry(tcp_offset=(0,0,0,0,0,0)):
    return SdkGeometry(tcp_offset)


def flange_matrix(joints):
    from .geometry import xyz_rpy
    pose=geometry().fk(joints)
    return xyz_rpy(pose[:3],pose[3:])


def configure_tcp(arm,matrix):
    from pyAgxArm.utiles.tf import T16_to_pose6
    rows=[list(map(float,row))for row in matrix]
    if len(rows)!=4 or any(len(row)!=4 for row in rows):raise ValueError('4x4 TCP required')
    offset=pose6(T16_to_pose6([x for row in rows for x in row]))
    arm.set_tcp_offset(offset)
    return offset
