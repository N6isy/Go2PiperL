"""Stock gripper CAD reference frames. Not a measured/pivot-calibrated TCP."""
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from .geometry import xyz_rpy,transform

ROOT=Path(__file__).parents[1]


def origin(joint):
    value=joint.find('origin')
    return xyz_rpy([float(v) for v in value.get('xyz','0 0 0').split()],
                   [float(v) for v in value.get('rpy','0 0 0').split()])


def stock_gripper_geometry(opening_m):
    if not np.isfinite(opening_m) or not 0<=opening_m<=.1:
        raise ValueError('stock 100mm gripper opening required')
    root=ET.parse(ROOT/'vendor/piper_l_with_gripper_description.xacro').getroot()
    flange=origin(root.find("joint[@name='flange_joint']"))
    base=flange@origin(root.find("joint[@name='gripper_base_joint']"))
    fingers=[]
    for index in (1,2):
        joint=root.find(f"joint[@name='gripper_joint{index}']")
        axis=np.asarray([float(v) for v in joint.find('axis').get('xyz').split()])
        mimic=joint.find('mimic')
        translation=np.eye(4)
        translation[:3,3]=axis*(opening_m*float(mimic.get('multiplier'))+float(mimic.get('offset','0')))
        fingers.append(transform(base@origin(joint)@translation))
    tcp=np.eye(4)
    tcp[:3,3]=np.mean([frame[:3,3] for frame in fingers],axis=0)
    # Task convention: closing +Y and approach +Z in the flange axes.
    return dict(flange_from_tcp=transform(tcp),flange_from_fingers=fingers,
        measured=False,source='pinned stock agx_gripper URDF finger reference origins')
