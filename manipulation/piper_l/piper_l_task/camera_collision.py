"""D435i housing proxy from installed official RealSense URDF dimensions.

Nominal internal extrinsics, padded5mm per face. Does not model the support or
USB cable, and cannot establish the physical mount envelope by itself.
"""
import numpy as np
from .geometry import xyz_rpy,transform


def housing(flange_from_color_optical):
    link_from_color=xyz_rpy([0.,.015,0.],[-np.pi/2,0.,-np.pi/2])
    link_from_box=xyz_rpy([0.,-.0175,0.],[0.,0.,0.])
    return dict(name='wrist_d435i_housing',parent_frame='link6',
        flange_from_box=(transform(flange_from_color_optical)@np.linalg.inv(link_from_color)@link_from_box).tolist(),
        dimensions_m=[.03505,.100,.035],padding_per_face_m=.005,
        source='/opt/ros/humble/share/realsense2_description/urdf/_d435.urdf.xacro',
        nominal_internal_extrinsics=True,bracket_included=False,cable_included=False,
        physical_mount_envelope_verified=False)
