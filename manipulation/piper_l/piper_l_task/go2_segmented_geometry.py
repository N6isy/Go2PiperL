"""Static Go2 collision candidate: 28 components, official URDF-derived conservative primitives.

This is the exact geometry previously tested in isolation. Its mounting frame and spacer
positions are unverified. No claim of physical clearance or motion permission.
"""
from pathlib import Path
import json, math
import numpy as np
from scipy.spatial.transform import Rotation

OFFICIAL = 'https://github.com/unitreerobotics/unitree_ros/blob/master/robots/go2_description/urdf/go2_description.urdf'
JOINT_NAMES=[f'{leg}_{part}_joint' for leg in ('FR','FL','RR','RL') for part in ('hip','thigh','calf')]

def readj(path):return json.loads(Path(path).read_text(encoding='utf-8'))
def tf(xyz=(0,0,0),rpy=(0,0,0)):
    t=np.eye(4);t[:3,3]=np.asarray(xyz,float)
    t[:3,:3]=Rotation.from_euler('xyz',rpy).as_matrix()
    return t

def tbox(name,T,dims,margin=0):
    dims=np.asarray(dims,float)
    if dims.shape!=(3,) or not np.isfinite(dims).all() or np.any(dims<=0):raise ValueError(name+' bad dimensions')
    if margin<0 or margin>.04:raise ValueError('invalid margin')
    return dict(name='go2_'+name,parent_frame='base_link',base_from_box=np.round(T,10).tolist(),
                dimensions_m=np.round(dims+2*margin,10).tolist(),fixed_contacts=['base_link'])

def leg_boxes(baseT,q,margin):
    if len(q)!=12 or not np.isfinite(q).all():raise ValueError('need all 12 finite Go2 leg angles')
    out=[]
    for k,leg in enumerate(('FR','FL','RR','RL')):
        side=1 if leg.endswith('L') else -1
        front=1 if leg.startswith('F') else -1
        a,b,c=q[3*k:3*k+3]
        hip=baseT @ tf((front*.1934,side*.0465,0)) @ tf(rpy=(a,0,0))
        out.append(tbox(leg+'_hip',hip@tf((0,side*.08,0),(math.pi/2,0,0)),(.092,.092,.04),margin))
        thigh=hip@tf((0,side*.0955,0))@tf(rpy=(0,b,0))
        out.append(tbox(leg+'_thigh',thigh@tf((0,0,-.1065),(0,math.pi/2,0)),(.213,.0245,.034),margin))
        calf=thigh@tf((0,0,-.213))@tf(rpy=(0,c,0))
        r=.012 if leg.endswith('L') else .013
        xyz=(.008,0,-.06) if leg=='FL' else (.01,0,-.06)
        angle=-.21 if leg=='FL' else -.2
        out.append(tbox(leg+'_calf',calf@tf(xyz,(0,angle,0)),(2*r,2*r,.12),margin))
        lower=calf@tf((.020,0,-.148),(0,.05,0))
        out.append(tbox(leg+'_calflower',lower,(.022,.022,.065),margin))
        out.append(tbox(leg+'_calflower1',lower@tf((-.01,0,-.04),(0,.48,0)),(.031,.031,.03),margin))
        out.append(tbox(leg+'_foot',calf@tf((0,0,-.213))@tf((-.002,0,0)),(.044,.044,.044),margin))
    return out

def build_model(root,pose=None,plate_length=None,plate_width=None,margin=.005):
    root=Path(root)
    ref=readj(root/'vendor/go2_body_reference.json')
    mount=readj(root/'config/go2_mount_input.json')
    if mount.get('same_plate_centre_and_orientation') is not True:
        raise ValueError('mount centre/orientation unknown')
    lo,hi=mount['additional_height_interval_m']
    if not (lo<=.012<=hi):raise ValueError('existing mount height interval does not include 12 mm')
    reference_z=float(ref['reference_plate_z_in_go2_base_m'])
    baseT=tf((0,0,-reference_z-.012))
    body=[tbox('official_torso',baseT,(.3762,.0935,.114),margin),
          tbox('official_head_upper',baseT@tf((.285,0,.01)),(.10,.10,.09),margin),
          tbox('official_head_lower',baseT@tf((.293,0,-.06)),(.094,.094,.094),margin)]
    if pose is not None:
        d=readj(pose)
        if d.get('joint_order')!=JOINT_NAMES or not d.get('stable',False):
            raise ValueError('read-only pose must be stable and in official FR FL RR RL joint order')
        q=np.asarray(d['q_rad'],float)
        if len(q)!=12 or not np.isfinite(q).all():raise ValueError('invalid leg angles')
        body+=leg_boxes(baseT,q,margin)
    if (plate_length is None)!=(plate_width is None):
        raise ValueError('plate length and width must be provided together')
    if plate_length is not None:
        if not(.1<=plate_length<=.85 and .06<=plate_width<=.45):
            raise ValueError('plate dimensions outside expected range; measure instead of guessing')
        body.append(tbox('mount_plate',tf((0,0,-.001)),(plate_length,plate_width,.002),margin))
    meta={'go2_official_collision_reference':OFFICIAL,'plate_gap_m':.010,'plate_thickness_m':.002,
          'plate_length_m':plate_length,'plate_width_m':plate_width,
          'leg_pose_supplied':pose is not None,'support_columns_modelled':False,
          'mount_frame_alignment_verified':False,'body_box_margin_each_face_m':margin,
          'safety_status':'OPERATOR_REPORTED_ATTENDED_TRIAL;_NOT_A_METROLOGY_CERTIFICATE'}
    return body,meta

def bound_candidate(root):
    root=Path(root)
    plate=readj(root/'config/go2_plate_geometry.json')
    if (plate.get('length_m'),plate.get('width_m'),plate.get('thickness_m'),plate.get('back_gap_m'),plate.get('padding_per_face_m'))!=(.24,.16,.002,.010,.005):
        raise ValueError('plate geometry does not match audited 28-part candidate')
    pose=root/'config/go2_leg_pose_stationary.json'
    if not pose.is_file():raise FileNotFoundError(pose)
    d=readj(pose)
    if (d.get('stable') is not True or d.get('max_q_drift_rad',1)>.002 or
        d.get('joint_order')!=JOINT_NAMES or not d.get('diagnostic_only_no_motion_authorization',False)):
        raise ValueError('not a qualified read-only Go2 leg pose')
    body,meta=build_model(root,pose,.24,.16,.005)
    if len(body)!=28 or len({x['name'] for x in body})!=28:raise RuntimeError('missing or duplicate Go2 components')
    return body,meta
