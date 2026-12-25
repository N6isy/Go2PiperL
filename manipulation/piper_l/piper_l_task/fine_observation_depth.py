"""Cube fine-view geometry inside the unchanged sensor calibration interval.

Prediction only: fresh RGB-D verification is still required after motion.
No SDK, control, historical target coordinates or calibration fitting.
"""
import copy
import numpy as np
from .geometry import unit


def top_points(report):
    obj=report['object_geometry'];center=np.asarray(obj['surface_center_m'],float)
    n=unit(report['table']['normal']);axis=unit(np.asarray(obj['axis'])-n*np.dot(obj['axis'],n))
    width=float(obj['width_m'])
    if report.get('target_class')!='yellow_cube' or not .025<=width<=.08:
        raise ValueError('known cube geometry required for fine-view prediction')
    across=np.cross(n,axis)
    return np.array([center]+[center+width/2*(i*axis+j*across)for i in (-1,1)for j in (-1,1)])


def predicted_raw_depths(report,tcp,flange_from_tcp,profile):
    camera=np.asarray(tcp)@np.linalg.inv(flange_from_tcp)@np.asarray(profile['flange_from_camera_optical'])
    points=top_points(report)
    return (points-camera[:3,3])@camera[:3,2]/float(profile['depth_multiplier'])


def adjust(report,flange_from_tcp,profile):
    if report.get('status')!='GEOMETRY_PROPOSAL_ONLY':raise ValueError('current geometry proposal required')
    result=copy.deepcopy(report);n=unit(report['table']['normal'])
    lo,hi=map(float,profile['valid_raw_depth_m']);desired=(lo+hi)/2
    # Existing supported cube observation clearance, not a larger workcell.
    lower,upper=.065,.120
    for candidate in result['candidates']:
        tcp=np.asarray(candidate['pregrasp'],float)
        depths=predicted_raw_depths(report,tcp,flange_from_tcp,profile)
        camera=tcp@np.linalg.inv(flange_from_tcp)@np.asarray(profile['flange_from_camera_optical'])
        derivative=-float(n@camera[:3,2])/float(profile['depth_multiplier'])
        if derivative<.5:raise ValueError('fine-view optical axis must face support surface')
        current=float((tcp[:3,3]-np.asarray(report['object_geometry']['surface_center_m']))@n)
        clearance=float(np.clip(current+(desired-depths[0])/derivative,lower,upper))
        tcp[:3,3]+=(clearance-current)*n
        checked=verify(report,tcp,flange_from_tcp,profile)
        candidate['pregrasp']=tcp.tolist()
        candidate['fine_observation_depth']=dict(checked,clearance_m=clearance,
            original_clearance_m=current,desired_raw_center_m=desired)
    result['fine_observation_policy']='current_cube_and_sensor_interval_prediction_not_physical_verification'
    return result


def verify(report,tcp,flange_from_tcp,profile):
    depths=predicted_raw_depths(report,tcp,flange_from_tcp,profile)
    lo,hi=map(float,profile['valid_raw_depth_m'])
    if not np.isfinite(depths).all() or depths.min()<lo or depths.max()>hi:
        raise ValueError('planned cube fine view outside calibrated raw-depth interval')
    return dict(predicted_raw_depth_range_m=[float(depths.min()),float(depths.max())],
        valid_raw_depth_m=[lo,hi],fresh_depth_verification_required=True)
