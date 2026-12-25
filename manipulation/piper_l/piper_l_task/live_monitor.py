"""Read-only numerical helpers for the live desktop monitor. No actuator imports."""
import math
import numpy as np


def probe_depth(raw, u, v, unit, profile):
    h,w=raw.shape
    if not (0<=u<w and 0<=v<h):raise ValueError('pixel outside image')
    values=raw[max(0,v-3):min(h,v+4),max(0,u-3):min(w,u+4)].astype(float)*unit
    values=values[(values>0)&np.isfinite(values)]
    if len(values)<5:return dict(raw_mm=None,corrected_mm=None,calibrated=False,pixels=int(len(values)))
    z=float(np.median(values));lo,hi=profile['valid_raw_depth_m'];valid=lo<=z<=hi
    return dict(raw_mm=z*1000,corrected_mm=z*profile['depth_multiplier']*1000 if valid else None,
        calibrated=bool(valid),pixels=int(len(values)),spread_mm=float(np.ptp(values)*1000))


def model_clearances(model, joints, plane):
    tcp=model.fk(joints)
    tilt=math.degrees(math.acos(float(np.clip(-tcp[2,2],-1,1))))
    gap=None if plane is None else float((tcp[:3,3]@np.asarray(plane['normal'])+plane['offset_m'])*1000)
    return dict(tip_to_table_mm=gap,
        tcp_base_mm=(tcp[:3,3]*1000).tolist(),tool_tilt_deg=tilt)
