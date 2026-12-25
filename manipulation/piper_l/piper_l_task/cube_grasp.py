"""D1 yellow-cube strategy geometry adapted to the PiPER-L tool, in SI units.

Observe/quarter-turn candidates/FINETUNE/confirm live descent/attach/lift are
retained. Robot joint targets and D1 gripper conversions are deliberately absent.
"""
from dataclasses import dataclass, asdict
import math
import os
import numpy as np
from .geometry import unit, vector


GO2_NORMAL_TRIAL_ENV = 'PIPER_GO2_SUPPORT_NORMAL_TRIAL'
GO2_NORMAL_TRIAL = 'go2_stationary_9p5_deg'
GO2_NORMAL_TRIAL_CLASSES = ('yellow_cube', 'zucchini', 'bowl')
GO2_NORMAL_TRIAL_DEG = 9.5
MINIMUM_FINGER_SUPPORT_CLEARANCE_M = .015


def trial_enabled():
    return os.environ.get(GO2_NORMAL_TRIAL_ENV) == GO2_NORMAL_TRIAL


def minimum_normal_z(report=None):
    if (trial_enabled() and report and report.get('target_class') in GO2_NORMAL_TRIAL_CLASSES
            and report.get('status') == 'GEOMETRY_PROPOSAL_ONLY'
            and report.get('diagnostic_only') is False
            and report.get('support_plane_policy') == 'LIVE_RGBD'
            and report.get('support_normal_trial') == GO2_NORMAL_TRIAL):
        return math.cos(math.radians(GO2_NORMAL_TRIAL_DEG))
    return .99


@dataclass(frozen=True)
class CubeGraspParameters:
    opening_margin_m: float = .010
    close_compression_m: float = .002
    # Nominal side-grasp target. The measured support plane can reduce it.
    insertion_fraction: float = .52
    minimum_table_clearance_m: float = MINIMUM_FINGER_SUPPORT_CLEARANCE_M
    lift_distance_m: float = .030
    retreat_clearance_m: float = .055
    alignment_tolerance_m: float = .004
    object_padding_m: float = .002
    table_padding_m: float = .002
    maximum_commands: int = 600

    def validate(self):
        values=asdict(self)
        if not all(math.isfinite(v) for v in values.values()):raise ValueError('finite strategy parameters required')
        if (not .003<=self.opening_margin_m<=.020 or not 0<self.close_compression_m<=.003
            or not 0<self.insertion_fraction<=1 or not MINIMUM_FINGER_SUPPORT_CLEARANCE_M<=self.minimum_table_clearance_m<=.030
            or not .020<=self.lift_distance_m<=.10 or not .055<=self.retreat_clearance_m<=.15
            or not .001<=self.alignment_tolerance_m<=.004 or not .001<=self.object_padding_m<=.004
            or not .001<=self.table_padding_m<=.004 or type(self.maximum_commands) is not int
            or not 100<=self.maximum_commands<=800):
            raise ValueError('strategy parameters outside reviewed physical envelope')


def cube_from_report(report):
    if report.get('status')!='GEOMETRY_PROPOSAL_ONLY' or report.get('target_class')!='yellow_cube':
        raise ValueError('accepted yellow cube RGB-D geometry required')
    obj=report['object_geometry'];plane=report['table'];n=unit(plane['normal'])
    if n[2]<minimum_normal_z(report) or plane['support_ratio']<.4 or plane['p95_residual_m']>.006:
        raise ValueError('unreliable tabletop geometry')
    top=vector(obj['surface_center_m']);height=float(top@n+plane['offset_m'])
    sides=np.asarray(report['geometry_quality']['top_sides_m'],float)
    if sides.shape!=(4,) or not np.isfinite(sides).all() or not np.all((.03<=sides)&(sides<=.075)):
        raise ValueError('cube requires measured top-face sides')
    if not .03<=height<=.075:raise ValueError('cube support height is implausible')
    axis=vector(obj['axis']);axis=unit(axis-(axis@n)*n)
    rotation=np.column_stack((axis,np.cross(n,axis),n))
    # fit_square_on_plane returns opposing pairs. Use their larger mean to
    # avoid assigning an unlabelled contour edge to the wrong object axis.
    side=float(max(np.mean(sides[::2]),np.mean(sides[1::2])))
    measured_side=side
    known=report['geometry_quality'].get('known_physical_width_m')
    if known is not None:
        from .object_profiles import profiles
        if not math.isfinite(known) or abs(known-profiles()['yellow_cube']['width_m'])>1e-9:
            raise ValueError('known cube contact width differs from the physical profile')
        # The projected RGB silhouette includes visible side faces. It is a
        # perception check, NOT a measurement of this known object's solid size.
        side=known
    pose=np.eye(4);pose[:3,:3]=rotation;pose[:3,3]=top-.5*height*n
    result=dict(pose_base=pose.tolist(),dimensions_m=[side,side,height],top_base_m=top.tolist(),
                normal=n.tolist(),table_offset_m=float(plane['offset_m']))
    if known is not None:
        result.update(nominal_contact_width_m=known,observed_outline_width_m=measured_side,
                      physical_dimension_source='config/d1_object_profiles.json:yellow_cube')
    return result


def grasp_parameters(cube, tcp, profile=CubeGraspParameters()):
    profile.validate();n=unit(cube['normal']);top=vector(cube['top_base_m'])
    dims=vector(cube['dimensions_m']);r=np.asarray(cube['pose_base'])[:3,:3]
    closing=np.asarray(tcp)[:3,1]
    # Box projection onto the tool closing direction, valid for either cube yaw.
    projected_width=float(np.abs(r.T@closing)@dims)
    opening=projected_width+profile.opening_margin_m
    width=float(cube.get('nominal_contact_width_m',projected_width))
    if not .030<=width<=.080 or not .030<=projected_width<=.080 or opening>.10:raise ValueError('cube exceeds stock gripper capacity')
    clearance=float((np.asarray(tcp)[:3,3]-top)@n)
    lateral=np.asarray(tcp)[:3,3]-top-clearance*n
    if np.linalg.norm(lateral)>profile.alignment_tolerance_m:raise ValueError('run live FINETUNE before descent')
    if not .055<=clearance<=.15:raise ValueError('live aligned hover required, not a historical descent pose')
    from .finger_contact_geometry import finger_support_clearance
    # Both jaw transforms are affine in aperture. The extrema at the stock
    # range endpoints bound any actual pregrasp or contact aperture.
    support_clearance=min(finger_support_clearance(np.asarray(tcp),gap,n,float(cube['table_offset_m']))
                          for gap in (0.,.1))
    available=support_clearance-clearance-profile.minimum_table_clearance_m
    insertion=min(profile.insertion_fraction*dims[2],available)
    if insertion<.005:raise ValueError('no safe side-contact depth')
    return dict(width_m=width,opening_m=opening,close_target_m=width-profile.close_compression_m,
                projected_body_width_m=projected_width,
                closure_policy='known_physical_width' if 'nominal_contact_width_m' in cube else 'legacy_geometric_projection',
                insertion_m=insertion,clearance_m=clearance,
                estimated_min_finger_support_clearance_m=support_clearance-clearance-insertion,
                profile=asdict(profile))
