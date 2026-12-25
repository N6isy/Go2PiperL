"""Original D1 class geometry with PiPER-L stock-tool grasp references."""
from dataclasses import asdict
import math
import numpy as np
from .geometry import unit, vector, downward_pose
from .strategies import ObjectGeometry, Candidate
from .object_profiles import profiles, CLASSES


class ObjectGeometryRejected(ValueError):
    def __init__(self,reason,detail):
        super().__init__(reason);self.detail=detail


def geometry(target,detection,depth,k,t,plane,*,tcp,pregrasp_m=.08,cube_size_m=.05):
    from .tabletop import cube_geometry, points_from_depth
    from .perception import fit_bowl_circle_on_plane, fit_zucchini_axis_on_plane
    if target=='yellow_cube':
        obj,options,quality=cube_geometry(depth,k,t,detection,plane,cube_size_m,pregrasp_m=pregrasp_m)
        physical=profiles()['yellow_cube']
        if abs(cube_size_m-physical['width_m'])>1e-9:
            raise ValueError('cube size differs from the configured known physical object')
        quality['known_physical_width_m']=physical['width_m']
        quality['physical_dimension_source']='config/d1_object_profiles.json:yellow_cube'
        return obj,options,quality
    if target not in CLASSES:raise ValueError('unsupported target class')
    p=profiles()[target];n=unit(plane['normal']);height=p['height_m']
    intrinsic=[k['fx'],0.,k['cx'],0.,k['fy'],k['cy'],0.,0.,1.]
    args=(detection.mask,t[:3,3],t[:3,:3],intrinsic,[0.]*5,n,float(plane['offset_m'])-height)
    points,_,_=points_from_depth(depth,k,t,detection.mask)
    heights=points@n+float(plane['offset_m'])
    above=heights[(heights>.003)&(heights<height+.03)]
    if len(above)<60 or not height-.015<=float(np.quantile(above,.90))<=height+.012:
        raise ValueError('observed object height inconsistent with original D1 object')
    quality=dict(profile_source='config/d1_object_profiles.json',height_m=height,
        observed_height_p90_m=float(np.quantile(above,.90)))
    if target=='bowl':
        # Reuse D1's ground-plane contour fit. Convert its ray projection to
        # the physical rim plane for PiPER's fingertip/top-frame contract.
        ground_args=(detection.mask,t[:3,3],t[:3,:3],intrinsic,[0.]*5,n,float(plane['offset_m']))
        ground_center,ground_radius,support=fit_bowl_circle_on_plane(*ground_args)
        camera_height=float(t[:3,3]@n+plane['offset_m'])
        if camera_height<=height:raise ValueError('camera must be above bowl rim')
        factor=(camera_height-height)/camera_height
        center=t[:3,3]+factor*(np.asarray(ground_center)-t[:3,3]);radius=ground_radius*factor
        quality.update(d1_ground_projection_center_m=np.asarray(ground_center).tolist(),ground_to_rim_scale=factor)
        # The original D1 fitter already requires a robust arc (at least 12
        # contour points and 20% support). A second 50% gate here rejected
        # partially occluded bowls that D1 deliberately supports. Retain the
        # metric identity check; a known object is not a known world position.
        if not .85*p['radius_m']<=radius<=1.15*p['radius_m']:
            raise ObjectGeometryRejected('bowl circle/model dimension mismatch',dict(
                measurement='bowl_rim_circle',radius_m=float(radius),
                required_radius_range_m=[.85*p['radius_m'],1.15*p['radius_m']],
                circle_support=float(support),arc_validation='original_D1_robust_circle'))
        quality.update(observed_radius_m=float(radius),
            dimension_policy='known_D1_physical_object',
            arc_validation='original_D1_robust_circle')
        # As in D1, vision locates the centre; the unchanged physical object
        # supplies the radius and wall geometry, not segmentation scale noise.
        radius=p['radius_m'];insertion=.018
        contact_radius,wall_width=bowl_wall_span(p,height,insertion)
        radial=np.asarray(tcp)[:3,3]-center;radial-=n*(radial@n)
        if np.linalg.norm(radial)<.001:radial=np.array([1.,0.,0.])-n*n[0]
        radial=unit(radial);across=unit(np.cross(n,radial))
        ref=center+contact_radius*radial
        # New observations select the same nearest rim, not a fixed world point.
        options=[]
        for a in np.linspace(0,2*math.pi,24,endpoint=False):
            r=math.cos(a)*radial+math.sin(a)*across;pt=center+contact_radius*r
            options.append(Candidate(target,'piper_l_base',downward_pose(pt+pregrasp_m*n,r,n),
                downward_pose(pt-insertion*n,r,n),downward_pose(pt+(.1-insertion)*n,r,n),p['gripper_open_width_m']))
        obj=ObjectGeometry(target,'piper_l_base',tuple(ref),tuple(radial),wall_width,
            radius_m=float(radius),rim_thickness_m=wall_width)
        quality.update(body_top_center_m=np.asarray(center).tolist(),radius_m=float(radius),
            circle_support=float(support),contact_radius_m=contact_radius,insertion_m=insertion)
    else:
        # Original D1 fits the skeleton at object CENTRE height. Convert only
        # its output point to PiPER's top-reference contract afterwards.
        args=(detection.mask,t[:3,3],t[:3,:3],intrinsic,[0.]*5,n,float(plane['offset_m'])-height/2)
        center,axis,segment,length,width=fit_zucchini_axis_on_plane(*args)
        quality['d1_center_base_m']=np.asarray(center).tolist()
        center=np.asarray(center)+height/2*n
        if not .7*p['length_m']<=length<=1.3*p['length_m'] or not .65*p['width_m']<=width<=1.4*p['width_m']:
            raise ValueError('zucchini silhouette inconsistent with original D1 object')
        axis=unit(axis);closing=unit(np.cross(n,axis));insertion=min(.025,height-.008)
        obj=ObjectGeometry(target,'piper_l_base',tuple(center),tuple(axis),float(width))
        options=[Candidate(target,'piper_l_base',downward_pose(center+pregrasp_m*n,c,n),
            downward_pose(center-insertion*n,c,n),downward_pose(center+(.1-insertion)*n,c,n),float(width)+.01)
            for c in (closing,-closing)]
        quality.update(body_top_center_m=np.asarray(center).tolist(),length_m=float(length),width_m=float(width),
            middle_segment_base_m=np.asarray(segment).tolist(),insertion_m=insertion)
    return obj,options,quality


BOWL_GRASP_INSERTION_M = .024


def bowl_wall_span(profile, height, insertion):
    slope=(profile['radius_m']-profile['bottom_radius_m'])/(profile['wall_top_z_m']-profile['wall_bottom_z_m'])
    half_radial_skin=profile['wall_thickness_m']/(2*math.sqrt(1+slope*slope))
    inner=profile['bottom_radius_m']+slope*(height-insertion-profile['wall_bottom_z_m'])-half_radial_skin
    outer=profile['radius_m']+half_radial_skin
    return (inner+outer)/2,outer-inner


def body_from_report(report):
    target=report.get('target_class')
    if target=='yellow_cube':
        from .cube_grasp import cube_from_report
        return cube_from_report(report)
    if target not in CLASSES or report.get('status')!='GEOMETRY_PROPOSAL_ONLY':
        raise ValueError('accepted class-locked geometry required')
    p=profiles()[target];q=report['geometry_quality'];o=report['object_geometry'];plane=report['table']
    n=unit(plane['normal']);axis=unit(vector(o['axis'])-n*(vector(o['axis'])@n))
    from .cube_grasp import minimum_normal_z
    if n[2]<minimum_normal_z(report) or plane['support_ratio']<.4 or plane['p95_residual_m']>.006:
        raise ValueError('unreliable support geometry')
    top=vector(q['body_top_center_m']);h=float(top@n+plane['offset_m'])
    if abs(h-p['height_m'])>.001:raise ValueError('inconsistent object/support height')
    pose=np.eye(4);pose[:3,:3]=np.column_stack((axis,np.cross(n,axis),n));pose[:3,3]=top-h/2*n
    dims=[2*q['radius_m'],2*q['radius_m'],h] if target=='bowl' else [q['length_m'],q['width_m'],h]
    body=dict(class_name=target,shape=p['shape'],pose_base=pose.tolist(),dimensions_m=dims,
        top_base_m=top.tolist(),grasp_reference_base_m=list(o['surface_center_m']),
        contact_width_m=float(o['width_m']),insertion_m=q['insertion_m'],
        normal=n.tolist(),table_offset_m=float(plane['offset_m']),physical_profile=p)
    if target=='bowl':
        radius,width=bowl_wall_span(p,h,BOWL_GRASP_INSERTION_M)
        body.update(grasp_target_base_m=(top+radius*axis).tolist(),
                    contact_width_m=width,insertion_m=BOWL_GRASP_INSERTION_M)
    return body


def parameters(body,tcp,profile):
    from .cube_grasp import grasp_parameters
    if body.get('class_name','yellow_cube')=='yellow_cube':return grasp_parameters(body,tcp,profile)
    profile.validate();n=unit(body['normal']);ref=vector(body['grasp_reference_base_m']);pose=np.asarray(tcp)
    clearance=float((pose[:3,3]-ref)@n);lateral=pose[:3,3]-ref-clearance*n
    if np.linalg.norm(lateral)>profile.alignment_tolerance_m or not .055<=clearance<=.15:
        raise ValueError('live aligned hover required')
    width=body['contact_width_m'];insertion=body['insertion_m'];height=body['dimensions_m'][2]
    if not .003<=width<=.08:
        raise ValueError('object contact width outside stock finger range')
    if body['class_name']=='zucchini' and height-insertion<.008:
        raise ValueError('object/stock finger contact has no safe table clearance')
    if body['class_name']=='bowl':
        from .finger_contact_geometry import finger_support_clearance
        contact_pose=pose.copy()
        contact_pose[:3,3]=vector(body['grasp_target_base_m'])-insertion*n
        lowest=min(finger_support_clearance(contact_pose,gap,n,body['table_offset_m'])
                   for gap in (0.,.1))
        if lowest<profile.minimum_table_clearance_m:
            raise ValueError('bowl finger CAD clearance is below support margin')
    closing=pose[:3,1];axis=np.asarray(body['pose_base'])[:3,0]
    expected=axis if body['class_name']=='bowl' else np.cross(n,axis)
    if abs(float(closing@expected))<math.cos(math.radians(5)):
        raise ValueError('tool closing direction inconsistent with class grasp strategy')
    compression=min(.002,width*.25)
    if body['class_name'] in ('zucchini','bowl'):
        fixed=profiles()[body['class_name']]
        return dict(width_m=fixed.get('width_m',width),opening_m=fixed['gripper_open_width_m'],
            close_target_m=fixed['gripper_close_width_m'],compression_m=compression,
            insertion_m=insertion,clearance_m=clearance,profile=asdict(profile),
            closure_policy='D1_fixed_aperture_contact_required')
    return dict(width_m=width,opening_m=width+.012,close_target_m=width-compression,
        compression_m=compression,insertion_m=insertion,clearance_m=clearance,profile=asdict(profile))
