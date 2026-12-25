"""Conservative known-object plus coarse-localisation uncertainty, no motion."""
import math
from .object_profiles import profiles


def coarse_obstacle(hint):
    if (hint.get('kind')!='PIPER_L_COARSE_VIEW_HINT' or hint.get('grasp_geometry_valid') is not False
        or hint.get('status')!='VIEWPOINT_HINT_ONLY'):
        raise ValueError('coarse observation hint required for observation obstacle')
    p=profiles()[hint['target_class']]
    height=p['height_m']
    if hint['target_class']=='bowl':
        footprint=p['radius_m'];uncertainty=max(height,2*footprint)
    elif hint['target_class']=='zucchini':
        footprint=.5*math.hypot(p['length_m'],p['width_m']);uncertainty=max(height,p['length_m'])
    else:
        footprint=p['width_m']/math.sqrt(2);uncertainty=max(height,p['width_m'])
    if (not all(math.isfinite(float(hint[k])) for k in ('cube_size_m','uncertainty_radius_m'))
        or abs(float(hint['cube_size_m'])-height)>1e-9
        or abs(float(hint['uncertainty_radius_m'])-uncertainty)>1e-9):
        raise ValueError('coarse uncertainty/size differs from known object profile; reobserve and replan')
    from .cube_grasp import GO2_NORMAL_TRIAL, GO2_NORMAL_TRIAL_CLASSES, GO2_NORMAL_TRIAL_DEG, trial_enabled
    min_nz = (math.cos(math.radians(GO2_NORMAL_TRIAL_DEG))
              if (trial_enabled() and hint.get('target_class') in GO2_NORMAL_TRIAL_CLASSES
                  and hint.get('support_normal_trial') == GO2_NORMAL_TRIAL
                  and not hint.get('diagnostic_only'))
              else .99)
    top=list(hint['object_geometry']['surface_center_m']);normal=list(hint['table']['normal'])
    if (len(top)!=3 or len(normal)!=3 or not all(math.isfinite(v) for v in top+normal)
        or abs(sum(v*v for v in normal)-1)>.002001 or normal[2]<min_nz
        or abs(sum(t*n for t,n in zip(top,normal))+hint['table']['offset_m']-height)>.000001):
        raise ValueError('coarse observation object/support geometry inconsistent')
    # Do not mistake the object's vertical height for its horizontal extent.
    # Keep all coarse uncertainty and enclose every possible object heading.
    radius=uncertainty+footprint;enclosing_height=max(.05,height)
    return dict(top=top,normal=normal,radius_m=radius,height_m=enclosing_height,
        center=[t-.5*enclosing_height*n for t,n in zip(top,normal)])


def manifest_obstacle(manifest):
    """Recompute from the bound source hint instead of widening return limits."""
    import json
    from pathlib import Path
    plan=json.loads(Path(manifest['source_plan']).read_text())
    hint=json.loads(Path(plan['source_proposal']).read_text())
    obstacle=coarse_obstacle(hint)
    for key,value in [('cube_envelope_radius_m',obstacle['radius_m']),('cube_envelope_height_m',obstacle['height_m'])]:
        if not math.isfinite(float(manifest[key])) or abs(float(manifest[key])-value)>1e-9:raise ValueError('observation obstacle differs from source; regenerate plan')
    if (manifest['cube_top_base_m']!=obstacle['top'] or manifest['table']!=hint['table']):
        raise ValueError('observation support/target differs from source hint')
    return obstacle
