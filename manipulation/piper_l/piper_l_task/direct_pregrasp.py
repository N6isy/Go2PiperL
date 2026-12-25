"""Generate a complete no-contact correction from a validated RGB-D pair."""
from copy import deepcopy

import numpy as np

from .cube_grasp import CubeGraspParameters
from .geometry import unit
from .object_grasp import body_from_report, parameters


def target(report, tcp):
    body = body_from_report(report)
    normal = unit(body['normal'])
    contact = np.asarray(report['object_geometry']['surface_center_m'])
    difference = tcp[:3, 3] - contact
    height = float(difference @ normal)
    error = float(np.linalg.norm(difference - height * normal))
    try:
        parameters(body, tcp, CubeGraspParameters())
    except ValueError:
        aligned = False
    else:
        aligned = True

    proposal = deepcopy(report)
    candidates = proposal['candidates']
    if report['target_class'] == 'bowl':
        # Keep the observed rim point. Either sign of the radial closing axis
        # is valid for the stock parallel jaws and keeps the same contact.
        candidates = [candidate for candidate in candidates if candidate['index'] == 0]
        if candidates:
            opposite = deepcopy(candidates[0])
            opposite['index'] = 1 + max(candidate['index'] for candidate in proposal['candidates'])
            for phase in ('pregrasp', 'grasp', 'lift'):
                pose = np.asarray(opposite[phase], dtype=float)
                pose[:3, :2] *= -1
                opposite[phase] = pose.tolist()
            candidates.append(opposite)
    for candidate in candidates:
        pose = np.asarray(candidate['pregrasp'], dtype=float)
        if .055 <= height <= .15:
            pose[:3, 3] += normal * ((tcp[:3, 3] - pose[:3, 3]) @ normal)
        candidate['pregrasp'] = pose.tolist()
    if not candidates:
        raise ValueError('no class-specific pregrasp candidates')
    proposal['candidates'] = candidates
    return proposal, aligned, error
