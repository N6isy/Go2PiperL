"""Dimensions and collision decomposition from the ORIGINAL D1 test objects.

No D1 joints, extrinsics or TCP are copied. Fixed D1 gripper displacements are
converted to PiPER total aperture using the pinned D1 URDF definition. Profiles
describe physical objects; positions and yaw come from each new observation.
"""
from pathlib import Path
import hashlib
import json

CLASSES=('yellow_cube','bowl','zucchini')

def profiles(root=None):
    root=Path(root) if root else Path(__file__).resolve().parents[1]
    data=json.loads((root/'config/d1_object_profiles.json').read_text())
    for rel,digest in data['sources_sha256'].items():
        if hashlib.sha256((root/rel).read_bytes()).hexdigest()!=digest:
            raise ValueError('original D1 object source changed: '+rel)
    return data['objects']
