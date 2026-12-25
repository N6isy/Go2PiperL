#!/usr/bin/env python3
"""Register the supplied compound CAD by its stock gripper, isolate mount only.

Uses the fixed upstream mesh origin and four axial rotations; refuses ambiguous
or geometrically inconsistent alignment. No robot or camera API.
"""
import argparse,hashlib,itertools,json,shutil,sys,xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
import trimesh
from scipy.spatial.transform import Rotation

ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from piper_l_task.geometry import xyz_rpy
from piper_l_task.camera_collision import housing


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--assembly',required=True,type=Path);p.add_argument('--upstream-urdf',required=True,type=Path)
    p.add_argument('--output',required=True,type=Path);a=p.parse_args()
    a.output.mkdir(parents=True,exist_ok=False)
    source=ET.parse(a.upstream_urdf).getroot()
    visuals=[v for v in source.findall('.//visual') if any('camera_v3.dae' in m.get('filename','') for m in v.findall('.//mesh'))]
    if len(visuals)!=1:raise ValueError('one pinned camera_v3 visual transform required')
    origin=visuals[0].find('origin')
    original=xyz_rpy(list(map(float,origin.get('xyz').split())),list(map(float,origin.get('rpy').split())))
    reference=trimesh.load_mesh(ROOT/'vendor/assets/agx_gripper/meshes/gripper_base.stl',process=False)
    reference.apply_translation([0,0,.0045])
    flange=trimesh.load_mesh(ROOT/'vendor/assets/piper_l/meshes/flange.stl',process=False)
    reference=trimesh.util.concatenate([reference,flange])
    old=trimesh.util.concatenate([trimesh.load_mesh(a.assembly/'meshes'/f'part_{i:02d}.obj',process=False) for i in range(9,14)])
    fits=[]
    for degree in (0,90,180,270):
        transform=xyz_rpy([0,0,0],[0,0,np.deg2rad(degree)])@original
        copy=old.copy();copy.apply_transform(transform)
        error=float(np.max(np.abs(copy.bounds-reference.bounds)))
        fits.append((error,degree,transform))
    fits.sort(key=lambda item:item[0]);error,degree,transform=fits[0]
    if error>.003 or fits[1][0]-error<.003:raise ValueError('stock gripper does not uniquely match PiPER-L flange convention')
    bracket=trimesh.load_mesh(a.assembly/'meshes/part_00.obj',process=False);bracket.apply_transform(transform)
    # Conservative watertight collision hull includes holes, plus2mm per axis.
    offsets=np.array(list(itertools.product((-.002,.002),repeat=3)))
    collision=trimesh.convex.convex_hull((bracket.vertices[:,None,:]+offsets[None,:,:]).reshape(-1,3))
    bracket.export(a.output/'mount_registered.stl');collision.export(a.output/'mount_collision_hull.stl')
    camera=trimesh.load_mesh(a.assembly/'meshes/part_08.obj',process=False);camera.apply_transform(transform)
    he=json.loads((ROOT/'config/hand_eye_20261024.json').read_text());actual=housing(he['flange_from_camera_optical'])
    delta=float(np.linalg.norm(camera.bounds.mean(axis=0)-np.array(actual['flange_from_box'])[:3,3]))
    if delta>.010:raise ValueError('CAD camera location differs from hand-eye housing estimate >10mm')
    report=dict(status='REGISTERED_BY_STOCK_GRIPPER_GEOMETRY',source_assembly=str(a.assembly.resolve()),
        source_part='part_00.obj',source_sha256=hashlib.sha256((a.assembly/'meshes/part_00.obj').read_bytes()).hexdigest(),
        upstream_commit='ac41fcbcdda598f01b51cf6175ed9a24d0dacadc',
        upstream_origin_xyz=origin.get('xyz'),upstream_origin_rpy=origin.get('rpy'),
        chosen_axial_rotation_deg=degree,gripper_bounds_max_error_m=error,
        flange_from_source=transform.tolist(),bracket_bounds_flange_m=bracket.bounds.tolist(),
        camera_center_discrepancy_m=delta,collision_padding_m=.002,
        collision_model='convex hull of bracket only, padded2mm; hollow areas conservatively filled',
        compound_camera_and_gripper_parts_excluded=True,
        physical_alignment_precision_verified=False,cable_included=False,hardware_execution=False)
    (a.output/'registration.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
    shutil.copyfile(a.assembly/'LICENSE',a.output/'LICENSE')
    print(json.dumps(report,ensure_ascii=False),flush=True)


if __name__=='__main__':main()
