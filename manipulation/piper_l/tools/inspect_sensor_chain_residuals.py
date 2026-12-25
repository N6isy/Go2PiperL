#!/usr/bin/env python3
"""Compare recorded RGB PnP and depth planes without fitting a new calibration."""
import argparse,json,sys
from pathlib import Path
import cv2
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT),str(ROOT.parent/'src/d1_manipulation/python')]
from piper_l_task.height_calibration import read_profile
from piper_l_task.board_depth_audit import compare_plane
from piper_l_task.perception import fit_ground_plane_ransac,intersect_rays_with_plane


def angle(a,b):return float(np.degrees(np.arccos(np.clip(np.dot(a,b),-1,1))))


def main():
    p=argparse.ArgumentParser(description=__doc__)
    for name in ('profile','batch','output'):p.add_argument('--'+name,type=Path,required=True)
    a=p.parse_args();profile=read_profile(a.profile,ROOT);H=np.array(profile['flange_from_camera_optical'])
    files=[a.batch/'acquisition/start/sample.json',*sorted((a.batch/'acquisition').glob('pose_*_sample/sample.json'))]
    rows=[]
    for file in files:
        s=json.loads(file.read_text());meta=json.loads((file.parent/'camera_metadata.json').read_text())
        with np.load(file.parent/'camera_snapshot.npz',allow_pickle=False) as z:raw=z['depth_u16'].copy()
        mask=np.zeros(raw.shape,np.uint8)
        cv2.fillConvexPoly(mask,cv2.convexHull(np.rint(s['image_corners']).astype(np.int32)),255)
        mask=cv2.erode(mask,np.ones((7,7),np.uint8))
        depth=raw.astype(float)*meta['depth_scale_m'];B=np.array(s['camera_optical_from_board'])
        F=np.array(s['base_from_flange']);C=F@H;k=meta['intrinsics']
        row=dict(source=str(file),rgb_reprojection_rms_px=s['reprojection_rms_px'],
            rgb_board_normal_base=(C[:3,:3]@B[:3,2]).tolist())
        try:
            original=compare_plane(depth,mask,k,B)
            corrected=compare_plane(depth*profile['depth_multiplier'],mask,k,B)
            row.update(raw_depth_minus_pnp_mm=original['z_difference_median_m']*1000,
                scaled_depth_minus_pnp_mm=corrected['z_difference_median_m']*1000,
                raw_board_depth_m=original['depth_z_median_m'],
                inside_valid_depth_interval=bool(profile['valid_raw_depth_m'][0]<=original['depth_z_median_m']<=profile['valid_raw_depth_m'][1]))
            v,u=np.nonzero(mask);choose=np.arange(0,len(v),8);v,u=v[choose],u[choose];z=depth[v,u]
            good=np.isfinite(z)&(z>=.18)&(z<=1.);v,u,z=v[good],u[good],z[good]
            cloud=np.c_[(u-k['cx'])*z/k['fx'],(v-k['cy'])*z/k['fy'],z]
            n,d,inliers=fit_ground_plane_ransac(cloud,B[:3,2],distance_threshold=.003,normal_tolerance_deg=15)
            row.update(depth_board_normal_base=(C[:3,:3]@n).tolist(),
                rgb_depth_normal_difference_deg=angle(n,B[:3,2]),
                depth_plane_p95_mm=float(np.percentile(np.abs(cloud[inliers]@n+d),95)*1000))
            uv=np.array(s['image_corners']);rays=np.c_[(uv[:,0]-k['cx'])/k['fx'],(uv[:,1]-k['cy'])/k['fy'],np.ones(len(uv))]
            corners=intersect_rays_with_plane(np.zeros(3),rays,n,d)*profile['depth_multiplier']
            row['depth_plane_world_corners']=(corners@C[:3,:3].T+C[:3,3]).tolist()
            raw_z=corners[:,2]/profile['depth_multiplier']
            row['corners_inside_depth_domain']=int(np.count_nonzero((raw_z>=profile['valid_raw_depth_m'][0])&(raw_z<=profile['valid_raw_depth_m'][1])))
        except ValueError as e:row['depth_diagnostic_blocked']=str(e)
        rows.append(row)
    anchor=rows[0]
    for row in rows:
        row['rgb_base_normal_change_deg']=angle(anchor['rgb_board_normal_base'],row['rgb_board_normal_base'])
        if 'depth_board_normal_base' in anchor and 'depth_board_normal_base' in row:
            row['depth_base_normal_change_deg']=angle(anchor['depth_board_normal_base'],row['depth_board_normal_base'])
            row['depth_corner_base_change_mm']=float(np.linalg.norm(np.array(row['depth_plane_world_corners'])-
                anchor['depth_plane_world_corners'],axis=1).max()*1000)
    result=dict(kind='READONLY_SENSOR_CHAIN_RESIDUAL_INSPECTION',observations=rows,
        calibration_modified=False,calibration_installed=False,hardware_control_sent=False,
        diagnostic_only=True,depth_outside_calibration_not_accepted_for_execution=True,
        measurements_using_out_of_domain_pixels_do_not_qualify_sensor=True,
        interpretation='axial translation correction cannot repair board-normal rotation inconsistency; depth/PnP on a small board are both noisy')
    with a.output.open('x') as f:json.dump(result,f,indent=2)
    print(json.dumps(dict(samples=len(rows),max_rgb_base_normal_change_deg=max(x['rgb_base_normal_change_deg'] for x in rows),
        max_depth_base_normal_change_deg=max((x.get('depth_base_normal_change_deg',0) for x in rows)),
        max_depth_corner_base_change_mm=max(x.get('depth_corner_base_change_mm',0) for x in rows),
        report=str(a.output),hardware_control_sent=False)))


if __name__=='__main__':main()
