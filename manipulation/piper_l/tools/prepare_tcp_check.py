#!/usr/bin/env python3
"""Offline CAD overlay + board standoff IK proposal; never connects to hardware."""
import argparse
import json
import struct
from pathlib import Path
import sys
import cv2
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from piper_l_task.tool_geometry import stock_gripper_geometry,ROOT
from piper_l_task.model import PiperLModel
from piper_l_task.geometry import point_in_frame


def mesh_vertices(path):
    raw=path.read_bytes()
    count=struct.unpack('<I',raw[80:84])[0]
    if len(raw)!=84+50*count: raise ValueError('expected pinned binary STL')
    data=np.frombuffer(raw,offset=84,dtype=np.dtype([('normal','<f4',(3,)),('v','<f4',(3,3)),('attribute','<u2')]))
    return data['v'].astype(float)


def project(points,camera_from_flange,k):
    camera=(camera_from_flange@np.c_[points,np.ones(len(points))].T).T[:,:3]
    uv=(k@camera.T).T
    return uv[:,:2]/uv[:,2:],camera[:,2]


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--sample',type=Path,required=True)
    p.add_argument('--hand-eye',type=Path,default=ROOT/'config/hand_eye_20261024.json')
    p.add_argument('--opening-mm',type=float,default=94.6)
    p.add_argument('--output',type=Path,required=True)
    a=p.parse_args()
    a.output.mkdir(parents=True,exist_ok=False)
    sample=json.loads((a.sample/'sample.json').read_text())
    cal=json.loads(a.hand_eye.read_text())
    if cal['status']!='NUMERIC_FIT_AND_HELD_OUT_PASS': raise ValueError('validated hand-eye needed')
    geometry=stock_gripper_geometry(a.opening_mm*.001)
    camera_from_flange=np.linalg.inv(np.asarray(cal['flange_from_camera_optical']))
    intr=cal['color_intrinsics']
    k=np.array([[intr['fx'],0,intr['cx']],[0,intr['fy'],intr['cy']],[0,0,1.]])
    image=cv2.imread(str(a.sample/'color.png'))
    if image is None or image.shape[:2]!=(intr['height'],intr['width']): raise ValueError('reference image mismatch')
    overlay=image.copy()
    for index,frame in enumerate(geometry['flange_from_fingers'],start=1):
        triangles=mesh_vertices(ROOT/f'vendor/assets/agx_gripper/meshes/gripper_link{index}.stl')
        points=(frame@np.c_[triangles.reshape(-1,3),np.ones(triangles.size//3)].T).T[:,:3]
        uv,z=project(points,camera_from_flange,k)
        uv,z=uv.reshape(-1,3,2),z.reshape(-1,3)
        mask=np.zeros(image.shape[:2],np.uint8)
        for polygon,depth in zip(uv,z):
            if min(depth)>.02 and np.max(abs(polygon))<100000:
                cv2.fillConvexPoly(mask,np.rint(polygon).astype(np.int32),255)
        contours,_=cv2.findContours(mask,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)
        cv2.drawContours(overlay,contours,-1,(255,220,40),2)
    flange_points=[geometry['flange_from_tcp'][:3,3]]+[t[:3,3] for t in geometry['flange_from_fingers']]
    uv,z=project(np.asarray(flange_points),camera_from_flange,k)
    for label,pixel,depth in zip(('NOMINAL TCP','FINGER 1 REF','FINGER 2 REF'),uv,z):
        x,y=np.rint(pixel).astype(int)
        if depth>0 and 0<=x<image.shape[1] and 0<=y<image.shape[0]:
            cv2.circle(overlay,(x,y),7,(0,70,255),2)
            cv2.putText(overlay,label,(max(5,min(x-100,image.shape[1]-200)),max(30,y-15)),
                cv2.FONT_HERSHEY_SIMPLEX,.5,(0,70,255),1)
    cv2.putText(overlay,'CAD PROJECTION / REFERENCE IMAGE / NOT A MEASURED TCP',(15,25),
                cv2.FONT_HERSHEY_SIMPLEX,.55,(255,255,255),2)
    cv2.imwrite(str(a.output/'nominal_tcp_overlay.jpg'),overlay)
    board=np.asarray(sample['camera_optical_from_board'])
    base_flange=PiperLModel(flange_from_tcp=np.eye(4)).fk(sample['joints_rad'])
    base_board=base_flange@np.asarray(cal['flange_from_camera_optical'])@board
    center=point_in_frame(base_board,[.03,.021,0.])
    # Board +Z from this PnP convention points away from the camera.
    standoff=center-.1*base_board[:3,2]
    tcp_model=PiperLModel(flange_from_tcp=geometry['flange_from_tcp'])
    target=tcp_model.fk(sample['joints_rad'])
    target[:3,3]=standoff
    try:
        result=tcp_model.ik(target,np.asarray(sample['joints_rad']),attempts=8)
        proposal=dict(kinematic_endpoint_found=True,joints_rad=list(result.joints_rad),
            position_error_m=result.position_error_m,rotation_error_rad=result.rotation_error_rad,
            max_joint_change_deg=float(np.degrees(np.max(np.abs(np.asarray(result.joints_rad)-sample['joints_rad'])))),
            requires_complete_path_planning=True)
    except ValueError as exc:
        proposal=dict(kinematic_endpoint_found=False,reason=str(exc))
    report=dict(schema_version=1,status='NOMINAL_CAD_REFERENCE_ONLY',
        flange_from_tcp=geometry['flange_from_tcp'].tolist(),stock_reference_length_m=float(geometry['flange_from_tcp'][2,3]),
        closing_axis='+Y',approach_axis='+Z',opening_m=a.opening_mm*.001,
        projected_reference_points_px=uv.tolist(),projected_depth_m=z.tolist(),
        board_center_base_m=center.tolist(),standoff_target_base_m=standoff.tolist(),
        standoff_m=.1,source_image=str(a.sample/'color.png'),
        inverse_kinematics=proposal,trajectory_collision_checked=False,
        physical_tcp_verified=False,hardware_execution_permitted=False)
    (a.output/'proposal.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report,indent=2),flush=True)


if __name__=='__main__': main()
