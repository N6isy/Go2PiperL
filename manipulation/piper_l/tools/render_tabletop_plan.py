#!/usr/bin/env python3
"""Render a recorded real-image grasp proposal and plan, never control hardware."""
import argparse,json
from pathlib import Path
import sys
import cv2
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from scipy.spatial.transform import Rotation
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from piper_l_task.model import PiperLModel


def object_outline(geometry):
    quality=geometry['geometry_quality'];target=geometry['target_class']
    if target=='yellow_cube':
        outline=np.asarray(quality['top_corners_base_m']);closed=True
    elif target=='zucchini':
        outline=np.asarray(quality['middle_segment_base_m']);closed=False
    elif target=='bowl':
        center=np.asarray(quality['body_top_center_m']);normal=np.asarray(geometry['table']['normal'])
        axis=np.array([1.,0.,0.]);axis-=normal*(axis@normal);axis/=np.linalg.norm(axis)
        across=np.cross(normal,axis)
        outline=np.array([center+quality['radius_m']*(np.cos(t)*axis+np.sin(t)*across) for t in np.linspace(0,2*np.pi,65)])
        closed=True
    else:raise ValueError('unsupported render target: '+target)
    return outline,closed


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--observation',required=True,type=Path)
    p.add_argument('--plan-file',default='plan.json')
    a=p.parse_args();folder=a.observation/'analysis'
    geometry=json.loads((folder/'report.json').read_text());plan=json.loads((folder/a.plan_file).read_text())
    chosen=next(x for x in plan['attempts'] if x['success'])
    c=geometry['candidates'][chosen['candidate_index']]
    metadata=json.loads((a.observation/'metadata.json').read_text());k=metadata['intrinsics']
    image=cv2.imread(str(a.observation/'color.png'))
    cb=np.linalg.inv(np.array(geometry['base_from_camera_optical']))
    def pixel(point):
        v=cb@np.r_[point,1.]
        if v[2]<=.05:raise ValueError('proposal behind camera')
        return tuple(np.rint([k['fx']*v[0]/v[2]+k['cx'],k['fy']*v[1]/v[2]+k['cy']]).astype(int))
    points=[]
    for phase,key,color in [('PREGRASP','pregrasp',(255,180,0)),('CONTACT PROPOSAL','grasp',(0,80,255)),('LIFT','lift',(0,200,0))]:
        point=np.array(c[key])[:3,3];uv=pixel(point);points.append(point)
        cv2.circle(image,uv,7,color,2);cv2.putText(image,phase,(uv[0]+10,uv[1]),cv2.FONT_HERSHEY_SIMPLEX,.5,color,1,cv2.LINE_AA)
    outline,closed=object_outline(geometry)
    target=geometry['target_class']
    cv2.polylines(image,[np.array([pixel(p) for p in outline],np.int32)],closed,(255,0,255),2)
    cv2.putText(image,'PLAN ONLY - no physical TCP accuracy or grasp acceptance',(15,30),cv2.FONT_HERSHEY_SIMPLEX,.65,(0,0,255),2)
    cv2.imwrite(str(folder/'grasp_geometry.jpg'),image)
    tcp=np.array(json.loads((ROOT/'config/tcp_nominal_stock.json').read_text())['flange_from_tcp'])
    model=PiperLModel(flange_from_tcp=tcp)
    fig=plt.figure(figsize=(12,5));ax=fig.add_subplot(121,projection='3d');top=fig.add_subplot(122)
    for phase in chosen['result']['plans']:
        q=np.array(phase['positions_rad']);xyz=np.array([model.fk(v)[:3,3] for v in q])
        ax.plot(*xyz.T,label=phase['phase']);top.plot(xyz[:,0],xyz[:,1],label=phase['phase'])
    for q in [geometry['actual_start_joints_rad'],chosen['result']['plans'][0]['positions_rad'][-1]]:
        t=np.eye(4);skeleton=[np.zeros(3)]
        for origin,axis,angle in zip(model.origins,model.axes,q):
            turn=np.eye(4);turn[:3,:3]=Rotation.from_rotvec(axis*angle).as_matrix()
            t=t@origin@turn;skeleton.append(t[:3,3].copy())
        skeleton.append((t@tcp)[:3,3]);skeleton=np.array(skeleton)
        ax.plot(*skeleton.T,'o-',alpha=.5,color='gray')
    center=np.array(geometry['object_geometry']['surface_center_m'])
    ax.scatter(*center,color='gold',s=80,label=target+' reference');top.scatter(center[0],center[1],color='gold',s=80)
    ax.set(xlabel='base X (m)',ylabel='base Y (m)',zlabel='base Z (m)',title='Recorded-start TCP plan + arm skeleton')
    top.set(xlabel='base X (m)',ylabel='base Y (m)',title='Top view (no hardware execution)');top.axis('equal');top.grid(alpha=.25)
    ax.legend(fontsize=7);fig.tight_layout();fig.savefig(folder/'trajectory_overview.png',dpi=160);plt.close(fig)
    print(folder/'grasp_geometry.jpg');print(folder/'trajectory_overview.png')


if __name__=='__main__':main()
