#!/usr/bin/env python3
"""Visual review of the registered CAD bracket, stock gripper and camera box."""
from pathlib import Path
import json,sys
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
import numpy as np
import trimesh

ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from piper_l_task.camera_collision import housing


def main():
    output=ROOT/'vendor/camera_mount_registered'
    mount=trimesh.load_mesh(output/'mount_registered.stl')
    hull=trimesh.load_mesh(output/'mount_collision_hull.stl')
    gripper=trimesh.load_mesh(ROOT/'vendor/assets/agx_gripper/meshes/gripper_base.stl');gripper.apply_translation([0,0,.0045])
    he=json.loads((ROOT/'config/hand_eye_20261024.json').read_text());body=housing(he['flange_from_camera_optical'])
    camera=trimesh.creation.box(body['dimensions_m']);camera.apply_transform(body['flange_from_box'])
    fig=plt.figure(figsize=(13,5))
    for index,(elev,azim) in enumerate([(25,40),(0,0),(0,90)],1):
        ax=fig.add_subplot(1,3,index,projection='3d')
        for mesh,color,alpha in [(gripper,'steelblue',.18),(mount,'dimgray',.8),(camera,'tomato',.3)]:
            ax.add_collection3d(Poly3DCollection(mesh.triangles*1000,facecolor=color,edgecolor='none',alpha=alpha))
        ax.add_collection3d(Poly3DCollection(hull.triangles*1000,facecolor='gray',edgecolor='gray',alpha=.03))
        ax.set(xlim=(-115,45),ylim=(-95,95),zlim=(-10,155),xlabel='flange X (mm)',ylabel='flange Y (mm)',zlabel='flange Z (mm)')
        ax.set_box_aspect([160,190,165]);ax.view_init(elev,azim)
    fig.suptitle('Registered bracket (gray), stock gripper base (blue), padded D435i housing (red)\nGeometric registration only; live cable is not modelled',fontsize=11)
    fig.tight_layout();fig.savefig(output/'registered_mount.png',dpi=150);plt.close(fig)
    print(output/'registered_mount.png')


if __name__=='__main__':main()
