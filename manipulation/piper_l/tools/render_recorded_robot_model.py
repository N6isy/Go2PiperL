#!/usr/bin/env python3
"""Render the pinned planning meshes at a recorded pose. No robot/camera I/O."""
import argparse
import json
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import Patch
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
import numpy as np
from scipy.spatial.transform import Rotation
import trimesh

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from piper_l_task.model import PiperLModel
from piper_l_task.tool_geometry import stock_gripper_geometry


def load_mesh(path, pose):
    mesh = trimesh.load_mesh(path, process=False)
    mesh.apply_transform(pose)
    return mesh


def render(sample, report, camera, output):
    font = Path('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')
    if font.is_file():
        font_manager.fontManager.addfont(str(font))
        plt.rcParams['font.family'] = [font_manager.FontProperties(fname=str(font)).get_name(), 'DejaVu Sans']
    plt.rcParams['axes.unicode_minus'] = False
    q = sample['joints_rad']
    model = PiperLModel(flange_from_tcp=np.eye(4))
    frames = [np.eye(4)]
    for origin, axis, angle in zip(model.origins, model.axes, q):
        turn = np.eye(4)
        turn[:3, :3] = Rotation.from_rotvec(axis * angle).as_matrix()
        frames.append(frames[-1] @ origin @ turn)
    flange = frames[-1]
    stock = stock_gripper_geometry(sample['gripper_width_m'])
    parts = []
    urdf = ET.parse(model.urdf).getroot()
    names = ['base_link'] + [f'link{i}' for i in range(1, 7)]
    for name, frame in zip(names, frames):
        link = urdf.find(f"link[@name='{name}']")
        coll = link.find('collision')
        # The pinned arm collision origins are all identity. Refuse a new
        # model that would require another transform instead of misdrawing it.
        origin = coll.find('origin')
        if origin is not None and any(float(x) != 0 for key in ('xyz', 'rpy')
                                      for x in origin.get(key, '0 0 0').split()):
            raise ValueError('nonidentity arm collision origin requires review')
        mesh_name = Path(coll.find('geometry/mesh').get('filename')).name
        parts.append((load_mesh(ROOT/'vendor/assets/piper_l/meshes'/mesh_name, frame),
                      '#a4afbc' if name in ('link2', 'link3') else '#3b4552', .98, name))
    parts.append((load_mesh(ROOT/'vendor/assets/piper_l/meshes/flange.stl', flange), '#7a8797', 1., '法兰'))
    grip_pose = flange.copy()
    offset = np.eye(4); offset[2, 3] = .0045
    parts.append((load_mesh(ROOT/'vendor/assets/agx_gripper/meshes/gripper_base.stl', flange@offset), '#526c89', .95, '夹爪主体'))
    for i, frame in enumerate(stock['flange_from_fingers'], 1):
        parts.append((load_mesh(ROOT/f'vendor/assets/agx_gripper/meshes/gripper_link{i}.stl', flange@frame), '#202934', .98, f'夹指{i}'))
    for mesh in camera['meshes']:
        parts.append((load_mesh(mesh['mesh_file'], flange), '#9b66b1', .24, '支架碰撞凸包'))
    registered = ROOT/'vendor/camera_mount_registered/mount_registered.stl'
    parts.append((load_mesh(registered, flange), '#6d4684', .95, '实际支架CAD'))
    for box in camera['boxes']:
        shape = trimesh.creation.box(box['dimensions_m'])
        shape.apply_transform(flange@np.asarray(box['flange_from_box']))
        parts.append((shape, '#159ab0', .65, '相机名义包络'))
        padding = box['padding_per_face_m']
        padded = trimesh.creation.box(np.asarray(box['dimensions_m']) + 2*padding)
        padded.apply_transform(flange@np.asarray(box['flange_from_box']))
        parts.append((padded, '#18bdd1', .12, '相机碰撞余量'))

    cube = report['object_geometry']
    n = np.asarray(report['table']['normal'])
    d = report['table']['offset_m']
    top = np.asarray(cube['surface_center_m'])
    # Show the very same measured box used by the full-grasp checker.
    from piper_l_task.cube_grasp import cube_from_report
    measured = cube_from_report(report)
    body = trimesh.creation.box(measured['dimensions_m'])
    body.apply_transform(measured['pose_base'])
    parts.append((body, '#efc63c', .95, '测量方块'))
    tcp = flange @ np.asarray(json.loads((ROOT/'config/tcp_nominal_stock.json').read_text())['flange_from_tcp'])
    c = flange @ np.asarray(json.loads((ROOT/'config/hand_eye_20261024.json').read_text())['flange_from_camera_optical'])

    def draw(ax, zoom, elev, azim):
        for mesh, color, alpha, label in parts:
            # Keep meshes exact; no invented cylinders or arm skeleton as a
            # substitute for the actual planning geometry.
            ax.add_collection3d(Poly3DCollection(mesh.triangles*1000,
                facecolor=color, edgecolor='none', alpha=alpha, rasterized=True))
        if zoom:
            p = flange[:3, 3]
            bounds = [(p[0]-.15, p[0]+.13), (p[1]-.14, p[1]+.14), (top[2]-.03, p[2]+.10)]
        else:
            bounds = [(-.16, .17), (-.10, .67), (-.035, .59)]
        xs = np.array([bounds[0][0], bounds[0][1]])
        ys = np.array([bounds[1][0], bounds[1][1]])
        xx, yy = np.meshgrid(xs, ys)
        zz = -(n[0]*xx+n[1]*yy+d)/n[2]
        ax.plot_surface(xx*1000, yy*1000, zz*1000, color='#e0cfb7', alpha=.23, shade=False)
        for pose, color, label in ((flange, '#2665c7', '法兰原点'), (tcp, '#db3b54', 'TCP / 指尖中心')):
            p = pose[:3, 3]*1000
            ax.scatter(*p, s=30, c=color, depthshade=False)
            if zoom:
                ax.text(*p, '  '+label, color=color, fontsize=9)
        if zoom:
            p = c[:3, 3]*1000
            ax.scatter(*p, s=18, c='#088892', depthshade=False)
            ax.quiver(*p, *c[:3, 2], length=55, color='#088892', arrow_length_ratio=.12)
            ax.plot(*np.asarray([flange[:3, 3], tcp[:3, 3]]).T*1000, '--', color='#db3b54', linewidth=1.3)
        for axis, bound in zip(('x', 'y', 'z'), bounds):
            getattr(ax, 'set_'+axis+'lim')(*(np.asarray(bound)*1000))
        ax.set_box_aspect([b-a for a, b in bounds])
        ax.set_proj_type('ortho')
        ax.view_init(elev, azim)
        ax.set(xlabel='基座 X / mm', ylabel='基座 Y / mm', zlabel='基座 Z / mm')
        ax.tick_params(labelsize=8)
        ax.grid(alpha=.2)

    fig = plt.figure(figsize=(16, 8), facecolor='#f5f7fb')
    ax = fig.add_subplot(121, projection='3d')
    draw(ax, False, 12, 10)
    ax.set_title('整臂：记录姿态的真实规划网格', pad=14)
    ax = fig.add_subplot(122, projection='3d')
    draw(ax, True, 8, 5)
    ax.set_title('腕部近看：法兰、相机、支架、夹爪与TCP', pad=14)
    fig.suptitle('PiPER-L 当前规划模型｜只读渲染，没有机械臂动作', fontsize=17, y=.98)
    fig.text(.5, .05, '记录角度 / °：'+', '.join(f'{v:.2f}' for v in np.degrees(q))+
             f'    夹爪开度：{sample["gripper_width_m"]*1000:.1f} mm', ha='center', fontsize=11)
    fig.text(.5, .018, '蓝点＝法兰原点  ·  红点＝名义TCP  ·  青色＝相机包络  ·  紫色＝支架/凸包  ·  黄色＝方块\n'
             'TCP长度142.5mm；画面按记录状态生成，未按尺量值修改。线缆未建模；外观对应不代表物理精度已验证。',
             ha='center', fontsize=9, color='#48556b')
    fig.subplots_adjust(left=.015, right=.985, bottom=.14, top=.90, wspace=.02)
    fig.savefig(output/'robot_model_current.png', dpi=160)
    plt.close(fig)
    fig = plt.figure(figsize=(16, 8), facecolor='#f5f7fb')
    for i, (elev, azim, title) in enumerate([(0, 0, '基座X方向侧视'), (0, 90, '基座Y方向正视')], 1):
        ax = fig.add_subplot(1, 2, i, projection='3d')
        draw(ax, True, elev, azim)
        ax.set_title(title)
    fig.suptitle('腕部正交双视图｜同一规划模型，方便对照尺量位置', fontsize=16)
    fig.subplots_adjust(left=.015, right=.985, bottom=.07, top=.9, wspace=.03)
    fig.savefig(output/'wrist_model_orthographic.png', dpi=160)
    plt.close(fig)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--observation', required=True, type=Path)
    p.add_argument('--camera-profile', required=True, type=Path)
    p.add_argument('--output', required=True, type=Path)
    a = p.parse_args()
    a.output.mkdir(exist_ok=False)
    sample = json.loads((a.observation/'sample.json').read_text())
    report = json.loads((a.observation/'analysis/report.json').read_text())
    if sample['joints_rad'] != report['actual_start_joints_rad']:
        raise ValueError('recorded model and observation mismatch')
    render(sample, report, json.loads(a.camera_profile.read_text()), a.output)
    print(a.output/'robot_model_current.png')
    print(a.output/'wrist_model_orthographic.png')


if __name__ == '__main__':
    main()
