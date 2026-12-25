#!/usr/bin/env python3
"""Export an immutable, camera/CAN-free explanation of recorded grasp height."""
import argparse
import base64
from datetime import datetime
import hashlib
import json
from pathlib import Path
import shutil
import sys
from zoneinfo import ZoneInfo
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from piper_l_task.model import PiperLModel


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--observation',required=True,type=Path)
    p.add_argument('--output',required=True,type=Path)
    p.add_argument('--measured-gap-mm',type=float,required=True)
    a=p.parse_args();out=a.output
    out.mkdir(exist_ok=False)
    s=json.loads((a.observation/'sample.json').read_text())
    r=json.loads((a.observation/'analysis/report.json').read_text())
    meta=json.loads((a.observation/'metadata.json').read_text())
    if s['joints_rad']!=r['actual_start_joints_rad']:raise ValueError('pose mismatch')
    F=np.array(s['base_from_flange']);X=np.array(json.loads((ROOT/'config/tcp_nominal_stock.json').read_text())['flange_from_tcp'])
    H=np.array(json.loads((ROOT/'config/hand_eye_20261024.json').read_text())['flange_from_camera_optical'])
    if not np.allclose(F,PiperLModel(flange_from_tcp=np.eye(4)).fk(s['joints_rad']),atol=1e-9):raise ValueError('FK mismatch')
    C=F@H;T=F@X;n=np.array(r['table']['normal']);d=r['table']['offset_m'];top=np.array(r['object_geometry']['surface_center_m'])
    delta=T[:3,3]-top;h=float(delta@n);lateral=float(np.linalg.norm(delta-h*n))
    pc=np.linalg.inv(C)@np.r_[top,1];tc=np.linalg.inv(H)@X[:,3]
    nc=C[:3,:3].T@n;dc=float(n@C[:3,3]+d)
    # Frame-invariance is a mathematical check, independent of physical accuracy.
    assert np.isclose(h,(tc[:3]-pc[:3])@nc,atol=1e-10)
    raw=np.mean(r['geometry_quality']['top_corners_base_m'],axis=0)
    dhdl=float(n@F[:3,2]);dhdz=float(-n@(C[:3,:3]@(pc[:3]/pc[2])))
    data=dict(timestamp=datetime.fromtimestamp(s['camera_stamp_s'],ZoneInfo('Asia/Shanghai')).isoformat(),
        observation=str(a.observation.resolve()),units='m_rad unless key says mm',
        actual_q_deg=np.degrees(s['joints_rad']).tolist(),intrinsics=meta['intrinsics'],depth_scale_m=meta['depth_scale_m'],
        base_from_flange=F.tolist(),flange_from_camera=H.tolist(),base_from_camera=C.tolist(),flange_from_tcp=X.tolist(),
        tcp_base_mm=(T[:3,3]*1000).tolist(),cube_top_base_mm=(top*1000).tolist(),difference_base_mm=(delta*1000).tolist(),
        cube_top_camera_mm=(pc[:3]*1000).tolist(),tcp_camera_mm=(tc[:3]*1000).tolist(),
        table_normal_base=n.tolist(),table_offset_mm=d*1000,table_normal_camera=nc.tolist(),table_offset_camera_mm=dc*1000,
        normal_gap_mm=h*1000,vertical_z_difference_mm=delta[2]*1000,lateral_error_in_table_plane_mm=lateral*1000,
        tcp_to_table_normal_mm=float(T[:3,3]@n+d)*1000,cube_height_constraint_mm=float(top@n+d)*1000,
        raw_top_rectangle_center_base_mm=(raw*1000).tolist(),top_constraint_adjustment_mm=float((top-raw)@n)*1000,
        operator_reported_gap_mm=a.measured_gap_mm,operator_reported_gap_verified=False,
        tcp_length_sensitivity_mm_per_mm=dhdl,target_camera_depth_sensitivity_mm_per_mm=dhdz,
        tcp_length_needed_to_match_report_mm=142.5+(a.measured_gap_mm-h*1000)/dhdl,
        target_depth_change_needed_to_match_report_mm=(a.measured_gap_mm-h*1000)/dhdz,
        gripper_gap_mm=s['gripper_width_m']*1000,
        source_sha256={str(f.resolve()):hashlib.sha256(f.read_bytes()).hexdigest() for f in (a.observation/'sample.json',a.observation/'analysis/report.json',a.observation/'metadata.json',ROOT/'config/tcp_nominal_stock.json',ROOT/'config/hand_eye_20261024.json')},
        hardware_control_sent=False,calibration_modified=False)
    (out/'height-values.json').write_text(json.dumps(data,ensure_ascii=False,indent=2)+'\n')
    font=Path('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')
    if font.exists():font_manager.fontManager.addfont(str(font));plt.rcParams['font.family']=[font_manager.FontProperties(fname=str(font)).get_name()]
    plt.rcParams['axes.unicode_minus']=False
    fig,axes=plt.subplots(1,2,figsize=(13,6),facecolor='#f5f7fb')
    height=h*1000;manual=a.measured_gap_mm
    for ax,gap,title in zip(axes,[height,manual],['模型计算：沿桌面法向的间隙','现场报告：仅作对照，未验证']):
        ax.axhline(0,color='#687382',lw=2);ax.fill_between([-.65,.65],0,50,color='#efc735',alpha=.8)
        # These are 1D normal-distance diagrams, not a perspective CAD view.
        tip=50+gap
        for x in [-.9,.9]:ax.plot([x,x],[tip,tip+65],color='#39495f',lw=8,solid_capstyle='butt')
        ax.scatter([0],[tip],color='#d7415a',s=45,zorder=4)
        ax.annotate('',xy=(1.4,tip),xytext=(1.4,50),arrowprops=dict(arrowstyle='<->',color='#d7415a',lw=1.8))
        ax.text(1.5,(50+tip)/2,f'{gap:.2f} mm',color='#b82c45',va='center',fontsize=12)
        ax.text(0,23,'方块\n50 mm约束',ha='center',va='center',fontsize=11)
        ax.text(0,tip+6,'TCP / 指尖中心',ha='center',fontsize=11,color='#b82c45')
        ax.set(xlim=(-2.1,3.1),ylim=(-8,220),ylabel='相对桌面的法向高度 / mm',title=title)
        ax.set_xticks([]);ax.grid(axis='y',alpha=.18)
    fig.suptitle('两组间隙的直接对照｜同一尺度；示意图不代表实机外形',fontsize=14)
    fig.tight_layout();fig.savefig(out/'height-comparison.png',dpi=150);plt.close(fig)
    shutil.copyfile(a.observation/'color.png',out/'recorded-camera.png')
    md=f'''# 当前高度计算展开（只读记录）

采集时间：{data['timestamp']}。不是实时画面。所有滑块/计算仅用于解释，不修改机器人。

## 结果

模型沿桌面法向的TCP到顶面间隙：**{height:.3f}mm**；现场报告：**{manual:.1f}mm**。直接基座Z差：{delta[2]*1000:.3f}mm；桌面内横向误差：{lateral*1000:.3f}mm。

## 实际计算顺序

1. 深度图的Z是相机光轴深度，不是指尖间隙。像素反投影：`p_C=[(u-cx)*Z/fx, (v-cy)*Z/fy, Z]`。深度单位：{meta['depth_scale_m']:.12f}m/原始单位。内参见JSON。
2. `T_BC=T_BF(q) @ T_FC`，`p_B=T_BC @ p_C`。关节顺序J1…J6，输入单位rad；F=link6，B=基座，C=颜色相机光学坐标系，+Z朝镜头前方。
3. 桌面RANSAC平面：`n·p+d=0`。`n={n.tolist()}`，`d={d:.9f}m`。平面点集95%残差={r['table']['p95_residual_m']*1000:.3f}mm，仅表示拟合一致性，不是物理绝对精度。
4. 方块顶面拟合后，被约束为距桌面50mm。这是预先输入的方块尺寸；本次矩形原始中心沿法向修正了{data['top_constraint_adjustment_mm']:.3f}mm。50mm不是独立的物体高度测量。
5. TCP：`T_BT=T_BF @ T_FTCP`，`T_FTCP`沿法兰+Z平移142.5mm；TCP定义为两根原厂夹指远端参考原点的中心。
6. `gap=(p_TCP_B-p_top_B)·n`，将两点差投影到桌面法向；不要把相机深度、工具长度、基座Z值直接混减。

## 数值（mm）

| 量 | X | Y | Z |
|---|---:|---:|---:|
| TCP，基座系 | {data['tcp_base_mm'][0]:.3f} | {data['tcp_base_mm'][1]:.3f} | {data['tcp_base_mm'][2]:.3f} |
| 顶面中心，基座系 | {top[0]*1000:.3f} | {top[1]*1000:.3f} | {top[2]*1000:.3f} |
| 两点差，基座系 | {delta[0]*1000:.3f} | {delta[1]*1000:.3f} | {delta[2]*1000:.3f} |
| TCP，相机系 | {tc[0]*1000:.3f} | {tc[1]*1000:.3f} | {tc[2]*1000:.3f} |
| 顶面中心，相机系 | {pc[0]*1000:.3f} | {pc[1]*1000:.3f} | {pc[2]*1000:.3f} |

`gap=({delta[0]*1000:.6f})×({n[0]:.9f}) + ({delta[1]*1000:.6f})×({n[1]:.9f}) + ({delta[2]*1000:.6f})×({n[2]:.9f}) = {height:.6f}mm`

## 敏感性（仅假设分析，不能据此修改标定）

- TCP长度增加1mm，间隙变化{dhdl:.5f}mm。只靠改长度匹配现场间隙，需要约{data['tcp_length_needed_to_match_report_mm']:.2f}mm工具长度，与142.5mm尺量不符。
- 顶面沿当前相机射线的Z深度增加1mm，间隙变化{dhdz:.5f}mm。只靠改这一深度匹配现场值，需要改变约{data['target_depth_change_needed_to_match_report_mm']:.2f}mm；这不是已测得的相机误差，不能直接应用。
- 基座FK、外参、深度、TCP参考、物体尺寸约束与现场测量都需要区分。代码计算自洽不表示其中每个物理输入都正确。

完整4×4矩阵、内参、角度与来源哈希见`height-values.json`。
'''
    (out/'高度计算说明.md').write_text(md,encoding='utf-8')
    # Standalone local report, intentionally has no network or hardware APIs.
    html=(ROOT/'web/height_explanation_template.html').read_text()
    html=html.replace('__DATA__',json.dumps(data,ensure_ascii=False).replace('</','<\\/'))
    for key,file,mime in [('__CAMERA__','recorded-camera.png','image/png'),('__CHART__','height-comparison.png','image/png')]:
        html=html.replace(key,'data:'+mime+';base64,'+base64.b64encode((out/file).read_bytes()).decode())
    (out/'高度诊断.html').write_text(html,encoding='utf-8')
    print(json.dumps(dict(output=str(out.resolve()),normal_gap_mm=height,hardware_control_sent=False),ensure_ascii=False))


if __name__=='__main__':main()
