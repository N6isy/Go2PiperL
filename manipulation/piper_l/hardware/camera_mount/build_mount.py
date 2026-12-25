"""Parametric solid prototype in millimetres; never edits robot calibration.

Requires manifold3d, trimesh, matplotlib in a dedicated CAD/offline environment.
Generated meshes are closed solids, not mechanically certified parts.
"""
from pathlib import Path
import argparse
import hashlib
import io
import json
import zipfile

import manifold3d as md
import numpy as np
import trimesh

HERE = Path(__file__).resolve().parent


def box(size, pos=(0,0,0)):
    return md.Manifold.cube(size, center=True).translate(pos)


def cylinder_x(radius, width, pos=(0,0,0)):
    return md.Manifold.cylinder(width, radius, circular_segments=64, center=True).rotate((0,90,0)).translate(pos)


def hole_y(radius, width, pos=(0,0,0)):
    return md.Manifold.cylinder(width, radius, circular_segments=48, center=True).rotate((90,0,0)).translate(pos)


def mesh(solid):
    raw = solid.to_mesh()
    return trimesh.Trimesh(vertices=np.asarray(raw.vert_properties)[:,:3], faces=np.asarray(raw.tri_verts), process=True)


def build(p):
    if p['units'] != 'mm' or p['arm_attachment_measured'] or p['camera_mount_measured']:
        raise ValueError('This generator is for explicitly UNMEASURED fit-check prototypes only')
    h, fw, fd, ft = (p[k] for k in ('pivot_height','foot_width','foot_depth','foot_thickness'))
    if not (70 <= h <= 130 and fw >= 56 and fd >= 40 and ft >= 6):
        raise ValueError('outside reviewed prototype parameter range')
    gap, cheek = p['fork_inner_width'], p['fork_cheek_thickness']
    shoe = box((fw, fd, ft), (0,-13,ft/2))
    for x in (-21,21):
        for y in (-23,-3):shoe -= box((4,14,ft+4), (x,y,ft/2))
    # Front and rear gusseted mast; roots overlap the shoe by a positive volume.
    mast = box((p['mast_width'],p['mast_depth'],h-37), (0,-13,(h-23)/2))
    gusset = (box((28,28,3),(0,-13,7))+box((28,8,3),(0,-13,35))).hull()
    fixed = shoe+mast+gusset
    for x in (-gap/2-cheek/2, gap/2+cheek/2):
        disc = (cylinder_x(9,cheek,(x,0,h))+cylinder_x(9,cheek,(x,0,h-20))).hull()
        support = box((cheek,27,34),(x,-13,h-16))
        ear = disc+support
        ear -= cylinder_x(p['axle_clearance_diameter']/2,cheek+4,(x,0,h))
        # One fixed index hole; the moving ear supplies discrete tilt holes.
        ear -= cylinder_x(p['lock_clearance_diameter']/2,cheek+4,(x,0,h-20))
        fixed += ear
    # Moving ear is 2 mm narrower than the fork. M4 pivot and a second M3
    # cross-bolt lock pitch; no reliance on friction alone after calibration.
    moving_width = gap-2
    moving = cylinder_x(26,moving_width)-cylinder_x(15,moving_width+4)
    moving += cylinder_x(8,moving_width)+box((moving_width,8,44))
    moving -= cylinder_x(p['axle_clearance_diameter']/2,26)
    for angle in p['pitch_detents_deg']:
        a = np.radians(angle)
        # After rotation by -angle this hole is at (y=0,z=-r).
        moving -= cylinder_x(p['lock_clearance_diameter']/2,26,
                             (0,p['lock_radius']*np.sin(a),-p['lock_radius']*np.cos(a)))
    plate = box((p['camera_plate_width'],p['camera_plate_thickness'],p['camera_plate_height']), (0,40,22))
    web = box((moving_width,42,9),(0,20,9))
    moving += plate+web
    # Two horizontal through-slots, not an asserted measured camera screw pitch.
    radius = p['camera_screw_clearance']/2
    half_travel = (p['camera_slot_total_length']-2*radius)/2
    for x in (-p['camera_slot_center_spacing_nominal']/2,p['camera_slot_center_spacing_nominal']/2):
        slot = (hole_y(radius,16,(x-half_travel,40,22))+hole_y(radius,16,(x+half_travel,40,22))).hull()
        moving -= slot
    # Keep vent access above screws and do not cover camera lens/front face.
    moving -= box((72,16,6),(0,40,32))
    # Sacrificial small drill/clearance coupon; first print, no hardware load.
    coupon = box((48,22,4),(0,0,2))
    for x,d in ((-15,3.2),(0,3.4),(15,4.4)):
        coupon -= md.Manifold.cylinder(8,d/2,circular_segments=48,center=True).translate((x,0,2))
    return {'01_strap_shoe_mast_PROTOTYPE':fixed, '02_pitch_camera_plate_PROTOTYPE':moving,
            '03_clearance_coupon':coupon}


def analyze_reference(stl_zip, blend_zip):
    report = {'source_units':'mm per user document','files':[],
              'blender_project':'archive inspected, not executed; no bpy available'}
    originals = []
    for filename in (stl_zip,blend_zip):
        path = Path(filename)
        with zipfile.ZipFile(path) as z:
            if any(Path(n).is_absolute() or '..' in Path(n).parts for n in z.namelist()):
                raise ValueError('unsafe archive path')
            for item in z.infolist():
                content = z.read(item)
                row = {'archive':path.name,'member':item.filename,'bytes':len(content),
                       'sha256':hashlib.sha256(content).hexdigest()}
                if item.filename.lower().endswith('.stl'):
                    m = trimesh.load(io.BytesIO(content),file_type='stl')
                    row.update(bounds_mm=m.bounds.tolist(), extents_mm=m.extents.tolist(),
                               watertight=bool(m.is_watertight))
                    originals.append((item.filename,m))
                report['files'].append(row)
    return report, originals


def render(parts, p, out, originals):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    fig = plt.figure(figsize=(15,8),facecolor='#f3f6fa')
    colors = ['#325ea8','#e7a343','#83a899']
    def draw(ax,m,color,alpha=1):
        poly=Poly3DCollection(m.triangles,facecolor=color,edgecolor='none',alpha=alpha)
        ax.add_collection3d(poly)
    fixed, moving, coupon = list(parts.values())
    assembly = moving.rotate((-p['preview_pitch_deg'],0,0)).translate((0,0,p['pivot_height']))
    camera=box((90,25,25),(0,55.5,22)).rotate((-p['preview_pitch_deg'],0,0)).translate((0,0,p['pivot_height']))
    for index,(azimuth,title) in enumerate(((-60,'Assembly | nominal 20 deg downward'),(0,'Side | pitch locks at 10 / 20 / 30 / 40 deg')),1):
        ax=fig.add_subplot(1,2,index,projection='3d')
        draw(ax,mesh(fixed),colors[0]);draw(ax,mesh(assembly),colors[1]);draw(ax,mesh(camera),'#343e4b',.75)
        ax.set_xlim(-65,65);ax.set_ylim(-55,70);ax.set_zlim(0,150)
        ax.set_box_aspect((130,125,150));ax.view_init(elev=22,azim=azimuth)
        ax.set_xlabel('X / mm');ax.set_ylabel('Y / mm');ax.set_zlabel('Z / mm')
        ax.set_title(title,fontsize=11)
    fig.suptitle('PiPER-L + D435i | FIT-CHECK CONCEPT, NOT RELEASED FOR HARDWARE',fontsize=15)
    fig.text(.5,.03,'Strap interface not measured. Camera box is an envelope, not optical calibration. No PiPER-L fit/FEA certification.',ha='center',fontsize=10)
    fig.savefig(out/'assembly_preview.png',dpi=150);plt.close(fig)
    if originals:
        fig=plt.figure(figsize=(12,5))
        for i,(name,m) in enumerate(originals,1):
            ax=fig.add_subplot(1,len(originals),i,projection='3d')
            c=m.copy();c.apply_translation(-c.bounds.mean(0));draw(ax,c,'#b7bec8')
            half=max(c.extents)/2*1.1
            for setter in (ax.set_xlim,ax.set_ylim,ax.set_zlim):setter(-half,half)
            ax.set_box_aspect((1,1,1));ax.set_title(name.replace('D1-550_',''),fontsize=9)
        fig.suptitle('Supplied D1 reference meshes | repositioned only for display, mm')
        fig.savefig(out/'d1_reference_preview.png',dpi=150);plt.close(fig)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--parameters',type=Path,default=HERE/'parameters.json')
    parser.add_argument('--output',type=Path,default=HERE/'generated')
    parser.add_argument('--stl-zip',type=Path)
    parser.add_argument('--blend-zip',type=Path)
    args=parser.parse_args()
    p=json.loads(args.parameters.read_text());parts=build(p)
    args.output.mkdir(parents=True,exist_ok=True)
    reference, originals = ({},[])
    if args.stl_zip and args.blend_zip:reference,originals=analyze_reference(args.stl_zip,args.blend_zip)
    summary={'status':p['design_status'],'units':'mm','parameters':p,'reference':reference,'parts':{}}
    fixed,moving,_=parts.values()
    summary['internal_part_overlap_mm3']={}
    for pitch in p['pitch_detents_deg']:
        overlap=(fixed ^ moving.rotate((-pitch,0,0)).translate((0,0,p['pivot_height']))).volume()
        summary['internal_part_overlap_mm3'][str(pitch)]=float(overlap)
        if overlap > .001:raise RuntimeError('prototype parts collide at pitch '+str(pitch))
    for name,solid in parts.items():
        m=mesh(solid)
        if not m.is_watertight or m.volume <= 0 or len(m.split()) != 1:
            raise RuntimeError('invalid/disconnected solid: '+name)
        m.export(args.output/(name+'.stl'))
        summary['parts'][name]={'watertight':True,'one_connected_solid':True,
                              'extents_mm':m.extents.tolist(),'volume_cm3':float(m.volume/1000),
                              'solid_PETG_mass_estimate_g':float(m.volume/1000*1.27)}
    render(parts,p,args.output,originals)
    (args.output/'design_report.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2)+'\n')
    # Bundle only our generated candidates/source, never the user's old archives.
    with zipfile.ZipFile(args.output/'PiPER_L_CAMERA_MOUNT_V01_PROTOTYPE.zip','w',zipfile.ZIP_DEFLATED) as bundle:
        for name in parts:
            path=args.output/(name+'.stl');bundle.write(path,'generated/'+path.name)
        for name in ('assembly_preview.png','design_report.json'):
            bundle.write(args.output/name,'generated/'+name)
        for name in ('build_mount.py','parameters.json','README_CN.md','requirements.txt'):
            bundle.write(HERE/name,name)
    print(json.dumps(summary['parts'],indent=2))


if __name__=='__main__':main()
