"""MuJoCo Go2-down + PiPER-L scene. No ROS, SDK, DDS or network imports.

Reuses D1 simulator's public object-scene API and Go2 visual asset, NOT its arm
model, transforms or controller. Go2 is a fixed kinematic platform as before.
"""
from pathlib import Path
import copy
import json
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

ROOT=Path(__file__).parents[1]
OLD_SIM=ROOT.parent/'simulation/d1_mujoco_sim'
ARM_NAMES=tuple(f'joint{i}' for i in range(1,7))
FINGERS=('gripper_joint1','gripper_joint2')


def config():
    value=json.loads((ROOT/'config/mujoco_scene.json').read_text())
    if value.get('simulation_only') is not True:
        raise ValueError('only an explicit simulation configuration is accepted')
    return value


def arm_xml():
    root=ET.parse(ROOT/'vendor/piper_l_description.urdf').getroot()
    # Keep the URDF's massless root so MuJoCo retains base_link as a child.
    # MjSpec.attach moves that imported world under the Go2 mounting frame.
    assembly=ET.parse(ROOT/'vendor/piper_l_with_gripper_description.xacro').getroot()
    for element in assembly:
        if element.tag in ('link','joint'):
            root.append(copy.deepcopy(element))
    # 'gripper' is a massless virtual full-width joint in the ROS model. In
    # physics, actuate the TWO physical finger joints, not that dummy slider.
    root.remove(root.find("link[@name='gripper_link']"))
    root.remove(root.find("joint[@name='gripper']"))
    for j in root.findall('joint'):
        mimic=j.find('mimic')
        if mimic is not None:j.remove(mimic)
    assets={}
    for link in root.findall('link'):
        for kind in ('visual','collision'):
            for element in link.findall(kind):
                element.set('name',kind+'_'+link.get('name'))
                for mesh in element.findall('.//mesh'):
                    path=mesh.get('filename').split('/agx_arm_urdf/',1)[1]
                    path=path.replace('/meshes/dae/','/meshes/').replace('.dae','.stl')
                    source=ROOT/'vendor/assets'/path
                    key=path.replace('/','_')
                    assets[key]=source.read_bytes()
                    mesh.set('filename',key)
    compiler=ET.SubElement(ET.SubElement(root,'mujoco'),'compiler')
    compiler.set('fusestatic','false')
    compiler.set('discardvisual','false')
    compiler.set('balanceinertia','true')
    return ET.tostring(root,encoding='unicode'),assets


def build_physics_model(settings=None,show_collisions=False):
    import yaml
    from d1_mujoco_sim.scene import add_object_scene, default_objects_root
    settings=settings or config()
    xml,assets=arm_xml()
    arm=mujoco.MjSpec.from_string(xml,assets=assets)
    arm.compiler.discardvisual=False
    for geom in arm.geoms:
        visual=geom.name.startswith('visual_')
        geom.group=1 if visual else 3
        geom.contype=0 if visual else 1
        geom.conaffinity=0 if visual else 1
        geom.rgba=([.88,.19,.10,1.] if visual else [.1,.8,.9,.3 if show_collisions else 0.])
        if not visual:
            geom.condim=4
            geom.friction=[settings['finger_friction_provisional'] if 'gripper_link' in geom.name else .8,.02,.002]
            geom.solref=[.004,1.]
            geom.solimp=[.95,.99,.001,.5,2.]
    # The unconditional common arm exclusions and gripper exclusions from the
    # pinned upstream SRDF. Do not exclude the entire arm against Go2.
    pairs=[('base_link','link1'),('base_link','link2'),('base_link','link3'),
           ('link1','link2'),('link1','link3'),('link2','link3'),('link2','link4'),
           ('link3','link4'),('link3','link5'),('link3','link6'),('link4','link5'),
           ('link4','link6'),('link5','link6'),('link6','flange_link'),
           ('flange_link','gripper_base'),('gripper_base','link6'),
           ('gripper_base','link5'),('flange_link','link5'),
           ('gripper_base','gripper_link1'),('gripper_base','gripper_link2'),
           ('gripper_link1','gripper_link2'),('flange_link','gripper_link1'),('flange_link','gripper_link2')]
    for i,(a,b) in enumerate(pairs):
        arm.add_exclude(name='official_exclude_'+str(i),bodyname1=a,bodyname2=b)
    arm.body('link6').add_site(name='task_tcp',pos=[0,0,settings['tcp_flange_z_m']],
                              size=[.004,0,0],rgba=[.1,1.,.2,1.])
    camera=arm.body('link6').add_body(name='d435i_provisional',pos=settings['flange_from_camera_xyz_m'])
    camera.add_geom(name='camera_box_provisional',type=mujoco.mjtGeom.mjGEOM_BOX,
                    size=[.045,.0125,.0125],mass=.075,rgba=[.12,.14,.16,1.],group=1)
    camera.add_camera(name='wrist_preview',quat=[0,1,0,0],fovy=60.)
    camera.add_site(name='camera_optical_provisional',size=[.003,0,0],rgba=[.2,.5,1.,1.])
    arm.add_exclude(name='camera_flange_neighbours',bodyname1='d435i_provisional',bodyname2='gripper_base')
    for body in arm.bodies:
        body.gravcomp=1.
    for name in ARM_NAMES+FINGERS:
        j=arm.joint(name)
        finger=name in FINGERS
        kp=1000. if finger else settings['arm_kp']
        kv=8. if finger else settings['arm_kv']
        j.damping=[1. if finger else 2.,0,0]
        j.armature=.002 if finger else .025
        arm.add_actuator(name=name+'_servo',target=name,trntype=mujoco.mjtTrn.mjTRN_JOINT,
            gaintype=mujoco.mjtGain.mjGAIN_FIXED,gainprm=[kp]+[0.]*9,
            biastype=mujoco.mjtBias.mjBIAS_AFFINE,biasprm=[0.,-kp,-kv]+[0.]*7,
            ctrllimited=True,ctrlrange=list(j.range),forcelimited=True,
            forcerange=[-10.,10.] if finger else [-settings['arm_force_limit_nm'],settings['arm_force_limit_nm']])
    spec=mujoco.MjSpec()
    spec.modelname='Go2_down_PiPER_L_PROVISIONAL_MOUNT'
    spec.option.timestep=settings['timestep_s']
    spec.option.integrator=mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    spec.option.cone=mujoco.mjtCone.mjCONE_ELLIPTIC
    spec.option.impratio=10.
    spec.option.noslip_iterations=2
    spec.compiler.discardvisual=False
    go2=spec.worldbody.add_body(name='go2_down_fixed',pos=[0,0,settings['go2_base_z_m']])
    spec.add_mesh(name='go2_down_mesh',file=str(OLD_SIM/'src/d1_mujoco_sim/assets/go2/go2_lie_down.obj'))
    go2.add_geom(name='go2_visual',type=mujoco.mjtGeom.mjGEOM_MESH,meshname='go2_down_mesh',
                 contype=0,conaffinity=0,rgba=[.75,.79,.84,1.],group=1)
    go2.add_geom(name='go2_contact_box',type=mujoco.mjtGeom.mjGEOM_BOX,
                 pos=[-.044763,0,-.0387265],size=[.376721,.169127,.1275605],
                 rgba=[.2,.5,1.,.20 if show_collisions else 0.],group=3)
    go2.add_geom(name='provisional_mount_plate',type=mujoco.mjtGeom.mjGEOM_BOX,
                 pos=[.03,0,.097],size=[.07,.07,.008],rgba=[.2,.23,.28,1.])
    mount=go2.add_frame(name='piper_l_PROVISIONAL_mount',pos=settings['go2_from_arm_xyz_m'])
    spec.attach(arm,prefix='',suffix='',frame=mount)
    spec.add_exclude(name='mount_bolted_pair',bodyname1='go2_down_fixed',bodyname2='base_link')
    # Ground and objects use gravity/contact. Go2 has no free joint/leg dynamics.
    spec.worldbody.add_geom(name='floor',type=mujoco.mjtGeom.mjGEOM_PLANE,size=[2,2,.01],rgba=[.40,.43,.46,1.])
    spec.worldbody.add_light(name='key',pos=[1,-1,2],dir=[-1,1,-2],type=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL)
    spec.worldbody.add_light(name='fill',pos=[-1,1,1.5],dir=[1,-1,-1],diffuse=[.4,.4,.4])
    old=yaml.safe_load((OLD_SIM/'config/sim.yaml').read_text())['scene']
    scene=copy.deepcopy(old)
    for name,xy in settings['object_poses_xy_m'].items():
        scene['fixed_object_poses'][name].update(x_m=xy[0],y_m=xy[1])
    scene['trash_bin']['fixed_center_x_m'],scene['trash_bin']['fixed_center_y_m']=settings['basket_xy_m']
    add_object_scene(spec,default_objects_root(),scene,show_collisions=show_collisions)
    model=spec.compile()
    return model


def initialize(model,settings=None):
    settings=settings or config()
    data=mujoco.MjData(model)
    for name,q in zip(ARM_NAMES,settings['initial_arm_rad']):
        j=model.joint(name);data.qpos[j.qposadr[0]]=q
    for name,q in zip(FINGERS,(.04,-.04)):
        j=model.joint(name);data.qpos[j.qposadr[0]]=q
    for name in ARM_NAMES+FINGERS:
        data.ctrl[model.actuator(name+'_servo').id]=data.qpos[model.joint(name).qposadr[0]]
    mujoco.mj_forward(model,data)
    return data
