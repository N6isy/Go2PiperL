"""Compose official arm/gripper collision meshes for isolated MoveIt checks.

Synthetic TCP only. Does not assert Go2 mount/camera/payload collision coverage.
"""
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from .geometry import xyz_rpy,transform
from .model import PiperLModel

ROOT = Path(__file__).parents[1]
MOCK_JOINTS = np.radians([15., 60., -80., 20., 30., -15.]).tolist()


def append_go2_fixed_pairs(srdf, go2_fixed):
    """Only Go2-Go2 fixed pairs; never touch arm, camera, fingers or table."""
    if len(go2_fixed)>1:
        if (len(go2_fixed)!=28 or len(set(go2_fixed))!=28
            or any(not x.startswith('go2_') for x in go2_fixed)):
            raise ValueError('segmented model must contain exactly 28 unique Go2 components')
        for i,link1 in enumerate(go2_fixed):
            for link2 in go2_fixed[i+1:]:
                ET.SubElement(srdf,'disable_collisions',link1=link1,link2=link2,
                              reason='Go2FixedFixedOnly')
    return len(go2_fixed)*(len(go2_fixed)-1)//2


def descriptions(flange_from_tcp=None,camera_profile=None):
    import xacro
    robot = ET.parse(ROOT/"vendor/piper_l_description.urdf").getroot()
    assembly = ET.parse(ROOT/"vendor/piper_l_with_gripper_description.xacro").getroot()
    for element in assembly:
        if element.tag in ("link", "joint"):
            robot.append(element)
    for visual in list(robot.findall(".//visual")):
        # Use collision meshes also for display; no .dae asset dependency.
        for mesh in visual.findall(".//mesh"):
            mesh.set("filename", mesh.get("filename").replace("/meshes/dae/", "/meshes/").replace(".dae", ".stl"))
    for mesh in robot.findall(".//mesh"):
        relative = mesh.get("filename").split("/agx_arm_urdf/", 1)[1]
        asset = ROOT/"vendor/assets"/relative
        if not asset.is_file():
            raise RuntimeError("missing collision mesh; run bash fetch_model_assets.sh")
        mesh.set("filename", "file://"+str(asset))
    ET.SubElement(robot, "link", name="tcp_link")
    tcp = ET.SubElement(robot, "joint", name="synthetic_offline_tcp", type="fixed")
    ET.SubElement(tcp, "parent", link="link6")
    ET.SubElement(tcp, "child", link="tcp_link")
    if flange_from_tcp is None:
        ET.SubElement(tcp, "origin", xyz="0 0 0.20", rpy="0 0 0")
    else:
        from scipy.spatial.transform import Rotation
        actual=transform(flange_from_tcp)
        ET.SubElement(tcp,"origin",xyz=' '.join(map(str,actual[:3,3])),
            rpy=' '.join(map(str,Rotation.from_matrix(actual[:3,:3]).as_euler('xyz'))))
    semantic = xacro.process_file(str(ROOT/"vendor/agx_arm.srdf.xacro"), mappings={
        "arm_type": "piper_l", "effector_type": "agx_gripper", "revo2_type": "left"}).toxml()
    # Name alignment: the upstream generic SRDF is named agx_arm.
    srdf = ET.fromstring(semantic)
    srdf.set("name", robot.get("name"))
    if camera_profile is not None:
        from scipy.spatial.transform import Rotation
        for box in camera_profile['boxes']:
            if box['parent_frame']!='link6':raise ValueError('wrist camera collision must be in flange frame')
            t=transform(box['flange_from_box']);size=np.asarray(box['dimensions_m'])
            if size.shape!=(3,) or not np.isfinite(size).all() or np.any(size<=0) or np.any(size>.3):
                raise ValueError('bounded camera collision box required')
            name=box['name'];link=ET.SubElement(robot,'link',name=name)
            for kind in ('visual','collision'):
                geometry=ET.SubElement(ET.SubElement(link,kind),'geometry')
                ET.SubElement(geometry,'box',size=' '.join(map(str,size)))
            joint=ET.SubElement(robot,'joint',name=name+'_fixed',type='fixed')
            ET.SubElement(joint,'parent',link='link6');ET.SubElement(joint,'child',link=name)
            ET.SubElement(joint,'origin',xyz=' '.join(map(str,t[:3,3])),
                rpy=' '.join(map(str,Rotation.from_matrix(t[:3,:3]).as_euler('xyz'))))
            ET.SubElement(srdf,'disable_collisions',link1='link6',link2=name,reason='Adjacent')
        for mesh in camera_profile.get('meshes',[]):
            if mesh['parent_frame']!='link6':raise ValueError('registered camera mount must use flange frame')
            filename=Path(mesh['mesh_file'])
            if not filename.is_absolute():filename=ROOT/filename
            filename=filename.resolve()
            if not filename.is_file() or filename.suffix.lower()!='.stl':raise ValueError('registered mount STL required')
            name=mesh['name'];link=ET.SubElement(robot,'link',name=name)
            for kind in ('visual','collision'):
                geometry=ET.SubElement(ET.SubElement(link,kind),'geometry')
                ET.SubElement(geometry,'mesh',filename='file://'+str(filename))
            joint=ET.SubElement(robot,'joint',name=name+'_fixed',type='fixed')
            ET.SubElement(joint,'parent',link='link6');ET.SubElement(joint,'child',link=name)
            ET.SubElement(joint,'origin',xyz='0 0 0',rpy='0 0 0')
            for adjacent in mesh.get('fixed_mount_contacts',[]):
                if adjacent not in ('link6','flange_link','gripper_base','wrist_d435i_housing'):
                    raise ValueError('cannot suppress moving arm/finger collision for mount')
                ET.SubElement(srdf,'disable_collisions',link1=adjacent,link2=name,reason='FixedMountContact')
        for box in camera_profile.get('base_obstacles',[]):
            if box['parent_frame']!='base_link' or box.get('fixed_contacts')!=['base_link']:
                raise ValueError('base obstacles may exempt only the bolted base contact')
            size=np.asarray(box['dimensions_m'],float);t=transform(box['base_from_box'])
            if size.shape!=(3,)or not np.isfinite(size).all()or np.any(size<=0)or np.any(size>2):raise ValueError('bounded base obstacle required')
            name=box['name']
            if not name.startswith('go2_'):raise ValueError('explicit Go2 obstacle name required')
            link=ET.SubElement(robot,'link',name=name)
            for kind in ('visual','collision'):
                geometry=ET.SubElement(ET.SubElement(link,kind),'geometry')
                ET.SubElement(geometry,'box',size=' '.join(map(str,size)))
            joint=ET.SubElement(robot,'joint',name=name+'_fixed',type='fixed')
            ET.SubElement(joint,'parent',link='base_link');ET.SubElement(joint,'child',link=name)
            ET.SubElement(joint,'origin',xyz=' '.join(map(str,t[:3,3])),rpy=' '.join(map(str,Rotation.from_matrix(t[:3,:3]).as_euler('xyz'))))
            ET.SubElement(srdf,'disable_collisions',link1='base_link',link2=name,reason='BoltedMountContact')
    append_go2_fixed_pairs(srdf,[x['name'] for x in (camera_profile or {}).get('base_obstacles', [])])
    return ET.tostring(robot, encoding="unicode"), ET.tostring(srdf, encoding="unicode")


def sample_request():
    model = PiperLModel(flange_from_tcp=xyz_rpy([0, 0, .20], [0, 0, 0]))
    target = np.array(MOCK_JOINTS)
    target[0] += np.radians(5.)
    return {"synthetic": True, "frame": "base_link", "tcp_link": "tcp_link",
            "target_matrix": model.fk(target).tolist()}


def pickup_request(obj, index=0, release_pose=None):
    from .strategies import candidates
    candidate = candidates(obj, obj.class_name)[index]
    request = {"synthetic": True, "frame": "base_link", "tcp_link": "tcp_link",
            "return_to_start": True,
            "waypoints": [{"phase": label, "target_matrix": pose.tolist(), "cartesian": straight}
                          for label, pose, straight in (("pregrasp", candidate.pregrasp, False),
                              ("descend", candidate.grasp, True), ("lift", candidate.lift, True))]}
    if release_pose is not None:
        from .geometry import transform
        request["waypoints"].append({"phase": "release_approach", "cartesian": False,
                                      "target_matrix": transform(release_pose).tolist()})
    return request
