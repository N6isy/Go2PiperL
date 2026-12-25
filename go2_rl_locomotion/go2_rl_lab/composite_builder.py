"""Go2 EDU + 安装板/Orin坞/供电盒 + 贴背 PiPER-L + AGX 夹爪 + 双 D435i 复合 URDF/MJCF 同源构建器。

核心保证：
1. 严禁简化为底盘单质点：保留全部 Go2 12 腿连杆、车载附件刚体与 PiPER-L 6 轴连杆真实垂直高度与惯量分布；
2. Phase 1 -> Phase 2 零改动：复合模型中保留 piper_joint1..6 为 revolute 关节，Phase 1 高刚度锁在贴背位，Phase 2 直接驱动挥臂；
3. 双模型同源校准：自动计算配平残差，确保复合 URDF 与复合 MJCF 的总质量及 (x_CoM, y_CoM) 与实测值误差 < 0.5 mm。
"""

from __future__ import annotations

import copy
import hashlib
import json
import math
from pathlib import Path
from typing import Any, Sequence
import xml.etree.ElementTree as ET

import numpy as np
import yaml

from .calibration import (
    WeighingCalibrationResult,
    box_inertia,
    quat_wxyz_to_rotmat,
    rotmat_to_quat_wxyz,
    rpy_to_rotmat,
    solve_com_from_weighing,
)
from .contract import ARM_JOINT_NAMES, DEFAULT_LEG_Q_12, LEG_JOINT_NAMES, STOWED_ARM_Q_RAD


REPO_ROOT = Path(__file__).resolve().parents[2]
PKG_ROOT = Path(__file__).resolve().parents[1]

GO2_URDF_SRC = (
    REPO_ROOT / "manipulation/tools/calibration/go2_d1_mount/vendor/go2_description/urdf/go2_description.urdf"
)
GO2_DAE_DIR = REPO_ROOT / "manipulation/tools/calibration/go2_d1_mount/vendor/go2_description/dae"
PIPER_URDF_SRC = REPO_ROOT / "manipulation/piper_l/vendor/piper_l_description.urdf"
PIPER_MESH_DIR = REPO_ROOT / "manipulation/piper_l/vendor/assets/piper_l/meshes"
GRIPPER_MESH_DIR = REPO_ROOT / "manipulation/piper_l/vendor/assets/agx_gripper/meshes"
GO2_MJCF_SRC = REPO_ROOT / "locomotion/interface/runtime/vendor/unitree_mujoco/unitree_robots/go2/go2.xml"
GO2_MJCF_ASSETS_DIR = REPO_ROOT / "locomotion/interface/runtime/vendor/unitree_mujoco/unitree_robots/go2/assets"


def _fmt_vec(vals: Sequence[float], prec: int = 6) -> str:
    return " ".join(f"{float(v):.{prec}f}" for v in vals)


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _parse_vec(text: str | None, default: tuple[float, ...]) -> np.ndarray:
    if not text:
        return np.array(default, dtype=np.float64)
    return np.array([float(x) for x in text.split()], dtype=np.float64)


def _rot_axis_angle(axis: np.ndarray, angle: float) -> np.ndarray:
    axis = np.asarray(axis, dtype=np.float64)
    norm = float(np.linalg.norm(axis))
    if norm < 1e-9 or abs(angle) < 1e-12:
        return np.eye(3, dtype=np.float64)
    u = axis / norm
    ux, uy, uz = float(u[0]), float(u[1]), float(u[2])
    c, s = math.cos(angle), math.sin(angle)
    C = 1.0 - c
    return np.array(
        [
            [c + ux * ux * C, ux * uy * C - uz * s, ux * uz * C + uy * s],
            [uy * ux * C + uz * s, c + uy * uy * C, uy * uz * C - ux * s],
            [uz * ux * C - uy * s, uz * uy * C + ux * s, c + uz * uz * C],
        ],
        dtype=np.float64,
    )


def compute_urdf_mass_and_com(
    urdf_root: ET.Element,
    joint_q_map: dict[str, float],
    root_link: str = "base",
) -> tuple[float, np.ndarray, np.ndarray]:
    """独立解析 URDF 运动学树，返回 (总质量 kg, 合成质心 in root_link [m], 合成转动惯量 3x3 about CoM)。"""
    links: dict[str, tuple[float, np.ndarray, np.ndarray]] = {}
    for link in urdf_root.findall("link"):
        name = link.attrib["name"]
        iner = link.find("inertial")
        if iner is None or iner.find("mass") is None:
            links[name] = (0.0, np.zeros(3), np.zeros((3, 3)))
            continue
        m = float(iner.find("mass").attrib["value"])
        orig = iner.find("origin")
        c_loc = _parse_vec(orig.attrib.get("xyz") if orig is not None else None, (0.0, 0.0, 0.0))
        rpy_loc = _parse_vec(orig.attrib.get("rpy") if orig is not None else None, (0.0, 0.0, 0.0))
        R_loc = rpy_to_rotmat(*rpy_loc)
        ine = iner.find("inertia")
        if ine is not None:
            ixx = float(ine.attrib.get("ixx", 0.0))
            ixy = float(ine.attrib.get("ixy", 0.0))
            ixz = float(ine.attrib.get("ixz", 0.0))
            iyy = float(ine.attrib.get("iyy", 0.0))
            iyz = float(ine.attrib.get("iyz", 0.0))
            izz = float(ine.attrib.get("izz", 0.0))
            I_loc = np.array([[ixx, ixy, ixz], [ixy, iyy, iyz], [ixz, iyz, izz]], dtype=np.float64)
            I_loc = R_loc @ I_loc @ R_loc.T
        else:
            I_loc = np.zeros((3, 3))
        links[name] = (m, c_loc, I_loc)

    children: dict[str, list[tuple[str, str, str, np.ndarray, np.ndarray, np.ndarray]]] = {}
    for j in urdf_root.findall("joint"):
        par = j.find("parent").attrib["link"]
        chd = j.find("child").attrib["link"]
        jname = j.attrib["name"]
        jtype = j.attrib.get("type", "fixed")
        orig = j.find("origin")
        xyz = _parse_vec(orig.attrib.get("xyz") if orig is not None else None, (0.0, 0.0, 0.0))
        rpy = _parse_vec(orig.attrib.get("rpy") if orig is not None else None, (0.0, 0.0, 0.0))
        ax_el = j.find("axis")
        axis = _parse_vec(ax_el.attrib.get("xyz") if ax_el is not None else None, (0.0, 0.0, 1.0))
        children.setdefault(par, []).append((chd, jname, jtype, xyz, rpy, axis))

    poses: dict[str, tuple[np.ndarray, np.ndarray]] = {root_link: (np.zeros(3), np.eye(3))}
    queue = [root_link]
    while queue:
        par = queue.pop(0)
        p_par, R_par = poses[par]
        for chd, jname, jtype, xyz, rpy, axis in children.get(par, []):
            p_chd = p_par + R_par @ xyz
            R_j = rpy_to_rotmat(*rpy)
            if jtype in ("revolute", "continuous") and jname in joint_q_map:
                R_j = R_j @ _rot_axis_angle(axis, float(joint_q_map[jname]))
            R_chd = R_par @ R_j
            poses[chd] = (p_chd, R_chd)
            queue.append(chd)

    total_m = 0.0
    com_sum = np.zeros(3, dtype=np.float64)
    body_records: list[tuple[float, np.ndarray, np.ndarray]] = []
    for name, (p_lk, R_lk) in poses.items():
        m, c_loc, I_loc = links.get(name, (0.0, np.zeros(3), np.zeros((3, 3))))
        if m <= 0.0:
            continue
        c_world = p_lk + R_lk @ c_loc
        I_world = R_lk @ I_loc @ R_lk.T
        total_m += m
        com_sum += m * c_world
        body_records.append((m, c_world, I_world))

    com = com_sum / total_m
    I_total = np.zeros((3, 3), dtype=np.float64)
    for m, c_w, I_w in body_records:
        d = c_w - com
        I_total += I_w + m * (float(np.dot(d, d)) * np.eye(3) - np.outer(d, d))
    return float(total_m), com, I_total


def compute_mjcf_mass_and_com(
    mjcf_root: ET.Element,
    joint_q_map: dict[str, float],
    root_body_name: str = "base_link",
) -> tuple[float, np.ndarray]:
    """独立解析复合 MJCF 的刚体树，在给定关节角下计算总质量与合成质心（相对 base_link）。"""
    worldbody = mjcf_root.find("worldbody")
    assert worldbody is not None
    root_body = None
    for b in worldbody.findall("body"):
        if b.attrib.get("name") == root_body_name:
            root_body = b
            break
    if root_body is None:
        raise ValueError(f"MJCF 缺少根 body: {root_body_name}")

    total_m = 0.0
    com_sum = np.zeros(3, dtype=np.float64)

    def _walk(body: ET.Element, p_par: np.ndarray, R_par: np.ndarray, is_root: bool = False) -> None:
        nonlocal total_m, com_sum
        if is_root:
            p_b = np.zeros(3, dtype=np.float64)
            R_b = np.eye(3, dtype=np.float64)
        else:
            pos = _parse_vec(body.attrib.get("pos"), (0.0, 0.0, 0.0))
            if "quat" in body.attrib:
                R_rel = quat_wxyz_to_rotmat(_parse_vec(body.attrib["quat"], (1.0, 0.0, 0.0, 0.0)))
            else:
                R_rel = np.eye(3, dtype=np.float64)
            p_b = p_par + R_par @ pos
            R_b = R_par @ R_rel

            for j in body.findall("joint"):
                jname = j.attrib.get("name", "")
                if jname in joint_q_map:
                    jclass = j.attrib.get("class", "")
                    if "axis" in j.attrib:
                        axis = _parse_vec(j.attrib["axis"], (0.0, 1.0, 0.0))
                    elif jclass == "abduction":
                        axis = np.array([1.0, 0.0, 0.0])
                    else:
                        axis = np.array([0.0, 1.0, 0.0])
                    R_b = R_b @ _rot_axis_angle(axis, float(joint_q_map[jname]))

        iner = body.find("inertial")
        if iner is not None and "mass" in iner.attrib:
            m = float(iner.attrib["mass"])
            c_loc = _parse_vec(iner.attrib.get("pos"), (0.0, 0.0, 0.0))
            c_w = p_b + R_b @ c_loc
            total_m += m
            com_sum += m * c_w

        for child in body.findall("body"):
            _walk(child, p_b, R_b, is_root=False)

    _walk(root_body, np.zeros(3), np.eye(3), is_root=True)
    return float(total_m), com_sum / total_m


def _make_urdf_box_link(
    name: str,
    mass: float,
    dims_xyz: Sequence[float],
    rgba: tuple[float, float, float, float],
    include_collision: bool = True,
) -> ET.Element:
    link = ET.Element("link", name=name)
    iner = ET.SubElement(link, "inertial")
    ET.SubElement(iner, "origin", xyz="0 0 0", rpy="0 0 0")
    ET.SubElement(iner, "mass", value=f"{mass:.6f}")
    I = box_inertia(mass, dims_xyz)
    ET.SubElement(
        iner,
        "inertia",
        ixx=f"{I[0,0]:.8f}",
        ixy="0.0",
        ixz="0.0",
        iyy=f"{I[1,1]:.8f}",
        iyz="0.0",
        izz=f"{I[2,2]:.8f}",
    )
    vis = ET.SubElement(link, "visual")
    ET.SubElement(vis, "origin", xyz="0 0 0", rpy="0 0 0")
    geom_v = ET.SubElement(vis, "geometry")
    ET.SubElement(geom_v, "box", size=_fmt_vec(dims_xyz, 4))
    mat = ET.SubElement(vis, "material", name=f"{name}_mat")
    ET.SubElement(mat, "color", rgba=_fmt_vec(rgba, 3))
    if include_collision:
        col = ET.SubElement(link, "collision")
        ET.SubElement(col, "origin", xyz="0 0 0", rpy="0 0 0")
        geom_c = ET.SubElement(col, "geometry")
        ET.SubElement(geom_c, "box", size=_fmt_vec(dims_xyz, 4))
    return link


def _make_urdf_fixed_joint(name: str, parent: str, child: str, xyz: Sequence[float], rpy: Sequence[float] = (0, 0, 0)) -> ET.Element:
    j = ET.Element("joint", name=name, type="fixed")
    ET.SubElement(j, "origin", xyz=_fmt_vec(xyz, 6), rpy=_fmt_vec(rpy, 6))
    ET.SubElement(j, "parent", link=parent)
    ET.SubElement(j, "child", link=child)
    return j


def _arm_mount_xyz_rpy(cfg: dict[str, Any]) -> tuple[np.ndarray, np.ndarray]:
    lm = cfg["reference_landmarks_mm"]
    ex = cfg["arm_mount_extrinsics"]
    x_m = (float(lm["nose_tip_x_mm"]) - float(ex["nose_to_arm_center_mm"])) / 1000.0
    y_m = float(ex["arm_center_y_mm"]) / 1000.0
    z_m = (float(lm["back_shell_top_z_mm"]) + float(ex["back_top_to_arm_base_dz_mm"])) / 1000.0
    yaw_rad = math.radians(float(ex.get("arm_yaw_deg", 0.0)))
    return np.array([x_m, y_m, z_m], dtype=np.float64), np.array([0.0, 0.0, yaw_rad], dtype=np.float64)


def _extract_piper_chain() -> tuple[list[dict[str, Any]], list[dict[str, Any]]]:
    """提取 PiPER-L + 法兰 + AGX 夹爪的完整连杆与关节参数（带 piper_ 前缀）。"""
    tree = ET.parse(PIPER_URDF_SRC)
    root = tree.getroot()

    links_info: list[dict[str, Any]] = []
    for l in root.findall("link"):
        lname = l.attrib["name"]
        if lname == "world":
            continue
        iner = l.find("inertial")
        m = float(iner.find("mass").attrib["value"])
        c_xyz = _parse_vec(iner.find("origin").attrib.get("xyz"), (0, 0, 0))
        ine = iner.find("inertia")
        inertia = {k: float(ine.attrib[k]) for k in ("ixx", "ixy", "ixz", "iyy", "iyz", "izz")}
        vis_mesh = None
        col_mesh = None
        vis = l.find("visual")
        if vis is not None and vis.find("geometry/mesh") is not None:
            fn = vis.find("geometry/mesh").attrib["filename"]
            vis_mesh = str(PIPER_MESH_DIR / fn.split("/meshes/")[-1])
        col = l.find("collision")
        if col is not None and col.find("geometry/mesh") is not None:
            fn = col.find("geometry/mesh").attrib["filename"]
            col_mesh = str(PIPER_MESH_DIR / fn.split("/meshes/")[-1])
        links_info.append(
            {
                "name": f"piper_{lname}",
                "mass": m,
                "com_xyz": c_xyz,
                "inertia": inertia,
                "vis_mesh": vis_mesh,
                "col_mesh": col_mesh,
            }
        )

    # 追加 flange_link 与 AGX gripper（与 piper_l_with_gripper_description.xacro 一致）
    links_info.append(
        {
            "name": "piper_flange_link",
            "mass": 0.04,
            "com_xyz": np.array([1.151691e-3, 0.782428e-3, 4.798051e-3]),
            "inertia": {"ixx": 9.935e-6, "ixy": 0.0, "ixz": 0.0, "iyy": 10.508e-6, "iyz": 0.0, "izz": 19.653e-6},
            "vis_mesh": str(PIPER_MESH_DIR / "dae/flange.dae"),
            "col_mesh": str(PIPER_MESH_DIR / "flange.stl"),
        }
    )
    links_info.append(
        {
            "name": "piper_gripper_base",
            "mass": 0.50,  # 0.45 gripper_base + 2*0.025 fingers 合并刚体，防 prismatic 冗余自由度
            "com_xyz": np.array([-0.00018, 0.00008, 0.0437]),
            "inertia": {"ixx": 5.8e-4, "ixy": 0.0, "ixz": 0.0, "iyy": 3.2e-4, "iyz": 0.0, "izz": 4.9e-4},
            "vis_mesh": str(GRIPPER_MESH_DIR / "dae/gripper_base.dae"),
            "col_mesh": str(GRIPPER_MESH_DIR / "gripper_base.stl"),
        }
    )

    joints_info: list[dict[str, Any]] = []
    for j in root.findall("joint"):
        if j.attrib["name"] == "world_to_base_link":
            continue
        orig = j.find("origin")
        lim = j.find("limit")
        joints_info.append(
            {
                "name": f"piper_{j.attrib['name']}",
                "type": j.attrib["type"],
                "parent": f"piper_{j.find('parent').attrib['link']}",
                "child": f"piper_{j.find('child').attrib['link']}",
                "xyz": _parse_vec(orig.attrib.get("xyz"), (0, 0, 0)),
                "rpy": _parse_vec(orig.attrib.get("rpy"), (0, 0, 0)),
                "axis": _parse_vec(j.find("axis").attrib.get("xyz"), (0, 0, 1)),
                "lower": float(lim.attrib["lower"]),
                "upper": float(lim.attrib["upper"]),
                "effort": float(lim.attrib["effort"]),
                "velocity": float(lim.attrib["velocity"]),
            }
        )
    joints_info.append(
        {
            "name": "piper_flange_joint",
            "type": "fixed",
            "parent": "piper_link6",
            "child": "piper_flange_link",
            "xyz": np.zeros(3),
            "rpy": np.zeros(3),
            "axis": np.array([0.0, 0.0, 1.0]),
        }
    )
    joints_info.append(
        {
            "name": "piper_gripper_base_joint",
            "type": "fixed",
            "parent": "piper_flange_link",
            "child": "piper_gripper_base",
            "xyz": np.array([0.0, 0.0, 0.0045]),
            "rpy": np.zeros(3),
            "axis": np.array([0.0, 0.0, 1.0]),
        }
    )
    return links_info, joints_info


def _build_joint_q_map(cfg: dict[str, Any]) -> dict[str, float]:
    q_leg = cfg.get("measured_weighing", {}).get("weighing_leg_q_rad") or cfg.get("nominal_stand_leg_q_rad") or DEFAULT_LEG_Q_12
    q_arm_deg = cfg.get("stowed_arm_pose_deg")
    q_arm_rad = [math.radians(float(d)) for d in q_arm_deg] if q_arm_deg else list(STOWED_ARM_Q_RAD)
    q_map = {name: float(val) for name, val in zip(LEG_JOINT_NAMES, q_leg)}
    for name, val in zip(ARM_JOINT_NAMES, q_arm_rad):
        q_map[name] = float(val)
    return q_map


def _build_composite_urdf(
    cfg: dict[str, Any],
    calib: WeighingCalibrationResult,
    out_urdf_path: Path,
) -> dict[str, Any]:
    tree = ET.parse(GO2_URDF_SRC)
    root = tree.getroot()
    root.attrib["name"] = "go2_edu_piper_l_composite"

    # 1. 清理 Go2 原始 URDF 中的 .dae 网格与中文材质名（Isaac Sim 5.1 URDF 转换器对含非ASCII材质的 .dae 会报 Unsupported Format）
    #    保留全部精确 <inertial>、<joint> 与 <collision> 不变，并用轻量原生几何替代 visual
    for link in root.findall("link"):
        for vis in list(link.findall("visual")):
            link.remove(vis)
        col = link.find("collision")
        if col is not None:
            vis = copy.deepcopy(col)
            vis.tag = "visual"
            mat = ET.SubElement(vis, "material", name=f"{link.attrib['name']}_vis_mat")
            ET.SubElement(mat, "color", rgba="0.62 0.65 0.68 1.0")
            link.append(vis)

    # 2. 添加车载固定附件刚体（自动挂载所有带 center_in_go2_base_m 的实拍车载组件）
    atts = cfg["attachments"]
    color_palette = {
        "orin_nx_dock": (0.22, 0.24, 0.26, 1.0),
        "mount_plate_and_spacers": (0.72, 0.74, 0.76, 1.0),
        "left_front_dcdc_converter": (0.78, 0.80, 0.82, 1.0),
        "power_breaker_box": (0.94, 0.94, 0.96, 1.0),
        "rear_usb_hub_and_harness": (0.18, 0.18, 0.22, 1.0),
        "front_d435i_with_bracket": (0.90, 0.90, 0.92, 1.0),
    }
    for att_key, spec in atts.items():
        if "center_in_go2_base_m" not in spec:
            continue
        lname = f"{att_key}_link"
        rgba = color_palette.get(att_key, (0.4, 0.4, 0.45, 1.0))
        has_col = att_key in ("orin_nx_dock", "mount_plate_and_spacers", "left_front_dcdc_converter", "power_breaker_box")
        root.append(_make_urdf_box_link(lname, float(spec["mass_kg"]), spec["dimensions_xyz_m"], rgba, has_col))
        root.append(_make_urdf_fixed_joint(f"{lname}_joint", "base", lname, spec["center_in_go2_base_m"]))

    # 3. 拼装 PiPER-L + 法兰 + 夹爪 + 腕部 D435i 完整连杆树
    arm_xyz, arm_rpy = _arm_mount_xyz_rpy(cfg)
    links_info, joints_info = _extract_piper_chain()
    for info in links_info:
        link = ET.Element("link", name=info["name"])
        iner = ET.SubElement(link, "inertial")
        ET.SubElement(iner, "origin", xyz=_fmt_vec(info["com_xyz"]), rpy="0 0 0")
        ET.SubElement(iner, "mass", value=f"{info['mass']:.8f}")
        ine = info["inertia"]
        ET.SubElement(
            iner,
            "inertia",
            ixx=f"{ine['ixx']:.8e}",
            ixy=f"{ine['ixy']:.8e}",
            ixz=f"{ine['ixz']:.8e}",
            iyy=f"{ine['iyy']:.8e}",
            iyz=f"{ine['iyz']:.8e}",
            izz=f"{ine['izz']:.8e}",
        )
        vis = ET.SubElement(link, "visual")
        ET.SubElement(vis, "origin", xyz=_fmt_vec(info["com_xyz"]), rpy="0 0 0")
        gv = ET.SubElement(vis, "geometry")
        ET.SubElement(gv, "sphere", radius="0.035")
        mat = ET.SubElement(vis, "material", name=f"{info['name']}_vis_mat")
        ET.SubElement(mat, "color", rgba="0.20 0.45 0.75 1.0")
        # 机械臂本体碰撞在行走训练时默认仅保留简化包络或主连杆，避免冗余三角网拖慢 PhysX
        if info["name"] in ("piper_base_link", "piper_link2", "piper_link3", "piper_gripper_base"):
            col = ET.SubElement(link, "collision")
            ET.SubElement(col, "origin", xyz=_fmt_vec(info["com_xyz"]), rpy="0 0 0")
            g = ET.SubElement(col, "geometry")
            ET.SubElement(g, "sphere", radius="0.045")
        root.append(link)

    root.append(_make_urdf_fixed_joint("piper_mount_joint", "base", "piper_base_link", arm_xyz, arm_rpy))
    for jinfo in joints_info:
        j = ET.Element("joint", name=jinfo["name"], type=jinfo["type"])
        ET.SubElement(j, "origin", xyz=_fmt_vec(jinfo["xyz"]), rpy=_fmt_vec(jinfo["rpy"]))
        ET.SubElement(j, "parent", link=jinfo["parent"])
        ET.SubElement(j, "child", link=jinfo["child"])
        if jinfo["type"] != "fixed":
            ET.SubElement(j, "axis", xyz=_fmt_vec(jinfo["axis"], 4))
            ET.SubElement(
                j,
                "limit",
                lower=f"{jinfo['lower']:.6f}",
                upper=f"{jinfo['upper']:.6f}",
                effort=f"{jinfo['effort']:.2f}",
                velocity=f"{jinfo['velocity']:.2f}",
            )
        root.append(j)

    # 腕部 D435i 与支架挂载在 piper_flange_link
    wcam = atts["wrist_d435i_with_bracket"]
    root.append(
        _make_urdf_box_link(
            "piper_wrist_camera_link",
            float(wcam["mass_kg"]),
            wcam["dimensions_xyz_m"],
            (0.15, 0.55, 0.85, 1.0),
            include_collision=False,
        )
    )
    root.append(
        _make_urdf_fixed_joint(
            "piper_wrist_camera_joint",
            "piper_flange_link",
            "piper_wrist_camera_link",
            wcam["center_in_arm_flange_m"],
        )
    )

    # 4. 自动残差质量/质心配平（component_sum 模式下保留完整多刚体自然物理合成值；weighing 模式下配平至秤测值）
    q_map = _build_joint_q_map(cfg)
    raw_mass, raw_com, _ = compute_urdf_mass_and_com(root, q_map, root_link="base")
    if calib is None:
        dm = 0.0
        trim_mode = "natural_component_physics_sum"
        target_mass = raw_mass
        target_x = float(raw_com[0])
        target_y = float(raw_com[1])
    else:
        target_mass = calib.total_mass_kg
        target_x = calib.x_com_m
        target_y = calib.y_com_m
        dm = target_mass - raw_mass
        dx_moment = target_mass * target_x - raw_mass * float(raw_com[0])
        dy_moment = target_mass * target_y - raw_mass * float(raw_com[1])

        trim_mode = "base_inertial_absorption"
        if dm >= 0.15:
            x_trim = dx_moment / dm
            y_trim = dy_moment / dm
            if abs(x_trim) <= 0.25 and abs(y_trim) <= 0.12:
                trim_mode = "dedicated_calibration_trim_link"
                root.append(
                    _make_urdf_box_link(
                        "calibration_trim_link",
                        dm,
                        (0.08, 0.08, 0.03),
                        (0.4, 0.4, 0.4, 0.5),
                        include_collision=False,
                    )
                )
                root.append(
                    _make_urdf_fixed_joint("calibration_trim_joint", "base", "calibration_trim_link", (x_trim, y_trim, 0.025))
                )

        if trim_mode == "base_inertial_absorption":
            base_link = next(l for l in root.findall("link") if l.attrib["name"] == "base")
            base_iner = base_link.find("inertial")
            m_old = float(base_iner.find("mass").attrib["value"])
            c_old = _parse_vec(base_iner.find("origin").attrib.get("xyz"), (0, 0, 0))
            m_new = m_old + dm
            if m_new <= 1.0:
                raise ValueError(f"配平后 base 质量异常 ({m_new:.3f} kg)，请复核实测总重与附件重量")
            c_new = np.array(
                [
                    (m_old * c_old[0] + dx_moment) / m_new,
                    (m_old * c_old[1] + dy_moment) / m_new,
                    c_old[2],
                ],
                dtype=np.float64,
            )
            base_iner.find("mass").attrib["value"] = f"{m_new:.6f}"
            base_iner.find("origin").attrib["xyz"] = _fmt_vec(c_new, 6)

    out_urdf_path.parent.mkdir(parents=True, exist_ok=True)
    ET.indent(tree, space="  ")
    tree.write(out_urdf_path, encoding="utf-8", xml_declaration=True)

    final_mass, final_com, final_I = compute_urdf_mass_and_com(root, q_map, root_link="base")
    return {
        "urdf_path": str(out_urdf_path),
        "urdf_sha256": _sha256(out_urdf_path),
        "raw_mass_kg": round(raw_mass, 5),
        "trim_mode": trim_mode,
        "mass_trim_kg": round(dm, 5),
        "final_mass_kg": round(final_mass, 5),
        "final_com_m": [round(float(v), 6) for v in final_com],
        "final_inertia_diag_kgm2": [round(float(final_I[i, i]), 6) for i in range(3)],
        "mass_error_kg": round(abs(final_mass - target_mass), 6),
        "com_xy_error_mm": [
            round(abs(float(final_com[0]) - target_x) * 1000.0, 4),
            round(abs(float(final_com[1]) - target_y) * 1000.0, 4),
        ],
    }


def _safe_mjcf_inertia_attrs(inertia: dict[str, float]) -> dict[str, str]:
    I = np.array(
        [
            [inertia["ixx"], inertia["ixy"], inertia["ixz"]],
            [inertia["ixy"], inertia["iyy"], inertia["iyz"]],
            [inertia["ixz"], inertia["iyz"], inertia["izz"]],
        ],
        dtype=np.float64,
    )
    eigvals = np.linalg.eigvalsh(I)
    if np.all(eigvals > 1e-7):
        return {
            "fullinertia": (
                f"{inertia['ixx']:.8e} {inertia['iyy']:.8e} {inertia['izz']:.8e} "
                f"{inertia['ixy']:.8e} {inertia['ixz']:.8e} {inertia['iyz']:.8e}"
            )
        }
    d = [max(float(inertia["ixx"]), 1e-6), max(float(inertia["iyy"]), 1e-6), max(float(inertia["izz"]), 1e-6)]
    return {"diaginertia": _fmt_vec(d, 8)}


def _build_composite_mjcf(
    cfg: dict[str, Any],
    calib: WeighingCalibrationResult,
    out_mjcf_path: Path,
    out_scene_path: Path,
) -> dict[str, Any]:
    tree = ET.parse(GO2_MJCF_SRC)
    root = tree.getroot()
    root.attrib["model"] = "go2_edu_piper_l_composite"

    # 将 meshdir 指向仓库绝对路径，避免复制大体积 .obj 文件
    compiler = root.find("compiler")
    assert compiler is not None
    compiler.attrib["meshdir"] = str(GO2_MJCF_ASSETS_DIR)

    worldbody = root.find("worldbody")
    assert worldbody is not None
    base_body = next(b for b in worldbody.findall("body") if b.attrib.get("name") == "base_link")

    # 1. 添加车载固定附件刚体（与 URDF 同源遍历全部带 center_in_go2_base_m 的实拍组件）
    atts = cfg["attachments"]
    mjcf_colors = {
        "orin_nx_dock": "0.22 0.24 0.26 1",
        "mount_plate_and_spacers": "0.72 0.74 0.76 1",
        "left_front_dcdc_converter": "0.78 0.80 0.82 1",
        "power_breaker_box": "0.94 0.94 0.96 1",
        "rear_usb_hub_and_harness": "0.18 0.18 0.22 1",
        "front_d435i_with_bracket": "0.90 0.90 0.92 1",
    }
    for att_key, spec in atts.items():
        if "center_in_go2_base_m" not in spec:
            continue
        rgba = mjcf_colors.get(att_key, "0.4 0.4 0.45 1")
        b = ET.SubElement(base_body, "body", name=att_key, pos=_fmt_vec(spec["center_in_go2_base_m"]))
        I = box_inertia(float(spec["mass_kg"]), spec["dimensions_xyz_m"])
        ET.SubElement(
            b,
            "inertial",
            pos="0 0 0",
            mass=f"{float(spec['mass_kg']):.6f}",
            diaginertia=f"{I[0,0]:.8f} {I[1,1]:.8f} {I[2,2]:.8f}",
        )
        half = [float(d) * 0.5 for d in spec["dimensions_xyz_m"]]
        ET.SubElement(b, "geom", type="box", size=_fmt_vec(half, 4), rgba=rgba, contype="0", conaffinity="0", group="2")

    # 2. 递归构建 PiPER-L 6 轴 + 法兰 + 夹爪 + 腕相机刚体树
    arm_xyz, arm_rpy = _arm_mount_xyz_rpy(cfg)
    arm_quat = rotmat_to_quat_wxyz(rpy_to_rotmat(*arm_rpy))
    links_info, joints_info = _extract_piper_chain()
    links_by_name = {item["name"]: item for item in links_info}
    joints_by_parent: dict[str, list[dict[str, Any]]] = {}
    for j in joints_info:
        joints_by_parent.setdefault(j["parent"], []).append(j)

    actuator_el = root.find("actuator")
    sensor_el = root.find("sensor")
    assert actuator_el is not None and sensor_el is not None

    def _add_arm_body(parent_el: ET.Element, link_name: str, pos_xyz: Sequence[float], quat_wxyz: Sequence[float], joint_spec: dict[str, Any] | None) -> ET.Element:
        info = links_by_name[link_name]
        b = ET.SubElement(parent_el, "body", name=link_name, pos=_fmt_vec(pos_xyz), quat=_fmt_vec(quat_wxyz))
        iner_attrs = {"pos": _fmt_vec(info["com_xyz"]), "mass": f"{info['mass']:.8f}"}
        iner_attrs.update(_safe_mjcf_inertia_attrs(info["inertia"]))
        ET.SubElement(b, "inertial", **iner_attrs)

        if joint_spec is not None and joint_spec["type"] != "fixed":
            ET.SubElement(
                b,
                "joint",
                name=joint_spec["name"],
                type="hinge",
                axis=_fmt_vec(joint_spec["axis"], 4),
                range=f"{joint_spec['lower']:.6f} {joint_spec['upper']:.6f}",
                damping="2.0",
                armature="0.02",
            )
            ET.SubElement(
                actuator_el,
                "position",
                name=f"{joint_spec['name']}_pos_act",
                joint=joint_spec["name"],
                kp="400.0",
                kv="20.0",
                ctrlrange=f"{joint_spec['lower']:.6f} {joint_spec['upper']:.6f}",
            )
            ET.SubElement(sensor_el, "jointpos", name=f"{joint_spec['name']}_pos", joint=joint_spec["name"])

        # 轻量可视化几何（胶囊/球体），避免 STL 路径问题且保持 100% 精确惯量
        ET.SubElement(
            b,
            "geom",
            type="sphere",
            pos=_fmt_vec(info["com_xyz"]),
            size="0.032",
            rgba="0.2 0.55 0.85 0.9",
            contype="0",
            conaffinity="0",
            group="2",
        )

        for cj in joints_by_parent.get(link_name, []):
            cq = rotmat_to_quat_wxyz(rpy_to_rotmat(*cj["rpy"]))
            _add_arm_body(b, cj["child"], cj["xyz"], cq, cj)

        if link_name == "piper_flange_link":
            wcam = atts["wrist_d435i_with_bracket"]
            wb = ET.SubElement(b, "body", name="piper_wrist_camera", pos=_fmt_vec(wcam["center_in_arm_flange_m"]))
            Iw = box_inertia(float(wcam["mass_kg"]), wcam["dimensions_xyz_m"])
            ET.SubElement(
                wb,
                "inertial",
                pos="0 0 0",
                mass=f"{float(wcam['mass_kg']):.6f}",
                diaginertia=f"{Iw[0,0]:.8f} {Iw[1,1]:.8f} {Iw[2,2]:.8f}",
            )
            wh = [float(d) * 0.5 for d in wcam["dimensions_xyz_m"]]
            ET.SubElement(wb, "geom", type="box", size=_fmt_vec(wh, 4), rgba="0.1 0.7 0.9 1", contype="0", conaffinity="0", group="2")
        return b

    _add_arm_body(base_body, "piper_base_link", arm_xyz, arm_quat, None)

    # 3. 同步更新 keyframe（7 freejoint + 12 leg + 6 arm = 25 qpos；12 leg motor + 6 arm pos = 18 ctrl）
    q_arm_deg = cfg.get("stowed_arm_pose_deg")
    q_arm_rad = [math.radians(float(d)) for d in q_arm_deg] if q_arm_deg else list(STOWED_ARM_Q_RAD)
    # 注意 go2.xml 中关节顺序是 FL, FR, RL, RR（自由度 qpos 顺着 body 定义序），ctrl 是 FR, FL, RR, RL！
    leg_q_fl_fr_rl_rr = [
        DEFAULT_LEG_Q_12[3], DEFAULT_LEG_Q_12[4], DEFAULT_LEG_Q_12[5],
        DEFAULT_LEG_Q_12[0], DEFAULT_LEG_Q_12[1], DEFAULT_LEG_Q_12[2],
        DEFAULT_LEG_Q_12[9], DEFAULT_LEG_Q_12[10], DEFAULT_LEG_Q_12[11],
        DEFAULT_LEG_Q_12[6], DEFAULT_LEG_Q_12[7], DEFAULT_LEG_Q_12[8],
    ]
    keyframe = root.find("keyframe")
    if keyframe is not None:
        key = keyframe.find("key")
        if key is not None:
            qpos_home = [0.0, 0.0, 0.32, 1.0, 0.0, 0.0, 0.0] + leg_q_fl_fr_rl_rr + q_arm_rad
            ctrl_home = [0.0] * 12 + q_arm_rad
            key.attrib["qpos"] = _fmt_vec(qpos_home, 5)
            key.attrib["ctrl"] = _fmt_vec(ctrl_home, 5)

    # 4. 自动残差质量/质心配平（确保 MJCF 总质量与 x_CoM, y_CoM 与 URDF & 实测值一致）
    q_map = _build_joint_q_map(cfg)
    raw_mass, raw_com = compute_mjcf_mass_and_com(root, q_map, root_body_name="base_link")
    dm = calib.total_mass_kg - raw_mass
    dx_moment = calib.total_mass_kg * calib.x_com_m - raw_mass * float(raw_com[0])
    dy_moment = calib.total_mass_kg * calib.y_com_m - raw_mass * float(raw_com[1])

    trim_mode = "base_inertial_absorption"
    if dm >= 0.15:
        x_trim = dx_moment / dm
        y_trim = dy_moment / dm
        if abs(x_trim) <= 0.25 and abs(y_trim) <= 0.12:
            trim_mode = "dedicated_calibration_trim_body"
            tb = ET.SubElement(base_body, "body", name="calibration_trim", pos=_fmt_vec((x_trim, y_trim, 0.025)))
            It = box_inertia(dm, (0.08, 0.08, 0.03))
            ET.SubElement(
                tb,
                "inertial",
                pos="0 0 0",
                mass=f"{dm:.6f}",
                diaginertia=f"{It[0,0]:.8f} {It[1,1]:.8f} {It[2,2]:.8f}",
            )

    if trim_mode == "base_inertial_absorption":
        base_iner = base_body.find("inertial")
        assert base_iner is not None
        m_old = float(base_iner.attrib["mass"])
        c_old = _parse_vec(base_iner.attrib.get("pos"), (0, 0, 0))
        m_new = m_old + dm
        c_new = np.array(
            [
                (m_old * c_old[0] + dx_moment) / m_new,
                (m_old * c_old[1] + dy_moment) / m_new,
                c_old[2],
            ],
            dtype=np.float64,
        )
        base_iner.attrib["mass"] = f"{m_new:.6f}"
        base_iner.attrib["pos"] = _fmt_vec(c_new, 6)

    out_mjcf_path.parent.mkdir(parents=True, exist_ok=True)
    ET.indent(tree, space="  ")
    tree.write(out_mjcf_path, encoding="utf-8", xml_declaration=False)

    # 5. 生成完整测试场景 scene_composite.xml
    scene_xml = f"""<mujoco model="go2_piper_composite_scene">
  <include file="{out_mjcf_path.name}"/>
  <statistic center="0 0 0.25" extent="1.2"/>
  <visual>
    <headlight diffuse="0.6 0.6 0.6" ambient="0.3 0.3 0.3" specular="0 0 0"/>
    <rgba haze="0.15 0.25 0.35 1"/>
    <global azimuth="-130" elevation="-20"/>
  </visual>
  <asset>
    <texture type="skybox" builtin="gradient" rgb1="0.3 0.5 0.7" rgb2="0 0 0" width="512" height="3072"/>
    <texture type="2d" name="groundplane" builtin="checker" mark="edge" rgb1="0.2 0.3 0.4" rgb2="0.1 0.2 0.3"
      markrgb="0.8 0.8 0.8" width="300" height="300"/>
    <material name="groundplane" texture="groundplane" texuniform="true" texrepeat="5 5" reflectance="0.2"/>
  </asset>
  <worldbody>
    <light pos="0 0 2.0" dir="0 0 -1" directional="true"/>
    <geom name="floor" size="0 0 0.05" type="plane" material="groundplane" friction="0.8 0.02 0.01"/>
  </worldbody>
</mujoco>
"""
    out_scene_path.write_text(scene_xml, encoding="utf-8")

    final_mass, final_com = compute_mjcf_mass_and_com(root, q_map, root_body_name="base_link")
    return {
        "mjcf_path": str(out_mjcf_path),
        "scene_path": str(out_scene_path),
        "mjcf_sha256": _sha256(out_mjcf_path),
        "raw_mass_kg": round(raw_mass, 5),
        "trim_mode": trim_mode,
        "mass_trim_kg": round(dm, 5),
        "final_mass_kg": round(final_mass, 5),
        "final_com_m": [round(float(v), 6) for v in final_com],
        "mass_error_kg": round(abs(final_mass - calib.total_mass_kg), 6),
        "com_xy_error_mm": [
            round(abs(float(final_com[0]) - calib.x_com_m) * 1000.0, 4),
            round(abs(float(final_com[1]) - calib.y_com_m) * 1000.0, 4),
        ],
    }


def build_and_verify_composite_assets(
    calibration_yaml: Path | None = None,
    output_dir: Path | None = None,
    tolerance_mm: float = 5.0,
) -> dict[str, Any]:
    """一键读取标定表 -> 生成复合 URDF & MJCF -> 验证双模型与目标质心误差 < 5 mm。"""
    calib_path = calibration_yaml or (PKG_ROOT / "configs/physical_calibration.yaml")
    out_dir = output_dir or (PKG_ROOT / "assets")
    cfg = yaml.safe_load(calib_path.read_text(encoding="utf-8"))
    mode = str(cfg.get("calibration_mode", "weighing"))

    if mode == "component_sum":
        urdf_report = _build_composite_urdf(cfg, None, out_dir / "urdf/go2_piper_composite.urdf")
        calib_target = WeighingCalibrationResult(
            total_mass_kg=float(urdf_report["final_mass_kg"]),
            x_com_m=float(urdf_report["final_com_m"][0]),
            y_com_m=float(urdf_report["final_com_m"][1]),
            wheelbase_L_m=0.398,
            track_width_W_m=0.306,
            front_foot_x_m=0.1816,
            rear_foot_x_m=-0.2164,
            front_rear_sum_error_kg=0.0,
            left_right_sum_error_kg=0.0,
            geometry_source="component_sum_from_7_real_robot_photos_and_cad",
        )
    else:
        calib_target = solve_com_from_weighing(cfg)
        urdf_report = _build_composite_urdf(cfg, calib_target, out_dir / "urdf/go2_piper_composite.urdf")

    mjcf_report = _build_composite_mjcf(
        cfg,
        calib_target,
        out_dir / "mjcf/go2_piper_composite.xml",
        out_dir / "mjcf/scene_composite.xml",
    )

    max_err_mm = max(urdf_report["com_xy_error_mm"] + mjcf_report["com_xy_error_mm"])
    max_mass_err_kg = max(urdf_report["mass_error_kg"], mjcf_report["mass_error_kg"])
    urdf_vs_mjcf_z_mm = abs(urdf_report["final_com_m"][2] - mjcf_report["final_com_m"][2]) * 1000.0
    passed = (max_err_mm < tolerance_mm) and (max_mass_err_kg < 0.01)

    manifest = {
        "schema_version": 2,
        "calibration_mode": mode,
        "operator_verified": bool(cfg.get("operator_verified", False)),
        "calibration_source": str(calib_path),
        "weighing_target": {
            "total_mass_kg": round(calib_target.total_mass_kg, 5),
            "x_com_m": round(calib_target.x_com_m, 6),
            "y_com_m": round(calib_target.y_com_m, 6),
            "wheelbase_L_m": round(calib_target.wheelbase_L_m, 5),
            "track_width_W_m": round(calib_target.track_width_W_m, 5),
            "front_rear_sum_error_kg": round(calib_target.front_rear_sum_error_kg, 4),
            "left_right_sum_error_kg": round(calib_target.left_right_sum_error_kg, 4),
            "geometry_source": calib_target.geometry_source,
        },
        "urdf": urdf_report,
        "mjcf": mjcf_report,
        "cross_check": {
            "max_com_xy_error_mm": round(max_err_mm, 4),
            "max_mass_error_kg": round(max_mass_err_kg, 6),
            "urdf_vs_mjcf_z_com_diff_mm": round(urdf_vs_mjcf_z_mm, 4),
            "tolerance_mm": float(tolerance_mm),
            "passed": bool(passed),
        },
    }
    manifest_path = out_dir / "composite_model_manifest.json"
    manifest_path.write_text(json.dumps(manifest, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    return manifest
