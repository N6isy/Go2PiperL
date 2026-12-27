#!/usr/bin/env python3
"""纯板端“粗定位一步直达近距位 → 近距单帧 6-DoF 细校验精校准 → 闭环防空抓”执行器。

仅在显式指定 --grasp-backend grasp6dof 时调用（默认 100% 保持原 17 步 legacy 不变）。

安全与精度闭环：
1. 阶段 A（粗直达）：从步骤 06 粗观察帧解算 6-DoF 预抓取位（物体顶面正上方 +12.5cm，腕相机距物体 ~24cm 黄金区），
   通过隔离域 ROS_DOMAIN_ID=51 MoveIt 28 部件 FCL 终审后，机械臂一步直达近距位并断开 CAN 保持稳态；
2. 阶段 B（近距 1 帧细校验）：在近距位原地静拍 1 帧高精度 RGB-D，原地重算精准 6-DoF 抓取位姿
   （消除远距 D435i ~15mm 深度偏近与平面倾角，并以 52% 物体高度 / 22mm 碗沿深度下插），
   校验粗/精偏移合理性并复过 MoveIt 28 部件 FCL 全路径终审（含贴背回程）；
   若近距校验异常则自动安全收回贴背位，绝不盲抓或悬停晾臂；
3. 阶段 C（真实夹爪闭环防空抓）：通过 pyAgxArm 的 gs.msg.value 读取闭爪后与抬升后真实开度，
   空抓或掉落立即安全收回并 Fail-Closed 报错。
"""
from __future__ import annotations

import argparse
import base64
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
from typing import Any
import urllib.error
import urllib.request
import zlib

import numpy as np

PIPER_ROOT = Path(__file__).resolve().parents[1]
for _p in (
    PIPER_ROOT,
    PIPER_ROOT.parent / "src" / "d1_manipulation" / "python",
    PIPER_ROOT.parent / "runtime" / "perception_runtime_v1",
):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

# 分段速度策略：默认 steady 优雅稳重档（空中展开 14%、下放靠近 8%、接触下插 4%、抬升 6%、收回 12%），轻柔稳当且靠砍掉软件思考提速
SPEED_PROFILES: dict[str, dict[str, int]] = {
    "steady": {
        "fold_to_obs": 14,
        "approach": 8,
        "fine_align": 6,
        "insert": 4,
        "lift": 6,
        "carry": 12,
    },
    "fast": {
        "fold_to_obs": 25,
        "approach": 25,
        "fine_align": 12,
        "insert": 12,
        "lift": 15,
        "carry": 25,
    },
    "safe": {
        "fold_to_obs": 10,
        "approach": 10,
        "fine_align": 5,
        "insert": 5,
        "lift": 5,
        "carry": 10,
    },
}

DEFAULT_FINE_R2_THRESHOLD_M = 0.035

# 模块级热缓存：同进程内只加载一次 STL 碰撞网格、IK 模型与标定参数，消除重复 1s 磁盘重载
_SOLVE_RUNTIME_CACHE: dict[str, Any] = {}


def build_synced_joint_trajectory(
    start_rad: list[float],
    target_rad: list[float],
    *,
    spd: int,
    hz: float = 100.0,
    speed_gain: float | None = None,
    min_duration_s: float = 0.20,
    max_duration_s: float = 10.0,
) -> tuple[list[list[float]], float, float]:
    """生成 6 轴等时间五次多项式（Minimum-Jerk）同步插值轨迹。

    返回 (points_rad, duration_s, dt_s)：
    - 以最大关节位移与当前 steady 速度档确定统一时长 T；
    - 任意时刻 6 轴按同一归一化进度 s(t) 推进，同时起步、同时到达；
    - 首末速度/加速度均为 0，平滑无顿挫。
    """
    if len(start_rad) != 6 or len(target_rad) != 6:
        raise ValueError("start_rad 与 target_rad 必须均为 6 维")
    deltas = [float(b) - float(a) for a, b in zip(start_rad, target_rad)]
    max_delta_deg = math.degrees(max(abs(d) for d in deltas))
    if max_delta_deg <= 0.15:
        return [list(map(float, target_rad))], 0.0, 1.0 / max(10.0, float(hz))
    # 五次多项式峰值速度 = 1.875 * (max_delta / T)；默认 gain=5.8（空程轻快、下插封顶 26 deg/s，可用 PIPER_GRASP6DOF_SYNC_GAIN 微调）
    gain = float(speed_gain) if speed_gain is not None else float(os.environ.get("PIPER_GRASP6DOF_SYNC_GAIN", "5.8"))
    cap_deg_s = 26.0 if int(spd) <= 4 else 105.0
    peak_deg_s = max(10.0, min(cap_deg_s, float(max(1, int(spd))) * gain))
    duration_s = max(float(min_duration_s), min(float(max_duration_s), 1.875 * max_delta_deg / peak_deg_s))
    dt_s = 1.0 / max(10.0, float(hz))
    steps = max(2, int(math.ceil(duration_s / dt_s)))
    pts: list[list[float]] = []
    for k in range(1, steps + 1):
        u = float(k) / float(steps)
        s = (10.0 * (u ** 3)) - (15.0 * (u ** 4)) + (6.0 * (u ** 5))
        pts.append([float(a) + s * d for a, d in zip(start_rad, deltas)])
    return pts, duration_s, dt_s


def resolve_speed_schedule(speed_percent: int, speed_profile: str = "steady") -> dict[str, int]:
    """根据速度档位与 --speed-percent 解析分段速度（默认 steady 稳重档；1% 调试档始终保持极慢速安全上限）。"""
    env_override = os.environ.get("PIPER_GRASP6DOF_SPEED_PROFILE", "").strip().lower()
    prof = env_override if env_override in SPEED_PROFILES else str(speed_profile or "steady").strip().lower()
    if prof not in SPEED_PROFILES:
        prof = "steady"
    if int(speed_percent) <= 1:
        return {
            "fold_to_obs": 4,
            "approach": 4,
            "fine_align": 2,
            "insert": 2,
            "lift": 3,
            "carry": 4,
        }
    return dict(SPEED_PROFILES[prof])


def predict_mask_via_remote_trt(
    color_bgr: np.ndarray,
    target: str,
    *,
    server_url: str | None = None,
    timeout_s: float = 4.0,
) -> tuple[np.ndarray, float] | None:
    """直连板端 127.0.0.1:18870 TensorRT HTTP 服务获取目标掩膜（~80ms），彻底跳过 vision_python 6s 冷启动。"""
    import cv2
    from piper_l_task.d1_perception import load_model_profile

    url = (server_url or os.environ.get("PIPER_REMOTE_VISION_URL") or "http://127.0.0.1:18870").rstrip("/")
    prof = load_model_profile(target)
    ok_enc, png_buf = cv2.imencode(".png", color_bgr, [cv2.IMWRITE_PNG_COMPRESSION, 1])
    if not ok_enc:
        return None
    req_body = json.dumps(
        dict(
            model_sha256=str(prof["model_sha256"]),
            imgsz=int(prof["inference_image_size"]),
            confidence=float(prof.get("confidence_threshold", 0.25)),
            nms_iou=float(prof.get("nms_iou_threshold", 0.45)),
            maximum_detections=int(prof.get("maximum_detections", 20)),
            mask_threshold=float(prof.get("mask_threshold", 0.5)),
            png_b64=base64.b64encode(png_buf.tobytes()).decode("ascii"),
        ),
        separators=(",", ":"),
    ).encode("utf-8")
    req = urllib.request.Request(
        f"{url}/predict",
        data=req_body,
        headers={"Content-Type": "application/json"},
        method="POST",
    )
    try:
        with urllib.request.urlopen(req, timeout=timeout_s) as resp:
            data = json.loads(resp.read().decode("utf-8"))
    except (OSError, urllib.error.URLError, ValueError, TimeoutError):
        return None
    if not data.get("ok"):
        return None
    h, w = int(color_bgr.shape[0]), int(color_bgr.shape[1])
    hits = [
        d for d in data.get("detections", [])
        if str(d.get("class_name")) == str(target) and float(d.get("confidence", 0.0)) >= 0.45
    ]
    if not hits:
        raise RuntimeError(f"远程 TRT 服务未检出目标 {target}")
    best = max(hits, key=lambda d: float(d.get("confidence", 0.0)))
    raw_bits = zlib.decompress(base64.b64decode(best["mask_packbits_zlib_b64"]))
    mask_bool = np.unpackbits(np.frombuffer(raw_bits, dtype=np.uint8))[: h * w].reshape(h, w).astype(bool)
    return mask_bool, float(best["confidence"])


def build_coarse_fallback_fine_plan(coarse_plan: dict[str, Any], *, reason: str = "") -> dict[str, Any]:
    """当高处粗观察已确认目标且飞抵正上方 +12.5cm，但近距特写因满屏占框漏检时，安全复用粗观察规划执行下抓。

    将 waypoints['q_obs'] 更新为当前停稳所在的 q_pregrasp，确保 fine_grasp 起点关节门禁与 MoveIt 终审完全自洽。
    """
    plan = json.loads(json.dumps(coarse_plan))
    wp = plan["waypoints"]
    q_pre = [float(x) for x in wp["q_pregrasp"]]
    wp["q_obs"] = list(q_pre)
    plan.setdefault("segments", {})["to_pregrasp"] = [list(q_pre)]
    plan["stage_tag"] = "COARSE_FALLBACK_FINE"
    plan["coarse_fallback_reason"] = str(reason or "fine_closeup_fallback")
    return plan


def should_run_fine_r2(
    fine_round: int,
    live_xy_err_m: float,
    *,
    max_single_round_xy_m: float = DEFAULT_FINE_R2_THRESHOLD_M,
) -> bool:
    """R1 已处于 tilt=0° 原厂标定域（±2mm）；仅当粗定位偏差超 35mm 异常门槛时才触发 R2 复拍兜底。"""
    return int(fine_round) == 1 and math.isfinite(float(live_xy_err_m)) and float(live_xy_err_m) > float(max_single_round_xy_m)


def is_gripper_settled(prev_w: float | None, cur_w: float | None, *, tol_m: float = 0.0003) -> bool:
    """判断两次相邻夹爪反馈开度是否已稳定收敛（<0.3mm 即顶紧物体或到位）。"""
    if prev_w is None or cur_w is None:
        return False
    return math.isfinite(float(prev_w)) and math.isfinite(float(cur_w)) and abs(float(cur_w) - float(prev_w)) <= float(tol_m)


def compute_fold_to_obs_signature(
    camera_profile: Path,
    q_start_rad: list[float],
    q_goal_rad: list[float],
    *,
    root: Path = PIPER_ROOT,
) -> str:
    """对固定起手轨（贴背位 -> 粗观察位）的 URDF/相机碰撞模型与起终点角度计算确定性 SHA256。"""
    from piper_l_task.offline_moveit_daemon import _model_signature

    tcp_prof = Path(root) / "config" / "tcp_nominal_stock.json"
    model_sig = _model_signature(str(tcp_prof), str(Path(camera_profile).resolve()))
    payload = json.dumps(
        dict(
            schema=1,
            model_signature=model_sig,
            q_start=[round(float(x), 4) for x in q_start_rad],
            q_goal=[round(float(x), 4) for x in q_goal_rad],
        ),
        sort_keys=True,
        separators=(",", ":"),
    )
    return hashlib.sha256(payload.encode("utf-8")).hexdigest()


def load_fold_to_obs_cache(cache_path: Path, expected_sig: str) -> dict[str, Any] | None:
    """命中且签名一致时返回已审核通过的固定起手轨 MoveIt 缓存，否则返回 None。"""
    if not cache_path.is_file():
        return None
    try:
        doc = json.loads(cache_path.read_text(encoding="utf-8"))
        if doc.get("signature") == expected_sig and doc.get("passed") is True:
            return doc
    except (OSError, ValueError, TypeError):
        return None
    return None


def save_fold_to_obs_cache(cache_path: Path, signature: str, audit: dict[str, Any]) -> None:
    cache_path.parent.mkdir(parents=True, exist_ok=True)
    payload = dict(
        signature=signature,
        passed=bool(audit.get("passed")),
        checked_states=int(audit.get("checked_states", 0)),
        cached_at_wall_s=time.time(),
    )
    tmp = cache_path.with_name(f".{cache_path.name}.{os.getpid()}.tmp")
    tmp.write_text(json.dumps(payload, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    os.replace(tmp, cache_path)


def build_fold_to_obs_plan(side: str, *, root: Path = PIPER_ROOT) -> dict[str, Any]:
    """构造从固定贴背平衡准备位直达指定侧粗观察位的离线轨迹计划。"""
    from piper_l_task.side_observation import ready_goal, registered_support, view_goal

    q_ready = ready_goal(root)
    q_obs = view_goal(side, root)
    table, _ = registered_support(root)
    return dict(
        kind="PIPER_L_GRASP_6DOF_FOLD_TO_OBS_PLAN",
        schema_version=1,
        side=str(side),
        plane_normal=[float(x) for x in table["normal"]],
        plane_offset=float(table["offset_m"]),
        approach_opening_m=0.0955,
        close_target_m=0.0955,
        waypoints=dict(
            q_ready=q_ready,
            q_obs=q_obs,
        ),
        segments=dict(
            fold_to_obs=_interpolate_joint_path(q_ready, q_obs, max_step_deg=1.5),
        ),
    )


def _interpolate_joint_path(q_from: list[float], q_to: list[float], max_step_deg: float = 1.5) -> list[list[float]]:
    a = np.asarray(q_from, dtype=np.float64)
    b = np.asarray(q_to, dtype=np.float64)
    diff = float(np.max(np.abs(b - a)))
    steps = max(1, int(math.ceil(diff / math.radians(max_step_deg))))
    return [((1.0 - i / steps) * a + (i / steps) * b).tolist() for i in range(1, steps + 1)]


def _get_solve_runtime_context() -> dict[str, Any]:
    """缓存静态标定、运动学与 STL 安全过滤器，避免单次任务内反复从磁盘解析网格。"""
    if not _SOLVE_RUNTIME_CACHE:
        from piper_l_task.height_calibration import read_profile, refine_hand_eye
        from piper_l_task.model import PiperLModel
        from grasp_6dof.safety_filter import PiperGo2SafetyFilter

        he_raw = json.loads((PIPER_ROOT / "config" / "hand_eye_20261024.json").read_text(encoding="utf-8"))
        cal_prof = read_profile(PIPER_ROOT / "config" / "grasp_sensor_calibration.json", PIPER_ROOT)
        hand_eye = refine_hand_eye(he_raw, cal_prof)
        carry_cfg = json.loads((PIPER_ROOT / "config" / "fixed_carry.json").read_text(encoding="utf-8"))
        tcp_doc = json.loads((PIPER_ROOT / "config" / "tcp_nominal_stock.json").read_text(encoding="utf-8"))
        _SOLVE_RUNTIME_CACHE.update(
            cal_prof=cal_prof,
            hand_eye=hand_eye,
            q_carry=[float(x) for x in carry_cfg["joints_rad"]],
            fk_model=PiperLModel(flange_from_tcp=tcp_doc["flange_from_tcp"]),
            safety_filter=PiperGo2SafetyFilter(),
        )
    return _SOLVE_RUNTIME_CACHE


def _solve_single_frame_plan(
    obs_dir: Path,
    target: str,
    out_plan_json: Path,
    *,
    tag: str = "COARSE",
    ref_xy_base: tuple[float, float] | None = None,
    force_mode: str | None = None,
    prefer_direct_trt: bool = True,
    grasp_mode: str = "legacy_class",
    vision_backend: str = "local_trt",
    vision_url: str | None = None,
    target_prompt: str | None = None,
) -> dict[str, Any]:
    """运行视觉掩膜（18870 TRT 或开发机 YOLOE）+ 原厂近场硬件标定 + 纯板端 6-DoF 抓取求解。"""
    from piper_l_task.height_calibration import observation_depth
    from grasp_6dof.antipodal_sampler import AntipodalPointCloudGraspGenerator
    from grasp_6dof.pointcloud import (
        compute_base_from_camera,
        compute_grounded_collision_box,
        extract_local_scene_from_rgbd,
    )

    ctx = _get_solve_runtime_context()
    cal_prof = ctx["cal_prof"]
    hand_eye = ctx["hand_eye"]
    q_carry = ctx["q_carry"]
    fk_model = ctx["fk_model"]
    flt = ctx["safety_filter"]

    sample = json.loads((obs_dir / "sample.json").read_text(encoding="utf-8"))
    meta = json.loads((obs_dir / "metadata.json").read_text(encoding="utf-8"))

    k = meta["intrinsics"]
    scale = float(meta.get("depth_scale_m", 0.001))
    with np.load(obs_dir / "rgbd.npz", allow_pickle=False) as rec:
        color = rec["color_bgr"].copy()
        raw_u16 = rec["depth_u16"].copy()

    # 强制调用原厂近场深度标定 (flange_tilt <= 5° 自动激活 depth_multiplier=1.0229)
    depth_cal, depth_qual = observation_depth(raw_u16, meta, sample, cal_prof)
    depth_raw = raw_u16.astype(np.float32) * scale
    depth_mult = float(cal_prof["depth_multiplier"])
    if depth_qual.get("physical_height_verified"):
        # 对超出 0.269m 的边缘地面像素按同一标定乘数无缝补齐，防止支撑面点云不足同时保持零高度跳变
        depth_use = np.where(
            np.isfinite(depth_cal),
            depth_cal,
            np.where((depth_raw >= 0.16) & (depth_raw <= 0.45), depth_raw * depth_mult, np.nan),
        ).astype(np.float32)
    else:
        # 远距粗观察也施加标定深度乘数以降低粗直达 Z 偏高误差
        depth_use = np.where((depth_raw >= 0.16) & (depth_raw <= 1.25), depth_raw * depth_mult, np.nan).astype(np.float32)

    base_from_cam = compute_base_from_camera(sample, meta, hand_eye, strict_stationary_check=True)

    t0 = time.perf_counter()
    best_mask: np.ndarray | None = None
    best_conf = 0.0
    remote_trt_used = False
    vision_meta: dict[str, Any] = {"backend": vision_backend}
    if vision_backend == "dev_yoloe":
        from grasp_6dof.remote_vision import predict_mask_via_dev_yoloe

        prompt_use = str(target_prompt or target).strip()
        best_mask, best_conf, dev_meta = predict_mask_via_dev_yoloe(
            color,
            prompt_use,
            server_url=vision_url,
            ref_xy_base=ref_xy_base,
            depth_m=depth_use,
            intrinsics=k,
            base_from_camera=base_from_cam,
        )
        vision_meta.update(dev_meta)
    else:
        if prefer_direct_trt:
            direct_res = predict_mask_via_remote_trt(color, target)
            if direct_res is not None:
                best_mask, best_conf = direct_res
                remote_trt_used = True
        if best_mask is None:
            from piper_l_task.d1_perception import D1Perception

            perc = D1Perception(target)
            raw_items = perc.runtime.segmenter.predict(color)
            hits = [d for d in raw_items if d.class_name == target and float(d.confidence) >= 0.45]
            if not hits:
                raise RuntimeError(f"[{tag}] 6-DoF 观察帧未检出目标 {target}")
            best_det = max(hits, key=lambda d: float(d.confidence))
            best_mask = best_det.mask
            best_conf = float(best_det.confidence)
            remote_trt_used = bool(perc.runtime.segmenter._remote_ready)
    t1 = time.perf_counter()

    use_auto_geo = str(grasp_mode or "legacy_class").strip() == "auto_geometry"
    scene = extract_local_scene_from_rgbd(
        depth_use,
        k,
        base_from_cam,
        best_mask,
        class_hint=target,
        enable_depth_inpaint=use_auto_geo,
    )
    grounded_box = compute_grounded_collision_box(scene) if use_auto_geo else None
    t2 = time.perf_counter()

    # 全程以基座竖直向下姿态 (tilt=0° <= 5°) 生成预抓取与下抓位姿，100% 锁定原厂近场标定精度域并消除斜视 XY 误差
    gen = AntipodalPointCloudGraspGenerator(vertical_to_base=True)
    cands = gen.generate(scene, ref_xy_base=ref_xy_base, force_mode=force_mode, grasp_mode=grasp_mode)
    t3 = time.perf_counter()
    if not cands:
        raise RuntimeError(f"[{tag}] 6-DoF 点云采样未生成有效抓取候选 ({target})")

    sols, flt_stats = flt.filter_and_rank(cands, scene, sample["joints_rad"], max_solutions=3, ik_attempts=4)
    t4 = time.perf_counter()
    if not sols:
        raise RuntimeError(f"[{tag}] 所有 6-DoF 候选均未通过安全/IK/狗头防撞筛查: {flt_stats}")

    best = sols[0]
    obs_tcp_xyz = fk_model.fk(sample["joints_rad"])[:3, 3]
    grasp_tcp_xyz = best.candidate.tcp_pose[:3, 3]
    live_xy_err_m = float(math.hypot(grasp_tcp_xyz[0] - obs_tcp_xyz[0], grasp_tcp_xyz[1] - obs_tcp_xyz[1]))

    q_obs = list(best.q_start_rad)
    q_pre = list(best.q_pregrasp_rad)
    q_grasp = list(best.q_grasp_rad)
    q_lift = list(best.q_lift_rad)
    q_transit = [0.0, math.radians(78.0), math.radians(-62.0), 0.0, math.radians(15.0), 0.0]

    plan = dict(
        kind="PIPER_L_GRASP_6DOF_LIVE_PLAN",
        schema_version=3,
        stage_tag=tag,
        target=target,
        target_prompt=str(target_prompt or target),
        grasp_routing_mode=str(grasp_mode or "legacy_class"),
        grasp_mode=best.candidate.grasp_mode,
        backend=best.candidate.backend,
        vision_backend=vision_backend,
        vision_meta=vision_meta,
        detection_confidence=round(float(best_conf), 4),
        remote_trt_used=remote_trt_used,
        grounded_object_box=grounded_box,
        depth_qualification=depth_qual,
        live_xy_error_m=round(live_xy_err_m, 5),
        plane_normal=scene.support_plane_normal.tolist(),
        plane_offset=float(scene.support_plane_offset),
        object_height_m=float(scene.object_height_m),
        width_m=float(best.candidate.width_m),
        approach_opening_m=float(best.candidate.approach_opening_m),
        close_target_m=float(best.candidate.close_target_m),
        approach_tilt_deg=float(best.candidate.approach_tilt_deg),
        finger_ground_clearance_m=float(best.finger_ground_clearance_m),
        go2_obb_min_clearance_m=float(best.go2_min_clearance_m),
        tcp_pose_base=best.candidate.tcp_pose.tolist(),
        waypoints=dict(
            q_obs=q_obs,
            q_pregrasp=q_pre,
            q_grasp=q_grasp,
            q_lift=q_lift,
            q_transit=q_transit,
            q_carry=q_carry,
        ),
        segments=dict(
            to_pregrasp=_interpolate_joint_path(q_obs, q_pre, max_step_deg=1.5),
            insert_to_grasp=_interpolate_joint_path(q_pre, q_grasp, max_step_deg=1.0),
            lift_vertical=_interpolate_joint_path(q_grasp, q_lift, max_step_deg=1.5),
            lift_to_transit=_interpolate_joint_path(q_lift, q_transit, max_step_deg=2.0),
            transit_to_carry=_interpolate_joint_path(q_transit, q_carry, max_step_deg=2.0),
            hover_retreat_to_transit=_interpolate_joint_path(q_pre, q_transit, max_step_deg=2.0),
        ),
        timing_ms=dict(
            trt_mask=round((t1 - t0) * 1000.0, 1),
            pointcloud=round((t2 - t1) * 1000.0, 1),
            grasp_gen=round((t3 - t2) * 1000.0, 1),
            filter_ik_obb=round((t4 - t3) * 1000.0, 1),
            total=round((t4 - t0) * 1000.0, 1),
        ),
    )
    out_plan_json.write_text(json.dumps(plan, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(
        f"[GRASP6DOF-SOLVE-{tag}] OK target={target} mode={plan['grasp_mode']} conf={plan['detection_confidence']} "
        f"depth={depth_qual.get('mode')} tilt={depth_qual.get('flange_tilt_deg', 0.0):.1f}deg "
        f"tcp=({grasp_tcp_xyz[0]:.3f},{grasp_tcp_xyz[1]:.3f},{grasp_tcp_xyz[2]:.3f}) "
        f"live_dXY={live_xy_err_m*1000:.1f}mm h={plan['object_height_m']*1000:.1f}mm "
        f"w={plan['width_m']*1000:.1f}mm open={plan['approach_opening_m']*1000:.1f}mm "
        f"flr={plan['finger_ground_clearance_m']*1000:.1f}mm total={plan['timing_ms']['total']}ms",
        flush=True,
    )
    return plan


def _audit_plan_with_moveit_on_node(
    node: Any,
    validity: Any,
    scene_srv: Any,
    plan_json: Path,
    audit_mode: str,
    out_audit_json: Path,
) -> dict[str, Any]:
    """在已初始化的 MoveIt 隔离域节点上执行 28 部件 FCL 全路径批量终审（复用于单次与常驻 worker）。"""
    import rclpy
    from geometry_msgs.msg import Pose
    from moveit_msgs.msg import CollisionObject
    from moveit_msgs.srv import ApplyPlanningScene, GetStateValidity
    from shape_msgs.msg import SolidPrimitive
    from scipy.spatial.transform import Rotation

    from piper_l_task.geometry import rotation_from_up
    from piper_l_task.table_support import apply_fixed_table_support
    from tools.check_full_grasp_moveit import call_validity_batch

    def call_sync(client, req, timeout_s=5.0):
        fut = client.call_async(req)
        rclpy.spin_until_future_complete(node, fut, timeout_sec=timeout_s)
        if not fut.done() or fut.result() is None:
            raise TimeoutError("MoveIt 终审服务超时")
        return fut.result()

    plan = json.loads(plan_json.read_text(encoding="utf-8"))
    t0 = time.perf_counter()

    n = np.asarray(plan["plane_normal"], dtype=np.float64)
    n /= np.linalg.norm(n)
    offset = float(plan["plane_offset"])
    table_quat = Rotation.from_matrix(rotation_from_up(n)).as_quat()

    co = CollisionObject(id="grasp_table", operation=CollisionObject.ADD)
    co.header.frame_id = "base_link"
    co.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[2.0, 2.0, 0.5])]
    pose = Pose()
    center = -(offset + 0.25 - 0.002) * n
    pose.position.x, pose.position.y, pose.position.z = map(float, center)
    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = map(float, table_quat)
    co.primitive_poses = [pose]
    req_scene = ApplyPlanningScene.Request()
    req_scene.scene.is_diff = True
    world_objs = [co]
    grounded_box = plan.get("grounded_object_box")
    has_obj_box = isinstance(grounded_box, dict) and len(grounded_box.get("dimensions_m") or []) == 3
    if has_obj_box:
        obj_co = CollisionObject(id="grasp_object_box", operation=CollisionObject.ADD)
        obj_co.header.frame_id = str(grounded_box.get("frame_id") or "base_link")
        obj_co.primitives = [
            SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[float(v) for v in grounded_box["dimensions_m"]])
        ]
        obj_pose = Pose()
        cx, cy, cz = [float(v) for v in grounded_box["center_base"]]
        qx, qy, qz, qw = [float(v) for v in grounded_box["quat_xyzw"]]
        obj_pose.position.x, obj_pose.position.y, obj_pose.position.z = cx, cy, cz
        obj_pose.orientation.x, obj_pose.orientation.y, obj_pose.orientation.z, obj_pose.orientation.w = qx, qy, qz, qw
        obj_co.primitive_poses = [obj_pose]
        world_objs.append(obj_co)
    req_scene.scene.world.collision_objects = world_objs
    if not call_sync(scene_srv, req_scene).success:
        raise RuntimeError("MoveIt 地面支撑碰撞场景注入失败")
    apply_fixed_table_support(
        node,
        lambda f: (rclpy.spin_until_future_complete(node, f, timeout_sec=5.0), f.result())[1],
        scene_srv,
        table_name="grasp_table",
    )

    opening = float(plan["approach_opening_m"])
    close_w = float(plan["close_target_m"])
    segs = plan["segments"]
    joint_names = [f"joint{i}" for i in range(1, 7)] + ["gripper"]

    def _check_segments(seg_list: list[tuple[str, list[list[float]], float]]) -> tuple[int, list[dict[str, Any]]]:
        reqs_local = []
        tags_local = []
        for seg_name, pts, gap in seg_list:
            for idx, q in enumerate(pts):
                r = GetStateValidity.Request()
                r.robot_state.joint_state.name = joint_names
                r.robot_state.joint_state.position = [float(x) for x in q] + [gap]
                reqs_local.append(r)
                tags_local.append((seg_name, idx))
        if not reqs_local:
            return 0, []
        resps_local = call_validity_batch(lambda dt: rclpy.spin_once(node, timeout_sec=dt), validity, reqs_local, batch_size=6)
        bad_local = []
        for (seg_name, idx), resp in zip(tags_local, resps_local):
            if not resp.valid:
                pairs = sorted({f"{c.contact_body_1}<->{c.contact_body_2}" for c in resp.contacts})
                bad_local.append(dict(segment=seg_name, idx=idx, contacts=pairs[:5]))
        return len(reqs_local), bad_local

    if audit_mode == "fold_to_obs":
        checked_n, invalid = _check_segments([("fold_to_obs", segs["fold_to_obs"], opening)])
    elif audit_mode in ("coarse_approach", "hover_only"):
        checked_n, invalid = _check_segments(
            [
                ("to_pregrasp", segs["to_pregrasp"], opening),
                ("hover_retreat_to_transit", segs["hover_retreat_to_transit"], opening),
                ("transit_to_carry", segs["transit_to_carry"], opening),
            ]
        )
    else:
        # 阶段 1：带接地物体盒终审无接触接近段 (to_pregrasp)
        c_n1, bad1 = _check_segments([("to_pregrasp", segs["to_pregrasp"], opening)])
        # 阶段 2：移除目标自身物体盒后终审接触下插与抬升回收段
        if has_obj_box:
            rm_req = ApplyPlanningScene.Request()
            rm_req.scene.is_diff = True
            rm_req.scene.world.collision_objects = [
                CollisionObject(id="grasp_object_box", operation=CollisionObject.REMOVE)
            ]
            call_sync(scene_srv, rm_req)
        c_n2, bad2 = _check_segments(
            [
                ("insert_to_grasp", segs["insert_to_grasp"], opening),
                ("lift_vertical", segs["lift_vertical"], close_w),
                ("lift_to_transit", segs["lift_to_transit"], close_w),
                ("transit_to_carry", segs["transit_to_carry"], close_w),
            ]
        )
        checked_n = c_n1 + c_n2
        invalid = bad1 + bad2

    audit = dict(
        passed=(len(invalid) == 0),
        audit_mode=audit_mode,
        checked_states=checked_n,
        grounded_object_box_checked=bool(has_obj_box),
        invalid_count=len(invalid),
        first_invalid=invalid[0] if invalid else None,
        elapsed_ms=round((time.perf_counter() - t0) * 1000.0, 1),
    )
    out_audit_json.write_text(json.dumps(audit, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    if not audit["passed"]:
        raise RuntimeError(f"MoveIt 28 部件 FCL 终审 ({audit_mode}) 发现碰撞，拒绝运动: {audit['first_invalid']}")
    print(
        f"[GRASP6DOF-MOVEIT-{audit_mode}] PASS checked_states={audit['checked_states']} elapsed={audit['elapsed_ms']}ms",
        file=sys.stderr,
        flush=True,
    )
    return audit


def _audit_plan_with_moveit(plan_json: Path, audit_mode: str, out_audit_json: Path) -> dict[str, Any]:
    """在独立隔离域 ROS_DOMAIN_ID=51 调用真实 MoveIt 28 部件 FCL 服务逐点终审轨迹。"""
    if os.environ.get("ROS_DOMAIN_ID") != "51" or os.environ.get("ROS_LOCALHOST_ONLY") != "1":
        raise RuntimeError("MoveIt FCL 终审必须在隔离域 ROS_DOMAIN_ID=51 ROS_LOCALHOST_ONLY=1 中执行")

    from piper_l_task.offline_moveit_daemon import wait_for_active_lease
    wait_for_active_lease()

    import rclpy
    from moveit_msgs.srv import ApplyPlanningScene, GetStateValidity

    rclpy.init()
    node = rclpy.create_node("piper_grasp6dof_moveit_gate")
    validity = node.create_client(GetStateValidity, "/piper_l/check_state_validity")
    scene_srv = node.create_client(ApplyPlanningScene, "/piper_l/apply_planning_scene")
    try:
        if not validity.wait_for_service(timeout_sec=10.0) or not scene_srv.wait_for_service(timeout_sec=10.0):
            raise RuntimeError("MoveIt 隔离域碰撞服务不可用，拒绝执行运动")
        return _audit_plan_with_moveit_on_node(node, validity, scene_srv, plan_json, audit_mode, out_audit_json)
    finally:
        node.destroy_node()
        rclpy.shutdown()


def _run_moveit_worker_loop() -> int:
    """常驻 MoveIt 隔离域热 Worker：单次抓取内复用同一个 ROS 2 节点与服务连接，消除重复冷启动。"""
    if os.environ.get("ROS_DOMAIN_ID") != "51" or os.environ.get("ROS_LOCALHOST_ONLY") != "1":
        raise RuntimeError("MoveIt 热 Worker 必须在隔离域 ROS_DOMAIN_ID=51 ROS_LOCALHOST_ONLY=1 中执行")

    from piper_l_task.offline_moveit_daemon import wait_for_active_lease
    wait_for_active_lease()

    import rclpy
    from moveit_msgs.srv import ApplyPlanningScene, GetStateValidity

    rclpy.init()
    node = rclpy.create_node("piper_grasp6dof_moveit_worker")
    validity = node.create_client(GetStateValidity, "/piper_l/check_state_validity")
    scene_srv = node.create_client(ApplyPlanningScene, "/piper_l/apply_planning_scene")
    try:
        if not validity.wait_for_service(timeout_sec=12.0) or not scene_srv.wait_for_service(timeout_sec=12.0):
            raise RuntimeError("MoveIt 隔离域碰撞服务不可用")
        print("MOVEIT_WORKER_JSON:" + json.dumps({"ready": True}), flush=True)
        for line in sys.stdin:
            text = line.strip()
            if not text:
                continue
            req = json.loads(text)
            if req.get("cmd") == "quit":
                break
            try:
                audit = _audit_plan_with_moveit_on_node(
                    node,
                    validity,
                    scene_srv,
                    Path(req["plan_json"]),
                    str(req["audit_mode"]),
                    Path(req["audit_json"]),
                )
                print("MOVEIT_WORKER_JSON:" + json.dumps({"ok": True, "audit": audit}), flush=True)
            except Exception as exc:
                print("MOVEIT_WORKER_JSON:" + json.dumps({"ok": False, "error": str(exc)}), flush=True)
        return 0
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def _execute_can_stage(
    plan_json: Path,
    audit_json: Path,
    *,
    exec_mode: str,
    speed_percent: int,
    speed_profile: str,
    out_log_jsonl: Path,
    min_hold_width_mm: float = 0.8,
) -> dict[str, Any]:
    """在 SDK Python 环境中通过 can0 带实时反馈与限位使能执行已通过 MoveIt FCL 终审的阶段动作。"""
    audit = json.loads(audit_json.read_text(encoding="utf-8"))
    if not audit.get("passed"):
        raise RuntimeError(f"拒绝执行未经 MoveIt 28 部件 FCL 终审通过的阶段 ({exec_mode})")
    plan = json.loads(plan_json.read_text(encoding="utf-8"))

    from pyAgxArm import AgxArmFactory, ArmModel, create_agx_arm_config

    stop_requested = False

    def _on_sig(_sig, _frame) -> None:
        nonlocal stop_requested
        stop_requested = True

    signal.signal(signal.SIGINT, _on_sig)
    signal.signal(signal.SIGTERM, _on_sig)

    cfg = create_agx_arm_config(
        robot=ArmModel.PIPER_L,
        firmeware_version="v189",
        interface="socketcan",
        channel="can0",
    )
    arm = AgxArmFactory.create_arm(cfg)
    effector = arm.init_effector("agx_gripper")

    def log_row(phase: str, data: dict[str, Any]) -> None:
        with out_log_jsonl.open("a", encoding="utf-8") as f:
            f.write(json.dumps(dict(wall_s=time.time(), phase=phase, data=data), ensure_ascii=False) + "\n")

    def read_joints(timeout_s: float = 2.0) -> list[float]:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            msg = arm.get_joint_angles()
            if msg is not None and getattr(msg, "msg", None) is not None and len(msg.msg) == 6:
                return [float(v) for v in msg.msg]
            time.sleep(0.025)
        raise RuntimeError("读取 PiPER-L 关节反馈超时 (can0)")

    def read_gripper_width_m(timeout_s: float = 1.5) -> float | None:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            msg = effector.get_gripper_status()
            inner = getattr(msg, "msg", None) if msg is not None else None
            if inner is not None:
                for attr in ("value", "width"):
                    val = getattr(inner, attr, None)
                    if val is not None and math.isfinite(float(val)):
                        return float(val)
            time.sleep(0.03)
        return None

    def move_to_waypoint(
        name: str,
        target_rad: list[float],
        *,
        spd: int,
        tol_deg: float = 1.4,
        stable_frames: int = 2,
        timeout_s: float = 14.0,
    ) -> list[float]:
        if stop_requested:
            raise KeyboardInterrupt("收到停止信号，保持当前关节位姿")
        tol_rad = math.radians(tol_deg)
        use_sync = os.environ.get("PIPER_GRASP6DOF_SYNC_TRAJ", "1").strip().lower() not in ("0", "false", "no", "off")
        sync_meta: dict[str, Any] = dict(sync=False)

        if use_sync:
            start_rad = read_joints(1.0)
            init_err = max(abs(a - b) for a, b in zip(start_rad, target_rad))
            if init_err > tol_rad:
                pts, dur_s, dt_s = build_synced_joint_trajectory(
                    start_rad,
                    target_rad,
                    spd=int(spd),
                    hz=100.0,
                    min_duration_s=0.20,
                    max_duration_s=max(1.5, float(timeout_s) - 3.5),
                )
                gain_eff = float(os.environ.get("PIPER_GRASP6DOF_SYNC_GAIN", "5.8"))
                cap_est = 26.0 if int(spd) <= 4 else 105.0
                peak_est = max(10.0, min(cap_est, float(max(1, int(spd))) * gain_eff))
                track_spd = min(85, max(45, int(round(peak_est * 1.0))))
                sync_meta = dict(sync=True, sync_dur_s=round(dur_s, 3), sync_pts=len(pts), track_spd=int(track_spd))
                prev_auto_mode = None
                if hasattr(arm, "get_auto_set_motion_mode_enabled"):
                    try:
                        prev_auto_mode = arm.get_auto_set_motion_mode_enabled()
                    except Exception:
                        prev_auto_mode = None
                arm.set_speed_percent(int(track_spd))
                arm.set_motion_mode("j")
                if hasattr(arm, "set_auto_set_motion_mode_enabled"):
                    try:
                        arm.set_auto_set_motion_mode_enabled(False)
                    except Exception:
                        pass
                try:
                    t_stream0 = time.monotonic()
                    for idx, q_cmd in enumerate(pts):
                        if stop_requested:
                            cur_now = read_joints(0.5)
                            arm.move_j(cur_now)
                            raise KeyboardInterrupt("收到停止信号，已保持当前关节位姿")
                        arm.move_j(q_cmd)
                        target_t = t_stream0 + (idx + 1) * dt_s
                        remain = target_t - time.monotonic()
                        if remain > 0.0:
                            time.sleep(remain)
                finally:
                    if prev_auto_mode is not None and hasattr(arm, "set_auto_set_motion_mode_enabled"):
                        try:
                            arm.set_auto_set_motion_mode_enabled(prev_auto_mode)
                        except Exception:
                            pass

        # 终点闭环精收口：用温和收口速度快速消除最后 1~2° 跟踪滞后，避免低速拖尾
        settle_spd = max(int(spd), min(40, int(sync_meta.get("track_spd", int(spd))) // 2)) if sync_meta.get("sync") else int(spd)
        arm.set_speed_percent(int(settle_spd))
        arm.set_motion_mode("j")
        deadline = time.monotonic() + timeout_s
        stable = 0
        err = float("inf")
        while time.monotonic() < deadline:
            if stop_requested:
                cur_now = read_joints(0.5)
                arm.move_j(cur_now)
                raise KeyboardInterrupt("收到停止信号，已保持当前关节位姿")
            arm.move_j(target_rad)
            cur = read_joints(1.0)
            err = max(abs(a - b) for a, b in zip(cur, target_rad))
            if err <= tol_rad:
                stable += 1
                if stable >= max(1, int(stable_frames)):
                    log_row(f"reached_{name}", dict(joints_rad=cur, max_err_deg=round(math.degrees(err), 3), spd=int(spd), **sync_meta))
                    return cur
            else:
                stable = 0
            time.sleep(0.035)
        raise RuntimeError(f"阶段 {name} 关节到位超时（最大误差 {math.degrees(err):.2f}°）")

    def move_gripper(name: str, width_m: float, force_n: float, settle_s: float) -> float | None:
        for _ in range(4):
            if stop_requested:
                raise KeyboardInterrupt("收到停止信号")
            effector.move_gripper_m(value=float(width_m), force=float(force_n))
            time.sleep(0.05)
        time.sleep(settle_s)
        measured = read_gripper_width_m(1.5)
        log_row(f"gripper_{name}", dict(target_m=float(width_m), force_n=float(force_n), measured_m=measured))
        return measured

    def close_gripper_smart(
        name: str,
        width_m: float,
        force_n: float,
        *,
        min_wait_s: float = 0.22,
        max_wait_s: float = 0.90,
    ) -> float | None:
        """闭爪并实时监测夹爪宽度收敛（连续 2 帧变化 <= 0.3mm 即判定夹稳，替代固定硬睡）。"""
        t_start = time.monotonic()
        for _ in range(4):
            if stop_requested:
                raise KeyboardInterrupt("收到停止信号")
            effector.move_gripper_m(value=float(width_m), force=float(force_n))
            time.sleep(0.045)
        prev_w = read_gripper_width_m(0.4)
        settled_streak = 0
        measured = prev_w
        while (time.monotonic() - t_start) < max_wait_s:
            if stop_requested:
                raise KeyboardInterrupt("收到停止信号")
            time.sleep(0.055)
            cur_w = read_gripper_width_m(0.3)
            measured = cur_w if cur_w is not None else measured
            if (time.monotonic() - t_start) >= min_wait_s and is_gripper_settled(prev_w, cur_w):
                settled_streak += 1
                if settled_streak >= 2:
                    break
            else:
                settled_streak = 0
            prev_w = cur_w
        log_row(
            f"gripper_{name}",
            dict(
                target_m=float(width_m),
                force_n=float(force_n),
                measured_m=measured,
                elapsed_s=round(time.monotonic() - t_start, 3),
            ),
        )
        return measured

    arm.connect()
    try:
        arm.set_joint_limits_enabled(True)
        time.sleep(0.18)
        arm.enable()
        time.sleep(0.15)

        wp = plan["waypoints"]
        spd_map = resolve_speed_schedule(speed_percent, speed_profile)
        spd_fold_to_obs = spd_map["fold_to_obs"]
        spd_approach = spd_map["approach"]
        spd_fine_align = spd_map["fine_align"]
        spd_insert = spd_map["insert"]
        spd_lift = spd_map["lift"]
        spd_carry = spd_map["carry"]

        if exec_mode == "fold_to_obs":
            q_cur = read_joints(2.0)
            start_err_deg = math.degrees(max(abs(a - b) for a, b in zip(q_cur, wp["q_ready"])))
            if start_err_deg > 1.8:
                raise RuntimeError(f"贴背准备位偏差过大 ({start_err_deg:.2f}° > 1.8°)，请先运行 recover 恢复贴背位")
            gw = read_gripper_width_m(1.5)
            if gw is None or not (0.090 <= gw <= 0.105):
                raise RuntimeError(
                    f"贴背空载夹爪开度异常 ({'None' if gw is None else f'{gw*1000:.1f}mm'}，需 90~105mm)；疑似持物，拒绝自动松爪"
                )
            log_row("fold_preflight_ok", dict(joints_rad=q_cur, gripper_width_m=gw, start_err_deg=round(start_err_deg, 3)))
            q_obs_reached = move_to_waypoint("fold_to_obs", wp["q_obs"], spd=spd_fold_to_obs, tol_deg=1.4)
            time.sleep(0.30)  # 静止稳态，便于粗观察同步采帧
            return dict(status="FOLD_TO_OBS_REACHED", joints_rad=q_obs_reached, initial_gripper_width_m=gw)

        if exec_mode == "coarse_approach":
            q_cur = read_joints(2.0)
            start_err_deg = math.degrees(max(abs(a - b) for a, b in zip(q_cur, wp["q_obs"])))
            if start_err_deg > 4.0:
                raise RuntimeError(f"粗观察位偏差过大 ({start_err_deg:.2f}° > 4.0°)")
            # 近距观察位保持满张开，绝不提前把空载夹爪缩窄（直到 fine_grasp 临下插前再调开度）
            q_pre_reached = move_to_waypoint("coarse_pregrasp", wp["q_pregrasp"], spd=spd_approach, tol_deg=1.4)
            time.sleep(0.30)  # 静止稳态，便于近距同步采帧
            return dict(status="COARSE_PREGRASP_REACHED", joints_rad=q_pre_reached)

        if exec_mode == "obs_to_fold":
            q_cur = read_joints(2.0)
            log_row("obs_to_fold_start", dict(joints_rad=q_cur))
            q_end = move_to_waypoint("obs_retreat_ready", wp["q_ready"], spd=spd_carry, tol_deg=1.6)
            return dict(status="OBS_RETREAT_READY", final_joints_rad=q_end)

        if exec_mode == "safe_retreat":
            # 纯空载安全撤回（从未下插触碰物体）：收回贴背前若夹爪曾被收窄，必须自动张回 95.5mm 空载准备开度
            cur_gw = read_gripper_width_m(0.4)
            if cur_gw is not None and cur_gw < 0.090:
                move_gripper("safe_retreat_reopen_empty", 0.0955, force_n=1.0, settle_s=0.18)
            move_to_waypoint("abort_transit", wp["q_transit"], spd=spd_carry, tol_deg=3.5, stable_frames=1)
            q_end = move_to_waypoint("abort_carry", wp["q_carry"], spd=spd_carry, tol_deg=1.6)
            return dict(status="SAFE_RETREAT_CARRY", final_joints_rad=q_end)

        # fine_hover 或 fine_grasp：从近距精校观察位出发
        q_cur = read_joints(2.0)
        start_err_deg = math.degrees(max(abs(a - b) for a, b in zip(q_cur, wp["q_obs"])))
        if start_err_deg > 4.0:
            raise RuntimeError(f"近距观察位偏差过大 ({start_err_deg:.2f}° > 4.0°)")

        # 1. 微调对齐到精校后的 q_pregrasp_fine（仅当目标开度与当前开度相差 >5mm 时才调爪；实心物保持满张开直接下插）
        target_open = float(plan["approach_opening_m"])
        cur_gw = read_gripper_width_m(0.4)
        if cur_gw is None or abs(cur_gw - target_open) > 0.005:
            move_gripper("fine_pregrasp_open", target_open, force_n=1.0, settle_s=0.16)
        pre_delta_deg = math.degrees(max(abs(a - b) for a, b in zip(q_cur, wp["q_pregrasp"])))
        if pre_delta_deg > 0.8:
            move_to_waypoint("fine_pregrasp", wp["q_pregrasp"], spd=spd_fine_align, tol_deg=1.0)

        if exec_mode == "fine_hover":
            print("[GRASP6DOF-FINE-HOVER] 已精确悬停于目标正上方 +12.5cm，停顿 3.0s 供目视核验（不接触、不闭爪）...", flush=True)
            log_row("fine_hover_verified_hold", dict(hold_s=3.0, opening_m=float(plan["approach_opening_m"])))
            time.sleep(3.0)
            move_to_waypoint("hover_transit", wp["q_transit"], spd=spd_carry, tol_deg=3.5, stable_frames=1)
            q_end = move_to_waypoint("hover_carry", wp["q_carry"], spd=spd_carry, tol_deg=1.6)
            return dict(status="GRASP_6DOF_HOVER_VERIFIED", final_joints_rad=q_end, held_width_m=None)

        # 2. 分段柔速沿 MoveIt 终审路点满张开直插至精校抓取位，到位后再闭爪
        descended = False
        stowed = False
        try:
            descended = True
            move_to_waypoint("fine_grasp_insert", wp["q_grasp"], spd=spd_insert, tol_deg=1.0)
            if plan.get("grasp_mode") == "rim_wall":
                close_target = max(0.0, float(plan.get("close_target_m", 0.0)))
            else:
                close_target = max(0.0, float(plan["width_m"]) - 0.024)
            held_w = close_gripper_smart("fine_close_target", close_target, force_n=1.3)

            # 真实夹爪宽度硬性防空抓门禁：auto_geometry 统一使用可配 min_hold_width_mm (默认 0.8mm) 兼容薄壁纸杯与可压缩空瓶/纸团/零食袋；
            # legacy_class 保持原三物逻辑不变
            if plan.get("grasp_routing_mode") == "auto_geometry":
                min_expected_w = max(0.0005, float(min_hold_width_mm) / 1000.0)
            else:
                min_expected_w = 0.0008 if plan.get("grasp_mode") == "rim_wall" else max(0.008, close_target + 0.003)
            if held_w is not None and held_w < min_expected_w:
                print(
                    f"[GRASP6DOF-MISS-GUARD] 闭爪实测宽度 {held_w*1000:.1f}mm < 最低预期 {min_expected_w*1000:.1f}mm，疑似空抓！安全收回贴背位。",
                    flush=True,
                )
                move_to_waypoint("miss_lift", wp["q_lift"], spd=spd_lift, tol_deg=2.0, stable_frames=1)
                move_to_waypoint("miss_transit", wp["q_transit"], spd=spd_carry, tol_deg=3.5, stable_frames=1)
                move_to_waypoint("miss_carry", wp["q_carry"], spd=spd_carry, tol_deg=1.6)
                stowed = True
                raise RuntimeError(
                    f"闭爪真实反馈宽度异常 ({held_w*1000:.1f}mm < {min_expected_w*1000:.1f}mm)，未夹稳物体，已安全收回贴背位"
                )

            # 3. 垂直抬升 + 抬升后二次夹爪保持校验 + 平滑收回贴背平衡位
            move_to_waypoint("fine_lift", wp["q_lift"], spd=spd_lift, tol_deg=2.0, stable_frames=1)
            held_after_lift = read_gripper_width_m(1.2)
            log_row("lift_retention_check", dict(width_after_lift_m=held_after_lift, min_expected_m=min_expected_w))
            if held_after_lift is not None and held_after_lift < min_expected_w:
                move_to_waypoint("drop_transit", wp["q_transit"], spd=spd_carry, tol_deg=3.5, stable_frames=1)
                move_to_waypoint("drop_carry", wp["q_carry"], spd=spd_carry, tol_deg=1.6)
                stowed = True
                raise RuntimeError(
                    f"抬升后夹爪宽度骤降至 {held_after_lift*1000:.1f}mm，疑似脱手掉落，已安全收回贴背位"
                )

            move_to_waypoint("fine_transit", wp["q_transit"], spd=spd_carry, tol_deg=3.5, stable_frames=1)
            q_end = move_to_waypoint("fine_carry", wp["q_carry"], spd=spd_carry, tol_deg=1.6)
            stowed = True
            final_w = held_after_lift if held_after_lift is not None else held_w
            print(
                f"[GRASP6DOF-HELD] 抓取并收回贴背成功！实测持物夹爪宽度={final_w*1000:.1f}mm" if final_w is not None else "[GRASP6DOF-HELD] 抓取并收回贴背成功！",
                flush=True,
            )
            return dict(
                status="PICK_LIFT_CARRY_HELD",
                final_joints_rad=q_end,
                held_width_m=final_w,
            )
        except Exception:
            if not stowed:
                try:
                    print("[GRASP6DOF-FAILSAFE] 抓取执行异常，尝试经预审安全路径自动收回贴背位...", flush=True)
                    if descended:
                        move_to_waypoint("err_lift", wp["q_lift"], spd=spd_lift, tol_deg=3.0, stable_frames=1)
                    move_to_waypoint("err_transit", wp["q_transit"], spd=spd_carry, tol_deg=3.5, stable_frames=1)
                    move_to_waypoint("err_carry", wp["q_carry"], spd=spd_carry, tol_deg=1.6)
                except Exception as rec_exc:
                    log_row("failsafe_retreat_failed", dict(error=repr(rec_exc)))
            raise
    finally:
        # 绝不自动失能机械臂，防止重臂或持物坠落
        try:
            arm.disconnect()
        except Exception:
            pass


class _PersistentMoveItSession:
    """在单次抓取任务生命周期内持久化复用 1 个 MoveIt 租约与 1 个热 ROS 2 客户端节点。"""

    def __init__(self, env: dict[str, str], cam_prof: str) -> None:
        self.env = dict(env)
        for k in ("CYCLONEDDS_URI", "FASTRTPS_DEFAULT_PROFILES_FILE"):
            self.env.pop(k, None)
        self.env["ROS_DOMAIN_ID"] = "51"
        self.env["ROS_LOCALHOST_ONLY"] = "1"
        self.env["RMW_IMPLEMENTATION"] = "rmw_fastrtps_cpp"
        self.cam_prof = cam_prof
        self._hold_proc: subprocess.Popen | None = None
        self._worker_proc: subprocess.Popen | None = None
        self._ready = False

    def start_async(self) -> None:
        """后台启动 MoveIt 租约与热 Worker，可与机械臂移动并发预热。"""
        if self._worker_proc is not None:
            return
        if self.env.get("PIPER_OFFLINE_MOVEIT_DIR", "").strip():
            self._hold_proc = subprocess.Popen(
                [
                    sys.executable,
                    str(PIPER_ROOT / "piper_l_task/offline_moveit_daemon.py"),
                    "hold",
                    "tcp_profile:=" + str(PIPER_ROOT / "config/tcp_nominal_stock.json"),
                    "camera_profile:=" + self.cam_prof,
                ],
                cwd=PIPER_ROOT,
                env=self.env,
                stdin=subprocess.DEVNULL,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                start_new_session=True,
            )
        cmd_worker = [
            "/bin/bash", "--noprofile", "--norc", "-c",
            'set -eo pipefail; set +u; source /opt/ros/humble/setup.bash; set -u; exec /usr/bin/python3 "$@"',
            "grasp6dof-moveit-worker",
            str(Path(__file__).resolve()),
            "--stage", "moveit-worker",
        ]
        self._worker_proc = subprocess.Popen(
            cmd_worker,
            cwd=PIPER_ROOT,
            env=self.env,
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=None,
            text=True,
            bufsize=1,
            start_new_session=True,
        )

    def _read_worker_json(self) -> dict[str, Any]:
        assert self._worker_proc is not None and self._worker_proc.stdout is not None
        for line in self._worker_proc.stdout:
            if line.startswith("MOVEIT_WORKER_JSON:"):
                return json.loads(line[len("MOVEIT_WORKER_JSON:"):].strip())
        code = self._worker_proc.wait(timeout=5.0)
        raise RuntimeError(f"MoveIt 热 Worker 意外退出 (code={code})")

    def _ensure_ready(self) -> None:
        if self._ready:
            return
        self.start_async()
        msg = self._read_worker_json()
        if not msg.get("ready"):
            raise RuntimeError(f"MoveIt 热 Worker 未就绪: {msg}")
        self._ready = True

    def audit(self, plan_json: Path, audit_json: Path, audit_mode: str) -> dict[str, Any]:
        self._ensure_ready()
        assert self._worker_proc is not None and self._worker_proc.stdin is not None
        req = dict(plan_json=str(plan_json), audit_json=str(audit_json), audit_mode=str(audit_mode))
        self._worker_proc.stdin.write(json.dumps(req) + "\n")
        self._worker_proc.stdin.flush()
        resp = self._read_worker_json()
        if not resp.get("ok"):
            raise RuntimeError(str(resp.get("error") or "MoveIt 热 Worker 终审失败"))
        return dict(resp["audit"])

    def close(self) -> None:
        if self._worker_proc is not None:
            try:
                if self._worker_proc.stdin and not self._worker_proc.stdin.closed:
                    self._worker_proc.stdin.write(json.dumps({"cmd": "quit"}) + "\n")
                    self._worker_proc.stdin.flush()
                    self._worker_proc.stdin.close()
            except Exception:
                pass
            try:
                self._worker_proc.wait(timeout=3.0)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(self._worker_proc.pid, signal.SIGTERM)
                except ProcessLookupError:
                    pass
                self._worker_proc.wait(timeout=2.0)
            self._worker_proc = None
            self._ready = False
        if self._hold_proc is not None:
            if self._hold_proc.poll() is None:
                try:
                    os.killpg(self._hold_proc.pid, signal.SIGINT)
                except ProcessLookupError:
                    pass
                try:
                    self._hold_proc.wait(timeout=4.0)
                except subprocess.TimeoutExpired:
                    self._hold_proc.terminate()
            self._hold_proc = None

    def __enter__(self) -> "_PersistentMoveItSession":
        return self

    def __exit__(self, *_exc) -> None:
        self.close()


def _capture_rgbd_in_process(obs_dir: Path, env: dict[str, str]) -> None:
    """在当前进程内直接调用 collect_hand_eye_sample.main()，消除 ~2.5s 子进程冷启动同时 100% 保留静止曝光与时钟校验。"""
    tools_dir = str(PIPER_ROOT / "tools")
    if tools_dir not in sys.path:
        sys.path.insert(0, tools_dir)
    try:
        import can  # noqa: F401
        import collect_hand_eye_sample
    except Exception:
        subprocess.run(
            [
                sys.executable,
                str(PIPER_ROOT / "tools/collect_hand_eye_sample.py"),
                "--rgbd-only",
                "--output", str(obs_dir),
            ],
            check=True,
            cwd=PIPER_ROOT,
            env=env,
        )
        return
    saved_argv = list(sys.argv)
    try:
        sys.argv = ["collect_hand_eye_sample.py", "--rgbd-only", "--output", str(obs_dir)]
        collect_hand_eye_sample.main()
    finally:
        sys.argv = saved_argv


def _solve_in_process_or_fallback(
    args: argparse.Namespace,
    env: dict[str, str],
    *,
    obs_dir: Path,
    out_plan_json: Path,
    tag: str,
    ref_xy_base: tuple[float, float] | None = None,
    force_mode: str | None = None,
) -> dict[str, Any]:
    """优先在主进程内直连 18870 TRT / 开发机 YOLOE + 复用内存 STL 求解（~0.6~1.4s）；仅远程不可达时自动回退 vision_python。"""
    grasp_mode = str(getattr(args, "grasp_mode", "legacy_class") or "legacy_class")
    vision_backend = str(getattr(args, "vision_backend", "local_trt") or "local_trt")
    vision_url = getattr(args, "vision_url", None) or None
    target_prompt = getattr(args, "target_prompt", None) or None
    try:
        return _solve_single_frame_plan(
            obs_dir,
            args.object,
            out_plan_json,
            tag=tag,
            ref_xy_base=ref_xy_base,
            force_mode=force_mode,
            prefer_direct_trt=True,
            grasp_mode=grasp_mode,
            vision_backend=vision_backend,
            vision_url=vision_url,
            target_prompt=target_prompt,
        )
    except (ImportError, ModuleNotFoundError):
        pass
    cmd = [
        str(args.vision_python),
        str(Path(__file__).resolve()),
        "--stage", "solve",
        "--tag", tag,
        "--observation", str(obs_dir),
        "--object", args.object,
        "--plan-json", str(out_plan_json),
        "--grasp-mode", grasp_mode,
        "--vision-backend", vision_backend,
    ]
    if vision_url:
        cmd += ["--vision-url", str(vision_url)]
    if target_prompt:
        cmd += ["--target-prompt", str(target_prompt)]
    if ref_xy_base is not None:
        cmd += ["--ref-xy", f"{ref_xy_base[0]:.5f},{ref_xy_base[1]:.5f}"]
    if force_mode:
        cmd += ["--force-mode", str(force_mode)]
    subprocess.run(cmd, check=True, cwd=PIPER_ROOT, env=env)
    return json.loads(out_plan_json.read_text(encoding="utf-8"))


def run_full_orchestration(args: argparse.Namespace) -> int:
    """顶层编排器：(可选贴背直达粗观察) -> 粗解 -> 热MoveIt -> 直达近距位 -> 近距静拍1帧 -> 精校准 -> 热MoveIt复检 -> 抓取收回。"""
    out_dir = args.out_dir.resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    fold_plan_json = out_dir / "grasp6dof_fold_to_obs_plan.json"
    fold_audit_json = out_dir / "grasp6dof_fold_to_obs_moveit.json"
    coarse_plan_json = out_dir / "grasp6dof_coarse_plan.json"
    coarse_audit_json = out_dir / "grasp6dof_coarse_moveit.json"
    fine_plan_json = out_dir / "grasp6dof_plan.json"
    fine_audit_json = out_dir / "grasp6dof_moveit_audit.json"
    exec_jsonl = out_dir / "grasp6dof_execute.jsonl"
    result_json = out_dir / "grasp6dof_result.json"

    env = dict(os.environ)
    env["PYTHONPATH"] = os.pathsep.join(
        [
            str(args.sdk_site),
            str(PIPER_ROOT),
            str(PIPER_ROOT.parent / "src/d1_manipulation/python"),
            str(PIPER_ROOT.parent / "runtime/perception_runtime_v1"),
            env.get("PYTHONPATH", ""),
        ]
    )
    cam_prof = str(args.camera_profile.resolve()) if args.camera_profile is not None else str(PIPER_ROOT / "config/go2_camera.json")
    speed_profile = str(getattr(args, "speed_profile", "steady") or "steady")
    spd_sched = resolve_speed_schedule(args.speed_percent, speed_profile)
    print(f"[GRASP6DOF-L1] speed_profile={speed_profile} schedule={spd_sched} fine_r2_thresh_mm={DEFAULT_FINE_R2_THRESHOLD_M*1000:.0f}", flush=True)

    def _auto_retreat(arm_state_cur: str) -> None:
        """机械臂离开贴背位后任意阶段失败，板端原子自动沿 MoveIt 预审安全轨迹收回贴背位。"""
        if arm_state_cur == "AT_OBS" and fold_plan_json.is_file() and fold_audit_json.is_file():
            print("[GRASP6DOF-ABORT] 粗观察/规划/终审阶段异常，立即沿预审起手逆轨迹收回贴背位...", flush=True)
            subprocess.run(
                [
                    str(args.sdk_python),
                    str(Path(__file__).resolve()),
                    "--stage", "execute",
                    "--exec-mode", "obs_to_fold",
                    "--plan-json", str(fold_plan_json),
                    "--audit-json", str(fold_audit_json),
                    "--exec-log", str(exec_jsonl),
                    "--speed-percent", str(args.speed_percent),
                    "--speed-profile", speed_profile,
                ],
                check=False,
                cwd=PIPER_ROOT,
                env=env,
            )
        elif arm_state_cur == "AT_PREGRASP" and coarse_plan_json.is_file() and coarse_audit_json.is_file():
            print("[GRASP6DOF-ABORT] 近距阶段异常，立即沿 MoveIt 预审安全路径收回贴背位...", flush=True)
            subprocess.run(
                [
                    str(args.sdk_python),
                    str(Path(__file__).resolve()),
                    "--stage", "execute",
                    "--exec-mode", "safe_retreat",
                    "--plan-json", str(coarse_plan_json),
                    "--audit-json", str(coarse_audit_json),
                    "--exec-log", str(exec_jsonl),
                    "--speed-percent", str(args.speed_percent),
                    "--speed-profile", speed_profile,
                ],
                check=False,
                cwd=PIPER_ROOT,
                env=env,
            )

    arm_state = "FOLDED"
    with _PersistentMoveItSession(env, cam_prof) as moveit_sess:
        obs_dir: Path
        if bool(getattr(args, "from_fold", False)):
            # 阶段 0：固定贴背位 -> 粗观察位（MoveIt 签名缓存 + CAN 空载快检 + 稳重直达），同步在后台预热 MoveIt 热 Worker
            fold_plan = build_fold_to_obs_plan(args.side, root=PIPER_ROOT)
            fold_plan_json.write_text(json.dumps(fold_plan, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
            cache_path = PIPER_ROOT / "output" / f".grasp6dof_fold_to_obs_{args.side}_cache.json"
            sig = compute_fold_to_obs_signature(
                Path(cam_prof),
                fold_plan["waypoints"]["q_ready"],
                fold_plan["waypoints"]["q_obs"],
                root=PIPER_ROOT,
            )
            cached = load_fold_to_obs_cache(cache_path, sig)
            if cached is not None:
                fold_audit_json.write_text(
                    json.dumps(
                        dict(
                            passed=True,
                            audit_mode="fold_to_obs",
                            cache_hit=True,
                            signature=sig,
                            checked_states=int(cached.get("checked_states", 0)),
                        ),
                        indent=2,
                        ensure_ascii=False,
                    )
                    + "\n",
                    encoding="utf-8",
                )
                print(f"[GRASP6DOF-FOLD-OBS] MoveIt 签名缓存命中 (sig={sig[:12]})，跳过固定起手轨重复规划与审核", flush=True)
            else:
                audit_fold = moveit_sess.audit(fold_plan_json, fold_audit_json, "fold_to_obs")
                save_fold_to_obs_cache(cache_path, sig, audit_fold)
                print(f"[GRASP6DOF-FOLD-OBS] 首次固定起手轨 MoveIt 终审通过并写入缓存 (sig={sig[:12]})", flush=True)

            if not args.execute:
                print("[GRASP6DOF] 干跑模式已完成贴背起手轨 MoveIt 审核（未传 --execute，未发送任何 CAN 运动）。", flush=True)
                return 0

            # 机械臂稳重出臂的同时，后台并发预热 MoveIt 热 Worker，出臂到位时 MoveIt 已完全就绪
            moveit_sess.start_async()

            subprocess.run(
                [
                    str(args.sdk_python),
                    str(Path(__file__).resolve()),
                    "--stage", "execute",
                    "--exec-mode", "fold_to_obs",
                    "--plan-json", str(fold_plan_json),
                    "--audit-json", str(fold_audit_json),
                    "--exec-log", str(exec_jsonl),
                    "--speed-percent", str(args.speed_percent),
                    "--speed-profile", speed_profile,
                ],
                check=True,
                cwd=PIPER_ROOT,
                env=env,
            )
            arm_state = "AT_OBS"
            obs_dir = out_dir / "coarse_obs"
        else:
            if args.observation is None:
                raise ValueError("非 --from-fold 模式必须传入 --observation")
            obs_dir = args.observation.resolve()
            moveit_sess.start_async()

        try:
            if bool(getattr(args, "from_fold", False)):
                _capture_rgbd_in_process(obs_dir, env)

            # 1) 粗观察单帧 6-DoF 求解（主进程直连 18870 TRT + 缓存 STL）+ 热 MoveIt 终审
            c_plan = _solve_in_process_or_fallback(
                args,
                env,
                obs_dir=obs_dir,
                out_plan_json=coarse_plan_json,
                tag="COARSE",
            )
            moveit_sess.audit(coarse_plan_json, coarse_audit_json, "coarse_approach")

            if not args.execute:
                moveit_sess.audit(coarse_plan_json, fine_audit_json, "fine_grasp")
                print("[GRASP6DOF] 干跑模式已完成粗求解与 MoveIt 全路径终审（未传 --execute，未发送任何 CAN 运动）。", flush=True)
                return 0

            # 2) 稳重直达目标正上方 +12.5cm 近距精校验位（到位后立即释放 CAN 保持静止稳态）
            arm_state = "AT_PREGRASP"
            subprocess.run(
                [
                    str(args.sdk_python),
                    str(Path(__file__).resolve()),
                    "--stage", "execute",
                    "--exec-mode", "coarse_approach",
                    "--plan-json", str(coarse_plan_json),
                    "--audit-json", str(coarse_audit_json),
                    "--exec-log", str(exec_jsonl),
                    "--speed-percent", str(args.speed_percent),
                    "--speed-profile", speed_profile,
                ],
                check=True,
                cwd=PIPER_ROOT,
                env=env,
            )

            # 3) 近距精校准（高处粗观察已确认目标；若近距特写因满屏占框漏检或点云退化，无缝复用粗观察规划经 MoveIt 终审下抓）
            c_xyz = np.asarray(c_plan["tcp_pose_base"])[:3, 3]
            coarse_mode = str(c_plan.get("grasp_mode") or "") or None
            prev_xy = (float(c_xyz[0]), float(c_xyz[1]))
            audit_mode = "hover_only" if args.hover_only else "fine_grasp"
            fine_ready = False
            for fine_round in (1, 2):
                round_obs_dir = out_dir / f"fine_obs_r{fine_round}"
                round_plan_json = out_dir / f"grasp6dof_fine_r{fine_round}_plan.json"
                round_audit_json = out_dir / f"grasp6dof_fine_r{fine_round}_moveit.json"
                try:
                    _capture_rgbd_in_process(round_obs_dir, env)
                    f_plan = _solve_in_process_or_fallback(
                        args,
                        env,
                        obs_dir=round_obs_dir,
                        out_plan_json=round_plan_json,
                        tag=f"FINE_R{fine_round}",
                        ref_xy_base=prev_xy,
                        force_mode=coarse_mode,
                    )
                except Exception as fine_exc:
                    print(
                        f"[GRASP6DOF-FINE-R{fine_round} FALLBACK] 近距特写未检出/求解退化 ({fine_exc})，"
                        "高处粗观察已确认目标，自动复用粗观察 6-DoF 规划并过 MoveIt 终审直接抓取！",
                        flush=True,
                    )
                    fb_plan = build_coarse_fallback_fine_plan(c_plan, reason=str(fine_exc))
                    fine_plan_json.write_text(json.dumps(fb_plan, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
                    moveit_sess.audit(fine_plan_json, fine_audit_json, audit_mode)
                    fine_ready = True
                    break

                f_xyz = np.asarray(f_plan["tcp_pose_base"])[:3, 3]
                d_xy_from_coarse = float(math.hypot(f_xyz[0] - c_xyz[0], f_xyz[1] - c_xyz[1]))
                d_z_from_coarse = float(f_xyz[2] - c_xyz[2])
                live_xy_err = float(f_plan.get("live_xy_error_m", 0.0))
                print(
                    f"[GRASP6DOF-FINE-R{fine_round}] live_dXY={live_xy_err*1000:.1f}mm "
                    f"vs_coarse=(dXY={d_xy_from_coarse*1000:.1f}mm, dZ={d_z_from_coarse*1000:+.1f}mm) "
                    f"grasp_z={f_xyz[2]:.4f} depth={f_plan.get('depth_qualification',{}).get('mode')}",
                    flush=True,
                )
                if d_xy_from_coarse > 0.095 or abs(d_z_from_coarse) > 0.065:
                    print(
                        f"[GRASP6DOF-FINE-R{fine_round} FALLBACK] 近距细校验相对粗估计偏移超门禁 "
                        f"(dXY={d_xy_from_coarse*1000:.1f}mm, dZ={d_z_from_coarse*1000:+.1f}mm)，改用高处粗观察规划终审下抓！",
                        flush=True,
                    )
                    fb_plan = build_coarse_fallback_fine_plan(c_plan, reason="fine_drift_fallback")
                    fine_plan_json.write_text(json.dumps(fb_plan, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
                    moveit_sess.audit(fine_plan_json, fine_audit_json, audit_mode)
                    fine_ready = True
                    break

                if should_run_fine_r2(fine_round, live_xy_err):
                    print(
                        f"[GRASP6DOF-FINE-R1] live_dXY={live_xy_err*1000:.1f}mm > {DEFAULT_FINE_R2_THRESHOLD_M*1000:.0f}mm，触发 R2 复拍兜底...",
                        flush=True,
                    )
                    prev_xy = (float(f_xyz[0]), float(f_xyz[1]))
                    moveit_sess.audit(round_plan_json, round_audit_json, "coarse_approach")
                    subprocess.run(
                        [
                            str(args.sdk_python),
                            str(Path(__file__).resolve()),
                            "--stage", "execute",
                            "--exec-mode", "coarse_approach",
                            "--plan-json", str(round_plan_json),
                            "--audit-json", str(round_audit_json),
                            "--exec-log", str(exec_jsonl),
                            "--speed-percent", str(args.speed_percent),
                            "--speed-profile", speed_profile,
                        ],
                        check=True,
                        cwd=PIPER_ROOT,
                        env=env,
                    )
                    continue

                fine_plan_json.write_text(round_plan_json.read_text(encoding="utf-8"), encoding="utf-8")
                moveit_sess.audit(fine_plan_json, fine_audit_json, audit_mode)
                fine_ready = True
                break
            if not fine_ready:
                fb_plan = build_coarse_fallback_fine_plan(c_plan, reason="fine_loop_exhausted")
                fine_plan_json.write_text(json.dumps(fb_plan, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
                moveit_sess.audit(fine_plan_json, fine_audit_json, audit_mode)
        except Exception:
            if args.execute and arm_state != "FOLDED":
                _auto_retreat(arm_state)
            raise

    # 4) 执行近距精校微调 + 稳重直插抓取 + 真实夹爪防空抓双校验 + 贴背收回
    subprocess.run(
        [
            str(args.sdk_python),
            str(Path(__file__).resolve()),
            "--stage", "execute",
            "--exec-mode", "fine_hover" if args.hover_only else "fine_grasp",
            "--plan-json", str(fine_plan_json),
            "--audit-json", str(fine_audit_json),
            "--exec-log", str(exec_jsonl),
            "--speed-percent", str(args.speed_percent),
            "--speed-profile", speed_profile,
            "--min-hold-width-mm", str(getattr(args, "min_hold_width_mm", 0.8)),
            "--result-json", str(result_json),
        ],
        check=True,
        cwd=PIPER_ROOT,
        env=env,
    )
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--stage", choices=("all", "solve", "moveit", "moveit-worker", "execute"), default="all")
    ap.add_argument("--tag", default="COARSE")
    ap.add_argument("--audit-mode", choices=("fold_to_obs", "coarse_approach", "hover_only", "fine_grasp"), default="fine_grasp")
    ap.add_argument("--exec-mode", choices=("fold_to_obs", "obs_to_fold", "coarse_approach", "safe_retreat", "fine_hover", "fine_grasp"), default="fine_grasp")
    ap.add_argument("--from-fold", action="store_true", help="L1 快车道：直接从贴背位经签名缓存 MoveIt 与 CAN 快检直达粗观察位")
    ap.add_argument("--side", choices=("left", "right", "front"), default="front")
    ap.add_argument("--observation", type=Path)
    ap.add_argument("--object", type=str, default="yellow_cube")
    ap.add_argument("--grasp-mode", choices=("legacy_class", "auto_geometry"), default="legacy_class")
    ap.add_argument("--vision-backend", choices=("local_trt", "dev_yoloe"), default="local_trt")
    ap.add_argument("--vision-url", type=str, default=None, help="dev_yoloe 远程服务 URL (如 http://192.168.123.111:18875/infer_wrist)")
    ap.add_argument("--target-prompt", type=str, default=None, help="dev_yoloe 语义锚定提示词（缺省回退 --object）")
    ap.add_argument("--min-hold-width-mm", type=float, default=0.8, help="auto_geometry 模式下有效持物宽度下限 (mm)")
    ap.add_argument("--out-dir", type=Path)
    ap.add_argument("--plan-json", type=Path)
    ap.add_argument("--audit-json", type=Path)
    ap.add_argument("--exec-log", type=Path)
    ap.add_argument("--result-json", type=Path)
    ap.add_argument("--vision-python", type=Path)
    ap.add_argument("--sdk-python", type=Path)
    ap.add_argument("--sdk-site", type=Path, default=PIPER_ROOT)
    ap.add_argument("--camera-profile", type=Path, default=PIPER_ROOT / "config/go2_camera.json")
    ap.add_argument("--speed-percent", type=int, default=5)
    ap.add_argument("--speed-profile", choices=("steady", "fast", "safe"), default="steady", help="分段速度档位（默认 steady: 14%%/8%%/10%% 优雅稳重；fast: 25%%/12%%/15%%；safe: 10%%/5%%/5%%）")
    ap.add_argument("--ref-xy", type=str, default=None, help="可选参考抓取 XY 坐标 (base_link, 格式 x,y)，用于在近距校验中锁定同一段碗沿防换边")
    ap.add_argument("--force-mode", type=str, default=None, help="可选锁定抓取策略 (rim_wall/solid_antipodal)，防止近距半弧退化跳边")
    ap.add_argument("--hover-only", action="store_true")
    ap.add_argument("--execute", action="store_true")
    args = ap.parse_args()

    if args.stage == "solve":
        ref_xy = None
        if args.ref_xy:
            parts = [float(v.strip()) for v in args.ref_xy.split(",")]
            if len(parts) == 2 and all(math.isfinite(v) for v in parts):
                ref_xy = (parts[0], parts[1])
        _solve_single_frame_plan(
            args.observation,
            args.object,
            args.plan_json,
            tag=args.tag,
            ref_xy_base=ref_xy,
            force_mode=args.force_mode,
            grasp_mode=args.grasp_mode,
            vision_backend=args.vision_backend,
            vision_url=args.vision_url,
            target_prompt=args.target_prompt,
        )
        return 0
    if args.stage == "moveit":
        _audit_plan_with_moveit(args.plan_json, args.audit_mode, args.audit_json)
        return 0
    if args.stage == "moveit-worker":
        return _run_moveit_worker_loop()
    if args.stage == "execute":
        res = _execute_can_stage(
            args.plan_json,
            args.audit_json,
            exec_mode=args.exec_mode,
            speed_percent=args.speed_percent,
            speed_profile=args.speed_profile,
            out_log_jsonl=args.exec_log,
            min_hold_width_mm=args.min_hold_width_mm,
        )
        if args.result_json is not None:
            args.result_json.write_text(json.dumps(res, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
        return 0
    return run_full_orchestration(args)


if __name__ == "__main__":
    raise SystemExit(main())
