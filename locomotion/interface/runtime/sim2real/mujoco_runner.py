"""MuJoCo sim-to-sim validation for the exported Go2 policy.

The simulator uses Unitree's official Go2 MJCF and the same observation,
action, clipping, blend-in, and target-rate pipeline as the real-robot runner.
It deliberately does not use DDS, so it cannot accidentally address a robot.
"""

from __future__ import annotations

import csv
import hashlib
import json
import math
import shutil
import subprocess
import time
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any, Optional

import numpy as np

from .contract import (
    ACTION_SCALE,
    DEFAULT_Q,
    JOINT_NAMES,
    POLICY_CONTRACT,
    SAFE_Q_MAX,
    SAFE_Q_MIN,
    joint_target_to_equivalent_action,
    raw_action_to_joint_target,
)
from .policy import (
    NumpyPolicy,
    build_observation,
    projected_gravity_from_wxyz,
    slew_velocity_command,
)
from .runner import FIX_STAND_CROUCH_Q, FIX_STAND_NEUTRAL_Q


UNITREE_MUJOCO_COMMIT = "ae6a8403e272733e9996ef59990880330496177f"
UNITREE_MUJOCO_TREE_SHA256 = (
    "258bacc2ace223524a3536a61bfbc29e662fbffb3843779c1c72eee13eea28f9"
)
UNITREE_GO2_SCENE_SHA256 = (
    "6c1fda780e7883665d1c84113b9275b6d448f586a8b1c110e438a37417cbccd0"
)
UNITREE_GO2_XML_SHA256 = (
    "2014a3d76e30f17ab9447d8a67bd015291f74fa4d71ae30d005f1a32bd693d4b"
)
EXPECTED_ACTUATORS = tuple(name.removesuffix("_joint") for name in JOINT_NAMES)
EXPECTED_POSITION_SENSORS = tuple(f"{name.removesuffix('_joint')}_pos" for name in JOINT_NAMES)
EXPECTED_VELOCITY_SENSORS = tuple(f"{name.removesuffix('_joint')}_vel" for name in JOINT_NAMES)
TRAINING_EFFORT_LIMIT = 23.5
TRAINING_SATURATION_EFFORT = 23.5
TRAINING_VELOCITY_LIMIT = 30.0


@dataclass(frozen=True)
class MujocoValidationConfig:
    project_root: Path
    scene_path: Path
    duration_s: float = 15.0
    command_profile: str = "commands"
    initial_state: str = "training_reset"
    action_pipeline: str = "deployment"
    real_log_path: Optional[Path] = None
    headless: bool = True
    flat_ground: bool = True
    video_path: Optional[Path] = None
    video_fps: int = 30
    video_width: int = 1280
    video_height: int = 720
    seed: int = 7
    kp: float = 25.0
    kd: float = 0.5
    simulation_dt: float = 0.005
    policy_blend_s: float = 0.5
    policy_handover_kd: float = 1.0
    fix_stand_stage_s: float = 3.0
    post_fix_stand_settle_s: float = 2.0
    action_command_limit: float = 3.8
    action_abort_limit: float = 6.0
    max_q_step_per_policy_tick: float = 0.75
    command_linear_slew_rate: float = 2.0
    command_yaw_slew_rate: float = 2.0
    fall_height_m: float = 0.16
    fall_tilt_deg: float = 75.0
    max_tracking_error_rad: float = 1.20
    tracking_error_grace_s: float = 1.0
    scripted_stand_s: float = 3.0
    scripted_forward_s: float = 5.0
    scripted_yaw_s: float = 5.0
    scripted_stop_s: float = 3.0
    scripted_forward_vx: float = 0.50
    scripted_yaw_wz: float = 0.30
    benchmark_warmup_s: float = 1.0
    benchmark_command_s: float = 1.0
    benchmark_stop_s: float = 1.0
    benchmark_vx: float = 0.0
    benchmark_wz: float = 0.0
    video_label: Optional[str] = None
    output_dir: Optional[Path] = None
    policy_model_path: Optional[Path] = None
    policy_weights_path: Optional[Path] = None
    policy_model_sha256: Optional[str] = None
    policy_weights_sha256: Optional[str] = None
    policy_label: str = "deployment"
    previous_action_feedback: str = "raw_after_blend"
    blend_before_joint_limit: bool = True
    safe_calf_lower_rad: float = -2.45
    safe_calf_upper_rad: float = -0.83776


@dataclass
class ValidationMetrics:
    policy_ticks: int = 0
    physics_steps: int = 0
    max_abs_observation: float = 0.0
    max_abs_raw_action: float = 0.0
    max_abs_joint_speed: float = 0.0
    max_abs_torque: float = 0.0
    max_tracking_error_rad: float = 0.0
    max_tracking_error_after_grace_rad: float = 0.0
    max_tilt_deg: float = 0.0
    min_base_height_m: float = math.inf
    actor_clip_ticks: int = 0
    joint_target_clip_ticks: int = 0
    post_blend_rate_limit_ticks: int = 0
    handover_actor_clip_ticks: int = 0
    handover_joint_target_clip_ticks: int = 0
    max_joint_target_clip_rad: float = 0.0
    max_handover_joint_target_clip_rad: float = 0.0
    torque_saturation_steps: int = 0
    joint_limit_violation_steps: int = 0
    fall_time_s: Optional[float] = None
    nonfinite_detected: bool = False
    action_abort_detected: bool = False
    forward_vx_mean_m_s: Optional[float] = None
    lateral_vy_mean_m_s: Optional[float] = None
    yaw_wz_mean_rad_s: Optional[float] = None
    stop_planar_speed_mean_m_s: Optional[float] = None
    stop_abs_wz_mean_rad_s: Optional[float] = None
    final_x_m: float = 0.0
    final_y_m: float = 0.0
    benchmark_completed: Optional[bool] = None
    benchmark_actual_duration_s: Optional[float] = None
    benchmark_dx_m: Optional[float] = None
    benchmark_dy_m: Optional[float] = None
    benchmark_planar_displacement_m: Optional[float] = None
    benchmark_forward_displacement_m: Optional[float] = None
    benchmark_yaw_delta_rad: Optional[float] = None
    benchmark_mean_forward_m_s: Optional[float] = None
    benchmark_mean_yaw_rad_s: Optional[float] = None


@dataclass
class ValidationReport:
    result: str
    safety_pass: bool
    deployment_fidelity_pass: bool
    failures: list[str]
    warnings: list[str]
    metrics: dict[str, Any]
    metadata: dict[str, Any]
    telemetry_csv: str
    report_json: str = ""
    video_file: Optional[str] = None
    video_frames: int = 0
    replay: Optional[dict[str, Any]] = None


class _GStreamerVideoRecorder:
    """Encode MuJoCo RGB frames directly to H.264 MP4."""

    def __init__(
        self,
        mujoco,
        model,
        output_path: Path,
        fps: int,
        width: int,
        height: int,
        label: Optional[str] = None,
    ) -> None:
        executable = shutil.which("gst-launch-1.0")
        if executable is None:
            raise RuntimeError("录制 MP4 需要系统命令 gst-launch-1.0")
        if fps <= 0 or width <= 0 or height <= 0:
            raise ValueError("视频 fps、宽度和高度必须为正数")
        output_path.parent.mkdir(parents=True, exist_ok=True)
        self.output_path = output_path
        self.fps = fps
        self.next_frame_time = 0.0
        self.frames = 0
        model.vis.global_.offwidth = max(int(model.vis.global_.offwidth), width)
        model.vis.global_.offheight = max(int(model.vis.global_.offheight), height)
        self.renderer = mujoco.Renderer(model, height=height, width=width)
        self.camera = mujoco.MjvCamera()
        mujoco.mjv_defaultCamera(self.camera)
        self.camera.type = mujoco.mjtCamera.mjCAMERA_TRACKING
        self.camera.trackbodyid = mujoco.mj_name2id(
            model, mujoco.mjtObj.mjOBJ_BODY, "base_link"
        )
        self.camera.distance = 2.2
        self.camera.azimuth = 135.0
        self.camera.elevation = -18.0
        pipeline = [
            executable,
            "-q",
            "fdsrc",
            "fd=0",
            "!",
            "rawvideoparse",
            "format=rgb",
            f"width={width}",
            f"height={height}",
            f"framerate={fps}/1",
            "!",
            "videoconvert",
        ]
        if label:
            pipeline.extend(
                [
                    "!",
                    "textoverlay",
                    f"text={label}",
                    "valignment=bottom",
                    "halignment=center",
                    "font-desc=Sans Bold 18",
                    "shaded-background=true",
                ]
            )
        pipeline.extend(
            [
                "!",
                "video/x-raw,format=I420",
                "!",
                "timeoverlay",
                "valignment=top",
                "halignment=left",
                "!",
                "x264enc",
                "speed-preset=veryfast",
                "tune=zerolatency",
                "bitrate=6000",
                f"key-int-max={fps * 2}",
                "!",
                "mp4mux",
                "faststart=true",
                "!",
                "filesink",
                f"location={output_path}",
            ]
        )
        self.process = subprocess.Popen(
            pipeline,
            stdin=subprocess.PIPE,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.PIPE,
        )

    def capture(self, data, elapsed_s: float) -> None:
        if elapsed_s + 1.0e-9 < self.next_frame_time:
            return
        self.renderer.update_scene(data, camera=self.camera)
        frame = self.renderer.render()
        if self.process.stdin is None:
            raise RuntimeError("视频编码器 stdin 不可用")
        try:
            self.process.stdin.write(np.ascontiguousarray(frame).tobytes())
        except BrokenPipeError as exc:
            raise RuntimeError("GStreamer 视频编码器提前退出") from exc
        self.frames += 1
        self.next_frame_time += 1.0 / self.fps

    def close(self) -> None:
        self.renderer.close()
        if self.process.stdin is not None:
            self.process.stdin.close()
        stderr = b"" if self.process.stderr is None else self.process.stderr.read()
        return_code = self.process.wait()
        if return_code != 0:
            detail = stderr.decode("utf-8", errors="replace").strip()
            raise RuntimeError(f"GStreamer 视频编码失败 ({return_code}): {detail}")


def _import_mujoco():
    try:
        import mujoco
    except ImportError as exc:
        raise RuntimeError(
            "缺少 mujoco==3.3.6。请先在项目目录运行 ./setup_sim2sim.sh。"
        ) from exc
    return mujoco


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _checkout_tree_sha256(repo: Path) -> str:
    """Hash a vendored checkout without requiring nested Git metadata."""
    digest = hashlib.sha256()
    paths = sorted(
        (
            path
            for path in repo.rglob("*")
            if path.is_file() and ".git" not in path.relative_to(repo).parts
        ),
        key=lambda path: path.relative_to(repo).as_posix(),
    )
    for path in paths:
        digest.update(path.relative_to(repo).as_posix().encode("utf-8"))
        digest.update(b"\0")
        digest.update(hashlib.sha256(path.read_bytes()).digest())
    return digest.hexdigest()


def verify_official_model_checkout(scene_path: Path) -> dict[str, str]:
    repo = scene_path.parents[2]
    model_xml = scene_path.parent / "go2.xml"
    if not scene_path.is_file() or not model_xml.is_file():
        raise FileNotFoundError(f"缺少官方 Go2 MJCF: {scene_path}")
    tree_sha256 = _checkout_tree_sha256(repo)
    scene_sha256 = _sha256(scene_path)
    model_sha256 = _sha256(model_xml)
    if tree_sha256 != UNITREE_MUJOCO_TREE_SHA256:
        raise RuntimeError(
            "Unitree MuJoCo 文件树与固定上游提交不匹配，"
            "拒绝给出可复现的验证结论。"
            f"\n期望: {UNITREE_MUJOCO_TREE_SHA256}\n实际: {tree_sha256}"
        )
    if (
        scene_sha256 != UNITREE_GO2_SCENE_SHA256
        or model_sha256 != UNITREE_GO2_XML_SHA256
    ):
        raise RuntimeError("Unitree Go2 scene.xml/go2.xml 哈希不匹配")
    return {
        "unitree_mujoco_commit": UNITREE_MUJOCO_COMMIT,
        "unitree_mujoco_tree_sha256": tree_sha256,
        "scene_sha256": scene_sha256,
        "go2_xml_sha256": model_sha256,
    }


def _object_names(mujoco, model, object_type, count: int) -> tuple[str, ...]:
    return tuple(
        mujoco.mj_id2name(model, object_type, index) or "" for index in range(count)
    )


def verify_mujoco_contract(mujoco, model) -> dict[str, Any]:
    actuator_names = _object_names(mujoco, model, mujoco.mjtObj.mjOBJ_ACTUATOR, model.nu)
    sensor_names = _object_names(mujoco, model, mujoco.mjtObj.mjOBJ_SENSOR, model.nsensor)
    expected_sensor_prefix = EXPECTED_POSITION_SENSORS + EXPECTED_VELOCITY_SENSORS
    if actuator_names != EXPECTED_ACTUATORS:
        raise RuntimeError(
            "官方 MuJoCo actuator 顺序与实机策略合同不一致。"
            f"\n期望: {EXPECTED_ACTUATORS}\n实际: {actuator_names}"
        )
    if sensor_names[:24] != expected_sensor_prefix:
        raise RuntimeError(
            "官方 MuJoCo 关节传感器顺序与实机策略合同不一致。"
            f"\n期望前缀: {expected_sensor_prefix}\n实际前缀: {sensor_names[:24]}"
        )
    for name in ("imu_quat", "imu_gyro"):
        if name not in sensor_names:
            raise RuntimeError(f"官方 Go2 MJCF 缺少传感器: {name}")
    if model.nu != POLICY_CONTRACT.action_size:
        raise RuntimeError(f"MuJoCo actuator 数量应为 12，实际为 {model.nu}")
    return {
        "actuator_names": list(actuator_names),
        "position_sensor_names": list(sensor_names[:12]),
        "velocity_sensor_names": list(sensor_names[12:24]),
    }


def _configure_flat_ground(mujoco, model) -> int:
    """Disable collision on the official scene's demo obstacles."""
    disabled = 0
    for geom_id in range(model.ngeom):
        is_world_box = (
            int(model.geom_bodyid[geom_id]) == 0
            and int(model.geom_type[geom_id]) == int(mujoco.mjtGeom.mjGEOM_BOX)
        )
        if is_world_box and float(model.geom_pos[geom_id, 0]) > 1.0:
            model.geom_contype[geom_id] = 0
            model.geom_conaffinity[geom_id] = 0
            model.geom_rgba[geom_id, 3] = 0.0
            disabled += 1
    return disabled


def _sensor(mujoco, model, data, name: str) -> np.ndarray:
    sensor_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SENSOR, name)
    if sensor_id < 0:
        raise RuntimeError(f"MuJoCo sensor 不存在: {name}")
    address = int(model.sensor_adr[sensor_id])
    dimension = int(model.sensor_dim[sensor_id])
    return np.asarray(data.sensordata[address : address + dimension], dtype=np.float32).copy()


def _joint_state(mujoco, model, data) -> tuple[np.ndarray, np.ndarray]:
    q = np.asarray(
        [_sensor(mujoco, model, data, name)[0] for name in EXPECTED_POSITION_SENSORS],
        dtype=np.float32,
    )
    dq = np.asarray(
        [_sensor(mujoco, model, data, name)[0] for name in EXPECTED_VELOCITY_SENSORS],
        dtype=np.float32,
    )
    return q, dq


def _set_joint_positions(mujoco, model, data, q: np.ndarray) -> None:
    q = np.asarray(q, dtype=np.float64)
    if q.shape != (12,):
        raise ValueError(f"初始关节角必须为 (12,)，实际为 {q.shape}")
    for name, value in zip(JOINT_NAMES, q):
        joint_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
        if joint_id < 0:
            raise RuntimeError(f"MuJoCo joint 不存在: {name}")
        data.qpos[int(model.jnt_qposadr[joint_id])] = float(value)


def _read_real_log_state(path: Path) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    with path.open(newline="", encoding="utf-8") as stream:
        reader = csv.DictReader(stream)
        row = next(reader, None)
    if row is None:
        raise RuntimeError(f"实机日志没有数据行: {path}")
    try:
        q_error = np.asarray([float(row[f"obs_{i}"]) for i in range(9, 21)], dtype=np.float32)
        dq = np.asarray([float(row[f"obs_{i}"]) / 0.05 for i in range(21, 33)], dtype=np.float32)
        gravity = np.asarray([float(row[f"obs_{i}"]) for i in range(3, 6)], dtype=np.float64)
    except (KeyError, TypeError, ValueError) as exc:
        raise RuntimeError(f"日志缺少 45 维策略 observation: {path}") from exc

    # The stored observation contains projected gravity, not the complete
    # quaternion. Construct the zero-yaw quaternion with the same roll/pitch.
    gx, gy, gz = gravity
    pitch = math.asin(float(np.clip(gx, -1.0, 1.0)))
    roll = math.atan2(float(-gy), float(-gz))
    cr, sr = math.cos(roll / 2.0), math.sin(roll / 2.0)
    cp, sp = math.cos(pitch / 2.0), math.sin(pitch / 2.0)
    quat = np.asarray([cr * cp, sr * cp, cr * sp, -sr * sp], dtype=np.float64)
    return DEFAULT_Q + q_error, dq, quat


def _set_joint_velocities(mujoco, model, data, dq: np.ndarray) -> None:
    dq = np.asarray(dq, dtype=np.float64)
    if dq.shape != (12,):
        raise ValueError(f"初始关节速度必须为 (12,)，实际为 {dq.shape}")
    for name, value in zip(JOINT_NAMES, dq):
        joint_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
        if joint_id < 0:
            raise RuntimeError(f"MuJoCo joint 不存在: {name}")
        data.qvel[int(model.jnt_dofadr[joint_id])] = float(value)


def _initialize_state(mujoco, model, data, config: MujocoValidationConfig) -> None:
    mujoco.mj_resetData(model, data)
    data.qpos[:3] = np.asarray([0.0, 0.0, 0.40], dtype=np.float64)
    data.qpos[3:7] = np.asarray([1.0, 0.0, 0.0, 0.0], dtype=np.float64)
    data.qvel[:] = 0.0

    if config.initial_state == "training_reset":
        initial_q = DEFAULT_Q
    elif config.initial_state == "official_home":
        initial_q = np.asarray([0.0, 0.9, -1.8] * 4, dtype=np.float32)
        data.qpos[2] = 0.27
    elif config.initial_state == "real_log":
        if config.real_log_path is None:
            raise ValueError("initial_state=real_log 时必须提供 real_log_path")
        initial_q, initial_dq, quat = _read_real_log_state(config.real_log_path)
        data.qpos[2] = 0.34
        data.qpos[3:7] = quat
        _set_joint_velocities(mujoco, model, data, initial_dq)
    else:
        raise ValueError(f"未知初态: {config.initial_state}")

    _set_joint_positions(mujoco, model, data, initial_q)
    mujoco.mj_forward(model, data)


def _command_at(
    t: float,
    duration: float,
    profile: str,
    *,
    scripted_stand_s: float = 3.0,
    scripted_forward_s: float = 5.0,
    scripted_yaw_s: float = 5.0,
    scripted_forward_vx: float = 0.50,
    scripted_yaw_wz: float = 0.30,
    benchmark_warmup_s: float = 1.0,
    benchmark_command_s: float = 1.0,
    benchmark_vx: float = 0.0,
    benchmark_wz: float = 0.0,
) -> np.ndarray:
    if profile == "stand":
        return np.zeros(3, dtype=np.float32)
    if profile == "harness_script":
        forward_start = scripted_stand_s
        yaw_start = forward_start + scripted_forward_s
        stop_start = yaw_start + scripted_yaw_s
        if t < forward_start or t >= stop_start:
            return np.zeros(3, dtype=np.float32)
        if t < yaw_start:
            return np.asarray([scripted_forward_vx, 0.0, 0.0], dtype=np.float32)
        return np.asarray([0.0, 0.0, scripted_yaw_wz], dtype=np.float32)
    if profile in {"benchmark_forward", "benchmark_yaw"}:
        command_end = benchmark_warmup_s + benchmark_command_s
        if t < benchmark_warmup_s or t >= command_end:
            return np.zeros(3, dtype=np.float32)
        return np.asarray([benchmark_vx, 0.0, benchmark_wz], dtype=np.float32)
    if profile == "forward_yaw":
        phase = 0.0 if duration <= 0.0 else t / duration
        if phase < 0.15 or phase >= 0.85:
            return np.zeros(3, dtype=np.float32)
        if phase < 0.50:
            return np.asarray([0.30, 0.0, 0.0], dtype=np.float32)
        return np.asarray([0.0, 0.0, 0.25], dtype=np.float32)
    if profile in ("forward", "lateral", "yaw"):
        phase = 0.0 if duration <= 0.0 else t / duration
        if phase < 0.20 or phase >= 0.80:
            return np.zeros(3, dtype=np.float32)
        if profile == "forward":
            return np.asarray([0.30, 0.0, 0.0], dtype=np.float32)
        if profile == "lateral":
            return np.asarray([0.0, 0.15, 0.0], dtype=np.float32)
        return np.asarray([0.0, 0.0, 0.25], dtype=np.float32)
    if profile != "commands":
        raise ValueError(f"未知命令场景: {profile}")
    phase = 0.0 if duration <= 0.0 else t / duration
    if phase < 0.15:
        return np.zeros(3, dtype=np.float32)
    if phase < 0.45:
        return np.asarray([0.30, 0.0, 0.0], dtype=np.float32)
    if phase < 0.65:
        return np.asarray([0.0, 0.15, 0.0], dtype=np.float32)
    if phase < 0.85:
        return np.asarray([0.0, 0.0, 0.25], dtype=np.float32)
    return np.zeros(3, dtype=np.float32)


def _tilt_degrees(quaternion_wxyz: np.ndarray) -> float:
    gravity = projected_gravity_from_wxyz(quaternion_wxyz)
    return math.degrees(math.acos(float(np.clip(-gravity[2], -1.0, 1.0))))


def _yaw_radians(quaternion_wxyz: np.ndarray) -> float:
    w, x, y, z = np.asarray(quaternion_wxyz, dtype=np.float64)
    return math.atan2(
        2.0 * (w * z + x * y),
        1.0 - 2.0 * (y * y + z * z),
    )


def _world_vector_to_body(
    quaternion_wxyz: np.ndarray, vector_world: np.ndarray
) -> np.ndarray:
    w, x, y, z = np.asarray(quaternion_wxyz, dtype=np.float64)
    rotation_body_to_world = np.asarray(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )
    return (
        rotation_body_to_world.T @ np.asarray(vector_world, dtype=np.float64)
    ).astype(np.float32)


def _tracking_phase(
    t: float,
    duration: float,
    profile: str,
    *,
    scripted_stand_s: float = 3.0,
    scripted_forward_s: float = 5.0,
    scripted_yaw_s: float = 5.0,
    scripted_stop_s: float = 3.0,
    benchmark_warmup_s: float = 1.0,
    benchmark_command_s: float = 1.0,
    benchmark_stop_s: float = 1.0,
) -> Optional[str]:
    if duration <= 0.0:
        return None
    if profile == "harness_script":
        forward_start = scripted_stand_s
        forward_end = forward_start + scripted_forward_s
        yaw_end = forward_end + scripted_yaw_s
        stop_end = yaw_end + scripted_stop_s
        if forward_start + 0.4 * scripted_forward_s <= t < forward_end:
            return "forward"
        if forward_end + 0.4 * scripted_yaw_s <= t < yaw_end:
            return "yaw"
        if yaw_end + 0.5 * scripted_stop_s <= t <= stop_end:
            return "stop"
        return None
    if profile in {"benchmark_forward", "benchmark_yaw"}:
        command_end = benchmark_warmup_s + benchmark_command_s
        stop_end = command_end + benchmark_stop_s
        tracking_start = benchmark_warmup_s + min(
            0.4, 0.4 * benchmark_command_s
        )
        if tracking_start <= t < command_end:
            return "forward" if profile == "benchmark_forward" else "yaw"
        if command_end + 0.5 * benchmark_stop_s <= t <= stop_end:
            return "stop"
        return None
    phase = t / duration
    if profile == "forward_yaw":
        if 0.30 <= phase < 0.50:
            return "forward"
        if 0.65 <= phase < 0.85:
            return "yaw"
        if 0.925 <= phase <= 1.0:
            return "stop"
        return None
    if profile in ("forward", "lateral", "yaw"):
        if 0.50 <= phase < 0.80:
            return profile
        if 0.90 <= phase <= 1.0:
            return "stop"
        return None
    if 0.30 <= phase < 0.45:
        return "forward"
    if 0.55 <= phase < 0.65:
        return "lateral"
    if 0.75 <= phase < 0.85:
        return "yaw"
    if 0.925 <= phase <= 1.0:
        return "stop"
    return None


def _mechanical_joint_limits(mujoco, model) -> tuple[np.ndarray, np.ndarray]:
    lower = np.empty(12, dtype=np.float32)
    upper = np.empty(12, dtype=np.float32)
    for index, name in enumerate(JOINT_NAMES):
        joint_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
        lower[index], upper[index] = model.jnt_range[joint_id]
    return lower, upper


def _pd_step(
    mujoco,
    model,
    data,
    target_q: np.ndarray,
    config: MujocoValidationConfig,
    metrics: ValidationMetrics,
    kd: Optional[float] = None,
) -> None:
    q, dq = _joint_state(mujoco, model, data)
    applied_kd = config.kd if kd is None else kd
    torque_unclipped = config.kp * (target_q - q) - applied_kd * dq
    # Match Isaac Lab's DCMotor exactly: a four-quadrant torque-speed curve,
    # with the configured continuous and stall torque both equal to 23.5 Nm.
    velocity_for_limit = np.clip(
        dq,
        -TRAINING_VELOCITY_LIMIT
        * (1.0 + TRAINING_EFFORT_LIMIT / TRAINING_SATURATION_EFFORT),
        TRAINING_VELOCITY_LIMIT
        * (1.0 + TRAINING_EFFORT_LIMIT / TRAINING_SATURATION_EFFORT),
    )
    max_torque = np.minimum(
        TRAINING_SATURATION_EFFORT
        * (1.0 - velocity_for_limit / TRAINING_VELOCITY_LIMIT),
        TRAINING_EFFORT_LIMIT,
    )
    min_torque = np.maximum(
        TRAINING_SATURATION_EFFORT
        * (-1.0 - velocity_for_limit / TRAINING_VELOCITY_LIMIT),
        -TRAINING_EFFORT_LIMIT,
    )
    torque = np.clip(torque_unclipped, min_torque, max_torque)
    if np.any(torque != torque_unclipped):
        metrics.torque_saturation_steps += 1
    data.ctrl[:] = torque
    metrics.max_abs_torque = max(metrics.max_abs_torque, float(np.max(np.abs(torque))))
    mujoco.mj_step(model, data)
    metrics.physics_steps += 1


def _run_fix_stand_transition(
    mujoco,
    model,
    data,
    config: MujocoValidationConfig,
    metrics: ValidationMetrics,
    viewer,
) -> np.ndarray:
    current, _ = _joint_state(mujoco, model, data)
    targets = (FIX_STAND_CROUCH_Q, FIX_STAND_NEUTRAL_Q, DEFAULT_Q)
    steps = max(1, int(round(config.fix_stand_stage_s / config.simulation_dt)))
    for target in targets:
        start = current.copy()
        for step in range(steps):
            alpha = (step + 1) / steps
            blend = alpha * alpha * (3.0 - 2.0 * alpha)
            current = (1.0 - blend) * start + blend * target
            _pd_step(
                mujoco,
                model,
                data,
                current,
                config,
                metrics,
                kd=max(config.kd, 1.0),
            )
            if viewer is not None and step % 4 == 0:
                viewer.sync()
                time.sleep(config.simulation_dt * 4.0)
    settle_steps = max(
        0, int(round(config.post_fix_stand_settle_s / config.simulation_dt))
    )
    for step in range(settle_steps):
        _pd_step(
            mujoco,
            model,
            data,
            DEFAULT_Q,
            config,
            metrics,
            kd=config.policy_handover_kd,
        )
        if viewer is not None and step % 4 == 0:
            viewer.sync()
            time.sleep(config.simulation_dt * 4.0)
    return DEFAULT_Q.copy()


def replay_policy_log(policy: NumpyPolicy, log_path: Path) -> dict[str, Any]:
    rows = 0
    max_abs_error = 0.0
    with log_path.open(newline="", encoding="utf-8") as stream:
        for row in csv.DictReader(stream):
            try:
                observation = np.asarray(
                    [float(row[f"obs_{index}"]) for index in range(45)], dtype=np.float32
                )
                recorded = np.asarray(
                    [float(row[f"raw_action_{index}"]) for index in range(12)],
                    dtype=np.float32,
                )
            except (KeyError, TypeError, ValueError):
                continue
            inferred = policy.infer(observation)
            max_abs_error = max(max_abs_error, float(np.max(np.abs(inferred - recorded))))
            rows += 1
    if rows == 0:
        raise RuntimeError(f"日志中没有可回放的 observation/action: {log_path}")
    tolerance = 5.0e-5
    return {
        "path": str(log_path),
        "rows": rows,
        "max_abs_action_error": max_abs_error,
        "tolerance": tolerance,
        "pass": max_abs_error <= tolerance,
    }


def run_mujoco_validation(
    config: MujocoValidationConfig,
    replay_log_path: Optional[Path] = None,
) -> ValidationReport:
    if config.duration_s <= 0.0:
        raise ValueError("duration_s 必须大于 0")
    if config.action_pipeline not in ("training", "deployment"):
        raise ValueError("action_pipeline 必须是 training 或 deployment")
    if config.previous_action_feedback not in (
        "applied",
        "raw",
        "raw_after_blend",
    ):
        raise ValueError(
            "previous_action_feedback 必须是 applied、raw 或 raw_after_blend"
        )
    if not 0.0 < config.action_command_limit < config.action_abort_limit:
        raise ValueError("action_command_limit 必须小于 action_abort_limit")
    if not 0.01 <= config.max_q_step_per_policy_tick <= 1.0:
        raise ValueError("max_q_step_per_policy_tick 必须在 0.01 到 1.0rad")
    if config.command_linear_slew_rate <= 0.0 or config.command_yaw_slew_rate <= 0.0:
        raise ValueError("command slew rate 必须大于 0")
    if not -2.7227 <= config.safe_calf_lower_rad <= -2.4:
        raise ValueError("safe_calf_lower_rad 必须位于机械下限 -2.7227 到 -2.4")
    if not -0.9 <= config.safe_calf_upper_rad <= -0.83776:
        raise ValueError("safe_calf_upper_rad 必须位于 -0.9 到机械上限 -0.83776")
    benchmark_profile = config.command_profile in {
        "benchmark_forward",
        "benchmark_yaw",
    }
    if benchmark_profile:
        if (
            config.benchmark_warmup_s < 0.0
            or config.benchmark_command_s <= 0.0
            or config.benchmark_stop_s <= 0.0
        ):
            raise ValueError("benchmark 的 warmup/command/stop 时间配置无效")
        expected_duration = (
            config.benchmark_warmup_s
            + config.benchmark_command_s
            + config.benchmark_stop_s
        )
        if not math.isclose(config.duration_s, expected_duration, abs_tol=1.0e-9):
            raise ValueError(
                "benchmark duration_s 必须等于 warmup + command + stop"
            )
        if config.command_profile == "benchmark_forward" and (
            config.benchmark_vx == 0.0 or config.benchmark_wz != 0.0
        ):
            raise ValueError("benchmark_forward 必须配置非零 vx 且 wz=0")
        if config.command_profile == "benchmark_yaw" and (
            config.benchmark_wz == 0.0 or config.benchmark_vx != 0.0
        ):
            raise ValueError("benchmark_yaw 必须配置非零 wz 且 vx=0")
    if not math.isclose(
        config.simulation_dt * round((1.0 / POLICY_CONTRACT.policy_hz) / config.simulation_dt),
        1.0 / POLICY_CONTRACT.policy_hz,
        abs_tol=1.0e-9,
    ):
        raise ValueError("simulation_dt 必须能整除 50 Hz 策略周期")

    checkout_metadata = verify_official_model_checkout(config.scene_path)
    mujoco = _import_mujoco()
    model = mujoco.MjModel.from_xml_path(str(config.scene_path))
    model.opt.timestep = config.simulation_dt
    disabled_obstacles = _configure_flat_ground(mujoco, model) if config.flat_ground else 0
    data = mujoco.MjData(model)
    model_contract = verify_mujoco_contract(mujoco, model)
    policy_model_path = config.policy_model_path or (
        config.project_root / "models" / "go2_mlp_policy.pt"
    )
    policy_weights_path = config.policy_weights_path or (
        config.project_root / "models" / "go2_mlp_policy_weights.npz"
    )
    policy_model_sha256 = config.policy_model_sha256 or POLICY_CONTRACT.model_sha256
    policy_weights_sha256 = (
        config.policy_weights_sha256 or POLICY_CONTRACT.numpy_weights_sha256
    )
    policy = NumpyPolicy(
        policy_weights_path,
        policy_model_path,
        model_sha256=policy_model_sha256,
        numpy_weights_sha256=policy_weights_sha256,
    )
    replay = replay_policy_log(policy, replay_log_path) if replay_log_path else None
    safe_q_min = SAFE_Q_MIN.copy()
    safe_q_min[2::3] = config.safe_calf_lower_rad
    safe_q_max = SAFE_Q_MAX.copy()
    safe_q_max[2::3] = config.safe_calf_upper_rad

    _initialize_state(mujoco, model, data, config)
    metrics = ValidationMetrics()
    lower_limit, upper_limit = _mechanical_joint_limits(mujoco, model)
    viewer = None
    video_recorder = None
    video_frames = 0
    if not config.headless:
        try:
            import mujoco.viewer
        except ImportError as exc:
            raise RuntimeError("当前 MuJoCo 安装不包含 viewer") from exc
        viewer = mujoco.viewer.launch_passive(model, data)

    output_dir = config.output_dir or (config.project_root / "logs")
    output_dir.mkdir(parents=True, exist_ok=True)
    timestamp = time.strftime("%Y%m%d_%H%M%S")
    run_name = (
        f"sim2sim_{timestamp}_{config.initial_state}_"
        f"{config.action_pipeline}_{config.command_profile}"
    )
    telemetry_path = output_dir / f"{run_name}.csv"
    report_path = output_dir / f"{run_name}.json"
    target_q = DEFAULT_Q.copy()
    previous_raw_action = np.zeros(12, dtype=np.float32)
    failures: list[str] = []
    warnings: list[str] = []
    physics_per_policy = int(round((1.0 / POLICY_CONTRACT.policy_hz) / config.simulation_dt))
    tracking_samples: dict[str, list[tuple[float, float, float]]] = {
        "forward": [],
        "lateral": [],
        "yaw": [],
        "stop": [],
    }
    benchmark_start_xy: Optional[np.ndarray] = None
    benchmark_end_xy: Optional[np.ndarray] = None
    benchmark_start_yaw: Optional[float] = None
    benchmark_previous_yaw: Optional[float] = None
    benchmark_yaw_delta = 0.0
    benchmark_actual_duration = 0.0
    benchmark_completed = False

    try:
        if config.initial_state == "official_home":
            target_q = _run_fix_stand_transition(
                mujoco, model, data, config, metrics, viewer
            )

        policy_start = float(data.time)
        if config.video_path is not None:
            video_recorder = _GStreamerVideoRecorder(
                mujoco,
                model,
                config.video_path,
                config.video_fps,
                config.video_width,
                config.video_height,
                config.video_label,
            )
            video_recorder.capture(data, 0.0)
        applied_command = np.zeros(3, dtype=np.float32)
        with telemetry_path.open("w", newline="", encoding="utf-8") as stream:
            writer = csv.writer(stream)
            writer.writerow(
                [
                    "time_s",
                    "cmd_vx",
                    "cmd_vy",
                    "cmd_wz",
                    "actual_vx",
                    "actual_vy",
                    "actual_wz",
                    "base_height_m",
                    "tilt_deg",
                ]
                + [f"q_{index}" for index in range(12)]
                + [f"dq_{index}" for index in range(12)]
                + [f"raw_action_{index}" for index in range(12)]
                + [f"target_q_{index}" for index in range(12)]
                + [f"torque_{index}" for index in range(12)]
            )

            while float(data.time) - policy_start < config.duration_s:
                elapsed = float(data.time) - policy_start
                q, dq = _joint_state(mujoco, model, data)
                quaternion = _sensor(mujoco, model, data, "imu_quat")
                gyro = _sensor(mujoco, model, data, "imu_gyro")
                velocity_body = _world_vector_to_body(
                    quaternion, _sensor(mujoco, model, data, "frame_vel")
                )
                command_target = _command_at(
                    elapsed,
                    config.duration_s,
                    config.command_profile,
                    scripted_stand_s=config.scripted_stand_s,
                    scripted_forward_s=config.scripted_forward_s,
                    scripted_yaw_s=config.scripted_yaw_s,
                    scripted_forward_vx=config.scripted_forward_vx,
                    scripted_yaw_wz=config.scripted_yaw_wz,
                    benchmark_warmup_s=config.benchmark_warmup_s,
                    benchmark_command_s=config.benchmark_command_s,
                    benchmark_vx=config.benchmark_vx,
                    benchmark_wz=config.benchmark_wz,
                )
                command = command_target
                if config.action_pipeline == "deployment":
                    applied_command = slew_velocity_command(
                        applied_command,
                        command_target,
                        dt=1.0 / POLICY_CONTRACT.policy_hz,
                        linear_rate=config.command_linear_slew_rate,
                        yaw_rate=config.command_yaw_slew_rate,
                    )
                    command = applied_command
                if (
                    benchmark_profile
                    and benchmark_start_xy is None
                    and elapsed + 1.0e-9 >= config.benchmark_warmup_s
                ):
                    benchmark_start_xy = np.asarray(data.qpos[:2], dtype=np.float64).copy()
                    benchmark_end_xy = benchmark_start_xy.copy()
                    benchmark_start_yaw = _yaw_radians(quaternion)
                    benchmark_previous_yaw = benchmark_start_yaw
                tracking_phase = (
                    _tracking_phase(
                        elapsed,
                        config.duration_s,
                        config.command_profile,
                        scripted_stand_s=config.scripted_stand_s,
                        scripted_forward_s=config.scripted_forward_s,
                        scripted_yaw_s=config.scripted_yaw_s,
                        scripted_stop_s=config.scripted_stop_s,
                        benchmark_warmup_s=config.benchmark_warmup_s,
                        benchmark_command_s=config.benchmark_command_s,
                        benchmark_stop_s=config.benchmark_stop_s,
                    )
                    if config.command_profile != "stand"
                    else None
                )
                if tracking_phase is not None:
                    tracking_samples[tracking_phase].append(
                        (
                            float(velocity_body[0]),
                            float(velocity_body[1]),
                            float(gyro[2]),
                        )
                    )
                observation = build_observation(
                    gyro, quaternion, command, q, dq, previous_raw_action
                )
                raw_action = policy.infer(observation)
                metrics.policy_ticks += 1
                metrics.max_abs_observation = max(
                    metrics.max_abs_observation, float(np.max(np.abs(observation)))
                )
                raw_max = float(np.max(np.abs(raw_action)))
                metrics.max_abs_raw_action = max(metrics.max_abs_raw_action, raw_max)
                if raw_max > config.action_abort_limit:
                    metrics.action_abort_detected = True
                    failures.append(
                        f"策略输出 {raw_max:.3f} 超过终止阈值 {config.action_abort_limit:.3f}"
                    )
                    break

                if config.action_pipeline == "training":
                    # Exact Isaac Lab action path: raw actor output is scaled
                    # and added to the default pose without deployment filters.
                    target_q = raw_action_to_joint_target(raw_action)
                    previous_raw_action = raw_action
                else:
                    blend = min(1.0, elapsed / config.policy_blend_s)
                    safe_action = np.clip(
                        raw_action, -config.action_command_limit, config.action_command_limit
                    )
                    if not np.array_equal(safe_action, raw_action):
                        if blend >= 1.0:
                            metrics.actor_clip_ticks += 1
                        else:
                            metrics.handover_actor_clip_ticks += 1
                    unclipped_target = raw_action_to_joint_target(safe_action)
                    if config.blend_before_joint_limit:
                        blended_target = DEFAULT_Q + blend * (
                            unclipped_target - DEFAULT_Q
                        )
                        desired_q = np.clip(
                            blended_target, safe_q_min, safe_q_max
                        )
                        joint_limit_reference = blended_target
                    else:
                        desired_q = np.clip(
                            unclipped_target, safe_q_min, safe_q_max
                        )
                        joint_limit_reference = unclipped_target
                        desired_q = DEFAULT_Q + blend * (
                            desired_q - DEFAULT_Q
                        )
                    if not np.array_equal(desired_q, joint_limit_reference):
                        joint_clip_rad = float(
                            np.max(
                                np.abs(desired_q - joint_limit_reference)
                            )
                        )
                        if blend >= 1.0:
                            metrics.joint_target_clip_ticks += 1
                            metrics.max_joint_target_clip_rad = max(
                                metrics.max_joint_target_clip_rad,
                                joint_clip_rad,
                            )
                        else:
                            metrics.handover_joint_target_clip_ticks += 1
                            metrics.max_handover_joint_target_clip_rad = max(
                                metrics.max_handover_joint_target_clip_rad,
                                joint_clip_rad,
                            )
                    unclipped_delta = desired_q - target_q
                    delta = np.clip(
                        unclipped_delta,
                        -config.max_q_step_per_policy_tick,
                        config.max_q_step_per_policy_tick,
                    )
                    if blend >= 1.0 and not np.array_equal(delta, unclipped_delta):
                        metrics.post_blend_rate_limit_ticks += 1
                    target_q = target_q + delta
                    use_raw_feedback = (
                        config.previous_action_feedback == "raw"
                        or (
                            config.previous_action_feedback == "raw_after_blend"
                            and blend >= 1.0
                        )
                    )
                    previous_raw_action = (
                        raw_action
                        if use_raw_feedback
                        else joint_target_to_equivalent_action(target_q)
                    )

                policy_kd = config.kd
                if config.action_pipeline == "deployment":
                    policy_kd = config.kd + (1.0 - blend) * (
                        config.policy_handover_kd - config.kd
                    )
                for _ in range(physics_per_policy):
                    _pd_step(
                        mujoco,
                        model,
                        data,
                        target_q,
                        config,
                        metrics,
                        kd=policy_kd,
                    )
                    if benchmark_profile and benchmark_start_xy is not None:
                        simulation_elapsed = float(data.time) - policy_start
                        command_end = (
                            config.benchmark_warmup_s
                            + config.benchmark_command_s
                        )
                        if simulation_elapsed <= command_end + 1.0e-9:
                            yaw_now = _yaw_radians(
                                _sensor(mujoco, model, data, "imu_quat")
                            )
                            yaw_step = yaw_now - float(benchmark_previous_yaw)
                            yaw_step = (yaw_step + math.pi) % (2.0 * math.pi) - math.pi
                            benchmark_yaw_delta += yaw_step
                            benchmark_previous_yaw = yaw_now
                            benchmark_end_xy = np.asarray(
                                data.qpos[:2], dtype=np.float64
                            ).copy()
                            benchmark_actual_duration = max(
                                0.0,
                                simulation_elapsed - config.benchmark_warmup_s,
                            )
                        if simulation_elapsed + 1.0e-9 >= command_end:
                            benchmark_completed = True
                    q_now, dq_now = _joint_state(mujoco, model, data)
                    quaternion_now = _sensor(mujoco, model, data, "imu_quat")
                    tilt = _tilt_degrees(quaternion_now)
                    height = float(data.qpos[2])
                    tracking_error = float(np.max(np.abs(target_q - q_now)))
                    metrics.max_abs_joint_speed = max(
                        metrics.max_abs_joint_speed, float(np.max(np.abs(dq_now)))
                    )
                    metrics.max_tracking_error_rad = max(
                        metrics.max_tracking_error_rad, tracking_error
                    )
                    if elapsed >= config.tracking_error_grace_s:
                        metrics.max_tracking_error_after_grace_rad = max(
                            metrics.max_tracking_error_after_grace_rad, tracking_error
                        )
                    metrics.max_tilt_deg = max(metrics.max_tilt_deg, tilt)
                    metrics.min_base_height_m = min(metrics.min_base_height_m, height)
                    if np.any(q_now < lower_limit - 1.0e-3) or np.any(
                        q_now > upper_limit + 1.0e-3
                    ):
                        metrics.joint_limit_violation_steps += 1
                    finite_values = (q_now, dq_now, quaternion_now, data.ctrl)
                    if not all(np.all(np.isfinite(value)) for value in finite_values):
                        metrics.nonfinite_detected = True
                        failures.append("MuJoCo 状态或控制量出现 NaN/Inf")
                        break
                    if (
                        elapsed > 1.0
                        and metrics.fall_time_s is None
                        and (height < config.fall_height_m or tilt > config.fall_tilt_deg)
                    ):
                        metrics.fall_time_s = elapsed
                    if viewer is not None:
                        viewer.sync()
                        time.sleep(config.simulation_dt)
                    if video_recorder is not None:
                        video_recorder.capture(
                            data, float(data.time) - policy_start
                        )
                torque = np.asarray(data.ctrl, dtype=np.float32)
                writer.writerow(
                    [
                        elapsed,
                        *command,
                        *velocity_body[:2],
                        float(gyro[2]),
                        float(data.qpos[2]),
                        _tilt_degrees(_sensor(mujoco, model, data, "imu_quat")),
                        *q,
                        *dq,
                        *raw_action,
                        *target_q,
                        *torque,
                    ]
                )
                if metrics.nonfinite_detected:
                    break
                if viewer is not None and not viewer.is_running():
                    warnings.append("用户关闭了 MuJoCo 窗口，场景提前结束")
                    break
    finally:
        if viewer is not None:
            viewer.close()
        if video_recorder is not None:
            video_frames = video_recorder.frames
            video_recorder.close()

    if metrics.fall_time_s is not None:
        failures.append(f"机器人在策略启动后 {metrics.fall_time_s:.2f}s 判定倾倒")
    if metrics.joint_limit_violation_steps:
        failures.append(
            f"检测到 {metrics.joint_limit_violation_steps} 个物理步超出 MJCF 机械关节限位"
        )
    if metrics.max_tracking_error_after_grace_rad > config.max_tracking_error_rad:
        failures.append(
            f"启动宽限期 {config.tracking_error_grace_s:.1f}s 后最大关节跟踪误差 "
            f"{metrics.max_tracking_error_after_grace_rad:.3f}rad 超过 "
            f"{config.max_tracking_error_rad:.3f}rad"
        )
    elif metrics.max_tracking_error_after_grace_rad > 0.50:
        warnings.append(
            "动态阶段关节瞬时跟踪误差达到 "
            f"{metrics.max_tracking_error_after_grace_rad:.3f}rad"
        )
    if metrics.actor_clip_ticks:
        warnings.append(
            f"raw action 限幅介入 {metrics.actor_clip_ticks} 个策略步；部署动力学已偏离训练"
        )
    if metrics.joint_target_clip_ticks:
        warnings.append(
            f"安全关节目标限幅介入 {metrics.joint_target_clip_ticks} 个策略步"
        )
    if metrics.post_blend_rate_limit_ticks:
        warnings.append(
            f"策略渐入后目标变化限速介入 {metrics.post_blend_rate_limit_ticks} 个策略步"
        )
    if metrics.handover_actor_clip_ticks or metrics.handover_joint_target_clip_ticks:
        warnings.append(
            "接管渐入阶段安全边界介入："
            f"action={metrics.handover_actor_clip_ticks} tick，"
            f"joint={metrics.handover_joint_target_clip_ticks} tick；"
            "该阶段不计入稳态部署一致性"
        )
    if metrics.torque_saturation_steps:
        warnings.append(
            f"训练 23.5Nm 力矩饱和介入 {metrics.torque_saturation_steps} 个物理步"
        )
    if replay is not None and not replay["pass"]:
        failures.append(
            f"实机日志动作回放误差 {replay['max_abs_action_error']:.3g} 超过容差"
        )

    if config.command_profile != "stand":
        required_phases = (
            ("forward", "lateral", "yaw", "stop")
            if config.command_profile == "commands"
            else (
                ("forward", "yaw", "stop")
                if config.command_profile in {"forward_yaw", "harness_script"}
                else (
                    ("forward", "stop")
                    if config.command_profile == "benchmark_forward"
                    else (
                        ("yaw", "stop")
                        if config.command_profile == "benchmark_yaw"
                        else (config.command_profile, "stop")
                    )
                )
            )
        )
        for phase in required_phases:
            samples = tracking_samples[phase]
            if not samples:
                failures.append(f"命令跟踪阶段 {phase} 没有采样")
        if all(tracking_samples[phase] for phase in required_phases):
            stop = np.asarray(tracking_samples["stop"])
            metrics.stop_planar_speed_mean_m_s = float(
                np.mean(np.linalg.norm(stop[:, :2], axis=1))
            )
            metrics.stop_abs_wz_mean_rad_s = float(np.mean(np.abs(stop[:, 2])))
            if "forward" in required_phases:
                forward = np.asarray(tracking_samples["forward"])
                metrics.forward_vx_mean_m_s = float(np.mean(forward[:, 0]))
                if metrics.forward_vx_mean_m_s < 0.12:
                    message = (
                        f"前进命令平均实际 vx={metrics.forward_vx_mean_m_s:.3f}m/s，"
                        "方向错误或响应不足"
                    )
                    if config.command_profile == "harness_script":
                        warnings.append(
                            message
                            + f"；当前低速 command={config.scripted_forward_vx:.2f}m/s "
                            "仅作为吊架安全冒烟测试，不保证实际速度跟踪"
                        )
                    else:
                        failures.append(message)
            if "lateral" in required_phases:
                lateral = np.asarray(tracking_samples["lateral"])
                metrics.lateral_vy_mean_m_s = float(np.mean(lateral[:, 1]))
                if metrics.lateral_vy_mean_m_s < 0.04:
                    failures.append(
                        f"左移命令平均实际 vy={metrics.lateral_vy_mean_m_s:.3f}m/s，"
                        "方向错误或响应不足"
                    )
            if "yaw" in required_phases:
                yaw = np.asarray(tracking_samples["yaw"])
                metrics.yaw_wz_mean_rad_s = float(np.mean(yaw[:, 2]))
                if metrics.yaw_wz_mean_rad_s < 0.08:
                    failures.append(
                        f"左转命令平均实际 wz={metrics.yaw_wz_mean_rad_s:.3f}rad/s，"
                        "方向错误或响应不足"
                    )
            if metrics.stop_planar_speed_mean_m_s > 0.15:
                failures.append(
                    "停止阶段平均平面速度 "
                    f"{metrics.stop_planar_speed_mean_m_s:.3f}m/s 过高"
                )
            if metrics.stop_abs_wz_mean_rad_s > 0.15:
                failures.append(
                    f"停止阶段平均 |wz|={metrics.stop_abs_wz_mean_rad_s:.3f}rad/s 过高"
                )
    metrics.final_x_m = float(data.qpos[0])
    metrics.final_y_m = float(data.qpos[1])
    if benchmark_profile:
        metrics.benchmark_completed = benchmark_completed
        metrics.benchmark_actual_duration_s = benchmark_actual_duration
        if (
            benchmark_start_xy is not None
            and benchmark_end_xy is not None
            and benchmark_start_yaw is not None
        ):
            delta_xy = benchmark_end_xy - benchmark_start_xy
            forward_axis = np.asarray(
                [math.cos(benchmark_start_yaw), math.sin(benchmark_start_yaw)],
                dtype=np.float64,
            )
            forward_displacement = float(np.dot(delta_xy, forward_axis))
            metrics.benchmark_dx_m = float(delta_xy[0])
            metrics.benchmark_dy_m = float(delta_xy[1])
            metrics.benchmark_planar_displacement_m = float(
                np.linalg.norm(delta_xy)
            )
            metrics.benchmark_forward_displacement_m = forward_displacement
            metrics.benchmark_yaw_delta_rad = benchmark_yaw_delta
            if benchmark_actual_duration > 0.0:
                metrics.benchmark_mean_forward_m_s = (
                    forward_displacement / benchmark_actual_duration
                )
                metrics.benchmark_mean_yaw_rad_s = (
                    benchmark_yaw_delta / benchmark_actual_duration
                )

    safety_pass = not failures
    # A target beyond a mechanical joint boundary cannot be reproduced on the
    # real robot. Permit only rare, small boundary protection events while
    # keeping actor clipping and post-handover rate limiting at zero.
    allowed_joint_boundary_ticks = max(
        1, int(math.ceil(metrics.policy_ticks * 0.005))
    )
    joint_boundary_protection_pass = (
        metrics.joint_target_clip_ticks <= allowed_joint_boundary_ticks
        and metrics.max_joint_target_clip_rad <= 0.08
    )
    deployment_fidelity_pass = (
        metrics.actor_clip_ticks == 0
        and joint_boundary_protection_pass
        and metrics.post_blend_rate_limit_ticks == 0
        and (replay is None or bool(replay["pass"]))
    )
    result = "PASS" if safety_pass and deployment_fidelity_pass else "FAIL"
    metadata = {
        **checkout_metadata,
        **model_contract,
        "policy_label": config.policy_label,
        "policy_model_path": str(policy_model_path),
        "policy_weights_path": str(policy_weights_path),
        "policy_model_sha256": policy_model_sha256,
        "policy_weights_sha256": policy_weights_sha256,
        "joint_boundary_protection": {
            "allowed_ticks": allowed_joint_boundary_ticks,
            "actual_ticks": metrics.joint_target_clip_ticks,
            "max_clip_rad": metrics.max_joint_target_clip_rad,
            "max_allowed_clip_rad": 0.08,
            "pass": joint_boundary_protection_pass,
        },
        "policy_hz": POLICY_CONTRACT.policy_hz,
        "simulation_dt": config.simulation_dt,
        "physics_steps_per_policy": physics_per_policy,
        "disabled_official_demo_obstacles": disabled_obstacles,
        "training_action_feedback": "previous_raw_actor_action",
        "simulated_action_feedback": (
            "previous_raw_actor_action"
            if config.action_pipeline == "training"
            else config.previous_action_feedback
        ),
        "training_actuator": {
            "type": "DCMotor",
            "effort_limit_nm": TRAINING_EFFORT_LIMIT,
            "saturation_effort_nm": TRAINING_SATURATION_EFFORT,
            "velocity_limit_rad_s": TRAINING_VELOCITY_LIMIT,
            "kp": config.kp,
            "kd": config.kd,
            "handover_kd": config.policy_handover_kd,
        },
        "training_default_q": DEFAULT_Q.tolist(),
        "training_action_scale": ACTION_SCALE.tolist(),
        "config": {
            **asdict(config),
            "project_root": str(config.project_root),
            "scene_path": str(config.scene_path),
            "real_log_path": str(config.real_log_path) if config.real_log_path else None,
            "video_path": str(config.video_path) if config.video_path else None,
            "output_dir": str(config.output_dir) if config.output_dir else None,
            "policy_model_path": (
                str(config.policy_model_path) if config.policy_model_path else None
            ),
            "policy_weights_path": (
                str(config.policy_weights_path) if config.policy_weights_path else None
            ),
        },
    }
    report = ValidationReport(
        result=result,
        safety_pass=safety_pass,
        deployment_fidelity_pass=deployment_fidelity_pass,
        failures=failures,
        warnings=warnings,
        metrics=asdict(metrics),
        metadata=metadata,
        telemetry_csv=str(telemetry_path),
        report_json=str(report_path),
        video_file=str(config.video_path) if config.video_path else None,
        video_frames=video_frames,
        replay=replay,
    )
    report_path.write_text(
        json.dumps(asdict(report), ensure_ascii=False, indent=2), encoding="utf-8"
    )
    return report
