"""后台 ROS 2 TF + SportModeState 连续空间垃圾记忆采集器（/usr/bin/python3）。

特性：
- 仅运行在 ROS 2 主进程的一个轻量后台线程中，零额外进程开销、零运动指令发布；
- 订阅 /lf/sportmodestate 与 tf2 (map <- base，兜底 base_link)；
- 持续读取 front_detector_state.json，严格使用采帧时间戳 capture_ts_wall 查询历史 TF（绝不用 latest），
  按 SpatialTrashMemory 的 4 道防幽灵门禁自动写入 HINT / TENTATIVE / CONFIRMED；
- 同时向主线程提供 get_latest_map_pose()，避免每次重复拉起 Python 子进程查 TF。
"""
from __future__ import annotations

import json
import math
from pathlib import Path
import threading
import time
from typing import Any

from integration.open_trash.spatial_trash_memory import (
    RobotMotionState,
    SpatialTrashMemory,
)


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def tf_stamp_to_sec(stamp_msg: Any) -> float:
    return float(stamp_msg.sec) + float(stamp_msg.nanosec) * 1e-9


def ingest_state_snapshot(
    memory: SpatialTrashMemory,
    state: dict[str, Any],
    motion_state: RobotMotionState,
    tf_lookup_fn,
    *,
    last_seq: int,
    max_age_s: float = 2.5,
    now_wall_s: float | None = None,
) -> tuple[int, dict[str, int] | None]:
    """纯函数：校验帧序号与新鲜度后将单帧 open_detections 融入空间记忆（便于离线单测）。"""
    if not isinstance(state, dict) or not state.get("camera_ok", False):
        return last_seq, None
    seq = int(state.get("seq", 0))
    if seq <= last_seq:
        return last_seq, None
    now_s = float(now_wall_s if now_wall_s is not None else time.time())
    wall_s = float(state.get("wall_s", 0.0))
    if (now_s - wall_s) > float(max_age_s):
        return seq, None
    capture_ts = float(state.get("capture_ts_wall", wall_s))
    open_dets = list(state.get("open_detections") or [])
    if not open_dets:
        return seq, None
    with memory._lock:
        stats = memory.ingest_observation(
            open_detections=open_dets,
            capture_ts=capture_ts,
            motion_state=motion_state,
            tf_lookup_fn=tf_lookup_fn,
        )
    return seq, stats



def motion_state_from_rl_status(payload: dict[str, Any] | None) -> RobotMotionState | None:
    """将 /go2_rl/status JSON 映射为空间记忆门禁使用的 RobotMotionState（RL_ACTIVE->1, 其余->7）。"""
    if not isinstance(payload, dict) or not payload.get("tel_fresh", False):
        return None
    fsm = payload.get("fsm")
    if fsm is None:
        return None
    try:
        fsm_int = int(fsm)
        vx = float(payload.get("odom_vx", 0.0))
        vy = float(payload.get("odom_vy", 0.0))
        wz = float(payload.get("yaw_rate_rps", 0.0))
    except Exception:
        return None
    if not all(math.isfinite(v) for v in (vx, vy, wz)):
        return None
    mode = 1 if fsm_int == 2 else 7
    return RobotMotionState(mode=mode, vx=vx, vy=vy, wz=wz)

class Ros2SpatialMemoryCollector:
    """后台线程持续将前视检测帧投影写入 SpatialTrashMemory。"""

    def __init__(
        self,
        *,
        memory: SpatialTrashMemory,
        detector_state_file: Path,
        poll_interval_s: float = 0.08,
        child_frame_candidates: tuple[str, ...] = ("base", "base_link"),
    ) -> None:
        self.memory = memory
        self.detector_state_file = Path(detector_state_file).resolve()
        self.poll_interval_s = float(poll_interval_s)
        self.child_frame_candidates = tuple(child_frame_candidates)
        self._stop_event = threading.Event()
        self._thread: threading.Thread | None = None
        self._pose_lock = threading.Lock()
        self._latest_pose: tuple[float, float, float] | None = None
        self._latest_motion: RobotMotionState | None = None
        self._last_seq = 0
        self._stats_total = {
            "accepted_static": 0,
            "accepted_hint": 0,
            "rejected_motion": 0,
            "rejected_tf": 0,
            "rejected_domain": 0,
        }
        self._node: Any = None
        self._tf_buffer: Any = None

    def get_latest_map_pose(self) -> tuple[float, float, float] | None:
        with self._pose_lock:
            return self._latest_pose

    def get_latest_motion_state(self) -> RobotMotionState | None:
        with self._pose_lock:
            return self._latest_motion

    def get_stats_snapshot(self) -> dict[str, int]:
        with self._pose_lock:
            return dict(self._stats_total)

    def start(self) -> None:
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop_event.clear()
        self._thread = threading.Thread(
            target=self._run_loop,
            name="open_trash_tf_memory_collector",
            daemon=True,
        )
        self._thread.start()

    def stop(self, timeout_s: float = 3.0) -> None:
        self._stop_event.set()
        if self._thread is not None:
            self._thread.join(timeout=timeout_s)
            self._thread = None

    def _read_state_file(self) -> dict[str, Any] | None:
        if not self.detector_state_file.is_file():
            return None
        try:
            return json.loads(self.detector_state_file.read_text(encoding="utf-8"))
        except Exception:
            return None

    def _lookup_tf_at(self, capture_ts_wall: float, rclpy_time_cls: Any, duration_cls: Any) -> tuple[float, float, float, float] | None:
        if self._tf_buffer is None:
            return None
        sec = int(math.floor(float(capture_ts_wall)))
        nanosec = int(round((float(capture_ts_wall) - sec) * 1e9))
        if nanosec >= 1_000_000_000:
            sec += 1
            nanosec -= 1_000_000_000
        query_t = rclpy_time_cls(seconds=sec, nanoseconds=nanosec)
        for child_frame in self.child_frame_candidates:
            try:
                tr = self._tf_buffer.lookup_transform(
                    "map", child_frame, query_t, timeout=duration_cls(seconds=0.04)
                )
                t = tr.transform.translation
                q = tr.transform.rotation
                tf_ts = tf_stamp_to_sec(tr.header.stamp)
                return float(t.x), float(t.y), yaw_from_quaternion(q.x, q.y, q.z, q.w), tf_ts
            except Exception:
                continue
        return None

    def _update_latest_pose(self, rclpy_time_cls: Any, duration_cls: Any) -> None:
        if self._tf_buffer is None:
            return
        for child_frame in self.child_frame_candidates:
            try:
                tr = self._tf_buffer.lookup_transform(
                    "map", child_frame, rclpy_time_cls(), timeout=duration_cls(seconds=0.02)
                )
                t = tr.transform.translation
                q = tr.transform.rotation
                pose = (float(t.x), float(t.y), yaw_from_quaternion(q.x, q.y, q.z, q.w))
                with self._pose_lock:
                    self._latest_pose = pose
                return
            except Exception:
                continue

    def _run_loop(self) -> None:
        import rclpy
        from rclpy.duration import Duration
        from rclpy.qos import qos_profile_sensor_data
        from rclpy.time import Time
        from tf2_ros import Buffer, TransformListener
        import os as _os
        use_rl = _os.environ.get("GO2_MOTION_BACKEND", "").strip().lower() == "rl"

        inited_here = False
        if not rclpy.ok():
            rclpy.init()
            inited_here = True

        node = rclpy.create_node("open_trash_memory_collector")
        self._node = node
        tf_buffer = Buffer(cache_time=Duration(seconds=10.0))
        self._tf_buffer = tf_buffer
        _tf_listener = TransformListener(tf_buffer, node)

        if use_rl:
            from std_msgs.msg import String as _String

            def _on_rl_status(msg: Any) -> None:
                try:
                    data = json.loads(msg.data)
                    st = motion_state_from_rl_status(data)
                    if st is not None:
                        with self._pose_lock:
                            self._latest_motion = st
                except Exception:
                    pass

            node.create_subscription(_String, "/go2_rl/status", _on_rl_status, 10)
        else:
            from unitree_go.msg import SportModeState

            def _on_sport(msg: Any) -> None:
                try:
                    vx = float(msg.velocity[0]) if len(msg.velocity) >= 1 else 0.0
                    vy = float(msg.velocity[1]) if len(msg.velocity) >= 2 else 0.0
                    wz = float(msg.yaw_speed)
                    st = RobotMotionState(mode=int(msg.mode), vx=vx, vy=vy, wz=wz)
                    with self._pose_lock:
                        self._latest_motion = st
                except Exception:
                    pass

            node.create_subscription(
                SportModeState,
                "/lf/sportmodestate",
                _on_sport,
                qos_profile_sensor_data,
            )

        try:
            while not self._stop_event.is_set() and rclpy.ok():
                rclpy.spin_once(node, timeout_sec=0.04)
                self._update_latest_pose(Time, Duration)
                motion = self.get_latest_motion_state()
                if motion is not None:
                    raw_state = self._read_state_file()
                    if raw_state is not None:
                        new_seq, stats = ingest_state_snapshot(
                            self.memory,
                            raw_state,
                            motion,
                            lambda ts: self._lookup_tf_at(ts, Time, Duration),
                            last_seq=self._last_seq,
                        )
                        self._last_seq = new_seq
                        if stats is not None:
                            with self._pose_lock:
                                for k, v in stats.items():
                                    self._stats_total[k] = self._stats_total.get(k, 0) + int(v)
                time.sleep(self.poll_interval_s)
        finally:
            try:
                node.destroy_node()
            except Exception:
                pass
            self._node = None
            self._tf_buffer = None
            if inited_here and rclpy.ok():
                try:
                    rclpy.shutdown()
                except Exception:
                    pass
