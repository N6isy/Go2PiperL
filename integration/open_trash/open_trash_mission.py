#!/usr/bin/env python3
"""Go2 + PiPER-L 开放世界多物体捡垃圾定额/清场双模式总编排器。

核心特性：
- 支持 --target-count N（N > 0 定额模式；N == 0 清场模式）、--resume-from <run_dir>、--dry-run。
- 三级目标调度：CONFIRMED 记忆 -> HINT 记忆 -> 确定性 WP1..WP4 巡检兜底。
- 靠近阶段写入 approach_lock.json 激活 3D 实例锁，零改动复用冻结脚本 go2_look_move_object.py。
- 抓取阶段调用板端 grasp6dof --grasp-mode auto_geometry --vision-backend dev_yoloe。
- 原子在途计件：抓取持物置 PICKED_IN_TRANSIT，仅在篮前投放确认成功 (rc==0) 后才原子更新 COLLECTED + collected_count += 1。
- 满额当轮直接跳过 back-off 原地篮前优雅收工，写入 stop_reason = TARGET_COUNT_REACHED。
"""
from __future__ import annotations

import argparse
from dataclasses import dataclass
from datetime import datetime
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
from typing import Any, Protocol

OPEN_TRASH_DIR = Path(__file__).resolve().parent
INTEGRATION_DIR = OPEN_TRASH_DIR.parent
REPO_ROOT = INTEGRATION_DIR.parent
PIPER_DIR = REPO_ROOT / "manipulation" / "piper_l"
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from integration.open_trash.spatial_trash_memory import (  # noqa: E402
    DEFAULT_MAP_YAML,
    DEFAULT_MISSION_YAML,
    OccupancyMapClearance,
    PreObservationPose,
    RobotMotionState,
    SpatialTrashMemory,
    TrashMemoryEntry,
    load_site_geometry,
)


def atomic_write_json(path: Path, payload: dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_text(json.dumps(payload, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    tmp.replace(path)


@dataclass(slots=True)
class PickOutcome:
    success: bool
    grasp_mode_used: str = "unknown"
    duration_s: float = 0.0
    error_code: str = ""  # OBJECT_TOO_WIDE | DEPTH_INSUFFICIENT | MISS | ERROR


class MissionRobotAdapter(Protocol):
    """底盘、导航、机械臂与感知执行抽象接口（真机实现与离线单测 Mock 共享）。"""

    def get_robot_pose_xyyaw(self) -> tuple[float, float, float]: ...
    def stand_up(self) -> None: ...
    def lie_down(self) -> None: ...
    def back_off_from_basket(self, distance_m: float) -> None: ...
    def navigate_to_pre_observation(
        self,
        entry: TrashMemoryEntry,
        pose: PreObservationPose,
    ) -> tuple[bool, tuple[float, float, float] | None]:
        """导航至预观测点；途中若在目标预期坐标 ±0.35m 复见 3 帧可提前取消并返回 (True, body_xyz)。"""
        ...
    def verify_target_stationary(
        self,
        entry: TrashMemoryEntry,
        *,
        allow_small_fan_scan: bool,
    ) -> tuple[bool, tuple[float, float, float] | None]:
        """停稳复核目标；若命中返回 (True, body_xyz)，否则返回 (False, None)。"""
        ...
    def run_patrol_sweep(self, memory: SpatialTrashMemory) -> bool:
        """执行 WP1..WP4 确定性巡检；途中一旦发现并晋升 CONFIRMED 立即中断返回 True，完整跑完 0 新增返回 False。"""
        ...
    def approach_locked_target(
        self,
        entry: TrashMemoryEntry,
        anchor_body_xyz: tuple[float, float, float],
        lock_file: Path,
    ) -> bool: ...
    def execute_grasp(self, entry: TrashMemoryEntry) -> PickOutcome: ...
    def return_and_drop(self, memory: SpatialTrashMemory) -> bool: ...


TRASH_CN_NAMES: dict[str, str] = {
    "bowl": "碗",
    "yellow cube": "黄色立方体",
    "yellow_cube": "黄色立方体",
    "crumpled paper ball": "废纸团",
    "crumpled_paper_ball": "废纸团",
    "zucchini": "西葫芦",
    "banana": "香蕉",
    "unknown object": "未知物体(深度)",
    "unknown_object": "未知物体(深度)",
}

STOP_REASON_CN: dict[str, str] = {
    "TARGET_COUNT_REACHED": "已达目标件数，任务圆满完成",
    "AREA_CLEAN_EARLY_STOP": "场地内已无剩余目标，安全收工",
    "MAX_ATTEMPTS_REACHED": "已达最大尝试次数上限，安全收工",
    "ARM_NOT_STOWED_SAFE_STOP": "机械臂未确认收回贴背位，拒绝起立安全停机",
    "GRIPPER_PREFLIGHT_SAFE_STOP": "机械臂贴背位或夹爪开度异常，安全缓趴停机",
    "RETURN_OR_DROP_FAILED": "返篮或投篮异常，已安全缓趴停止",
    "LOW_BATTERY_SAFE_STOP": "电量或电压低于安全阈值，已安全缓趴保护电池与运控",
    "OVERHEAT_SAFE_STOP": "电机温度超过运行阈值，已安全缓趴散热",
    "RL_HEALTH_SAFE_STOP": "RL 运控遥测异常或进入 ESTOP，已安全停机",
    "FRONT_CAMERA_STALE": "前视视觉流断流或异常，已安全停机避免盲巡",
}


def evaluate_rl_runtime_health(
    state_doc: dict[str, Any] | None,
    now_wall: float,
    *,
    max_age_s: float = 2.0,
    max_temp_c: float = 62.0,
    min_soc_pct: float = 20.0,
    min_power_v: float = 26.8,
) -> tuple[bool, str, str]:
    """多目标循环持续健康看门狗（纯函数）：返回 (ok, stop_reason, detail_cn)。"""
    if not isinstance(state_doc, dict) or not state_doc.get("tel_fresh"):
        return False, "RL_HEALTH_SAFE_STOP", "RL 运控遥测未刷新 (tel_fresh=False)"
    age = float(now_wall) - float(state_doc.get("wall_ts", 0.0))
    if not (0.0 <= age <= float(max_age_s)):
        return False, "RL_HEALTH_SAFE_STOP", f"RL 运控遥测已过期 ({age:.2f}s > {max_age_s:.1f}s)"
    fsm = int(state_doc.get("fsm", -1))
    if fsm == 4:
        return False, "RL_HEALTH_SAFE_STOP", "板端 RL 控制器进入 ESTOP (fsm=4)"
    max_t = state_doc.get("max_temp")
    if isinstance(max_t, (int, float)) and math.isfinite(float(max_t)) and float(max_t) >= float(max_temp_c):
        return False, "OVERHEAT_SAFE_STOP", f"电机最高温度 {float(max_t):.1f}°C >= {max_temp_c:.1f}°C"
    soc = state_doc.get("soc")
    if isinstance(soc, (int, float)) and math.isfinite(float(soc)) and float(soc) > 0.0 and float(soc) < float(min_soc_pct):
        return False, "LOW_BATTERY_SAFE_STOP", f"电池电量 {float(soc):.0f}% < {min_soc_pct:.0f}%"
    power_v = state_doc.get("power_v")
    if isinstance(power_v, (int, float)) and math.isfinite(float(power_v)) and float(power_v) > 1.0 and float(power_v) < float(min_power_v):
        return False, "LOW_BATTERY_SAFE_STOP", f"电池电压 {float(power_v):.2f}V < {min_power_v:.1f}V"
    return True, "", "ok"


def trash_cn(label: str | None) -> str:
    k = str(label or "").strip().lower()
    return TRASH_CN_NAMES.get(k, str(label or "目标物体"))


class OpenTrashMissionController:
    """开放世界定额/清场总编排核心状态机。"""

    def __init__(
        self,
        *,
        run_dir: Path,
        memory: SpatialTrashMemory,
        occ_map: OccupancyMapClearance,
        adapter: MissionRobotAdapter,
        target_count: int = 0,
        max_attempts: int | None = None,
        backoff_after_drop_m: float = 0.45,
        resume: bool = False,
        direct_patrol_only: bool = False,
    ) -> None:
        self.run_dir = Path(run_dir).resolve()
        self.run_dir.mkdir(parents=True, exist_ok=True)
        self.ledger_path = self.run_dir / "mission_ledger.json"
        self.lock_file = self.run_dir / "approach_lock.json"
        self.memory = memory
        self.occ_map = occ_map
        self.adapter = adapter
        self.backoff_after_drop_m = float(backoff_after_drop_m)
        self.direct_patrol_only = bool(direct_patrol_only)
        self._need_backoff_before_next_cycle = False
        self._last_acquire_error: str | None = None
        self._nav_fail_counts: dict[str, int] = {}

        now_iso = datetime.now().isoformat(timespec="seconds")
        if resume and self.ledger_path.is_file():
            self.ledger = json.loads(self.ledger_path.read_text(encoding="utf-8"))
            self.target_count = int(self.ledger.get("target_count", target_count))
            self.ledger["status"] = "running"
            self.ledger["pid"] = os.getpid()
            self.ledger["stop_reason"] = None
            self.ledger["finished_at"] = None
            self.ledger.setdefault("started_at", now_iso)
            self.ledger["cycle_started_at"] = now_iso
            # 断点续跑时，将上次异常中断遗留的在途/进行中状态安全复位
            for e in self.memory.entries:
                if e.status == "IN_PROGRESS":
                    e.status = "CONFIRMED" if e.static_obs_count >= self.memory.confirm_static_hits else "HINT"
                elif e.status == "PICKED_IN_TRANSIT":
                    e.status = "GONE"
            self.memory.save()
            self._save_ledger()
        else:
            self.target_count = max(0, int(target_count))
            self.ledger = {
                "run_id": self.run_dir.name or datetime.now().strftime("%Y%m%d_%H%M%S"),
                "status": "running",
                "pid": os.getpid(),
                "mode": "quota" if self.target_count > 0 else "clear",
                "target_count": self.target_count,
                "collected_count": 0,
                "remaining_quota": self.target_count if self.target_count > 0 else None,
                "total_attempts": 0,
                "started_at": now_iso,
                "cycle_started_at": now_iso,
                "finished_at": None,
                "phase": "PREFLIGHT",
                "phase_label": "任务启动与准备",
                "phase_note": "正在初始化开放世界移动抓取状态机…",
                "phase_started_at": now_iso,
                "current_target": None,
                "stop_reason": None,
                "collected_items": [],
            }
            self._save_ledger()

        if max_attempts is not None:
            self.max_attempts = int(max_attempts)
        elif self.target_count > 0:
            self.max_attempts = max(self.target_count * 2 + 2, 6)
        else:
            self.max_attempts = 20

    def _set_phase(
        self,
        phase: str,
        label: str,
        note: str,
        *,
        current_target: str | None = None,
        new_cycle: bool = False,
        status: str | None = None,
    ) -> None:
        now_iso = datetime.now().isoformat(timespec="seconds")
        self.ledger["phase"] = str(phase)
        self.ledger["phase_label"] = str(label)
        self.ledger["phase_note"] = str(note)
        self.ledger["phase_started_at"] = now_iso
        if current_target is not None:
            self.ledger["current_target"] = current_target
        if new_cycle:
            self.ledger["cycle_started_at"] = now_iso
        if status is not None:
            self.ledger["status"] = status
            if status in ("completed", "stopped"):
                self.ledger["finished_at"] = now_iso
        self._save_ledger()

    def _save_ledger(self) -> None:
        self.ledger["remaining_quota"] = (
            max(0, self.target_count - int(self.ledger["collected_count"]))
            if self.target_count > 0
            else None
        )
        atomic_write_json(self.ledger_path, self.ledger)

    def _print_progress(self) -> None:
        cnts = self.memory.counts_by_status()
        target_str = str(self.target_count) if self.target_count > 0 else "清场"
        print(
            f"[任务进度 {self.ledger['collected_count']}/{target_str} | "
            f"已确认={cnts.get('CONFIRMED', 0)} | "
            f"候选={cnts.get('HINT', 0)} | "
            f"暂跳过={cnts.get('SKIP_TEMP', 0)}]",
            flush=True,
        )

    def _clear_approach_lock(self) -> None:
        if self.lock_file.is_file():
            try:
                atomic_write_json(self.lock_file, {"active": False, "updated_at": time.time()})
            except Exception:
                pass

    def _acquire_next_verified_target(self) -> tuple[TrashMemoryEntry, tuple[float, float, float]] | None:
        """按 CONFIRMED -> HINT -> WP1..WP4 巡检优先级获取下一个已停稳复核的目标（支持导航途中近距新目标抢占与 Nav2 瞬时中止恢复）。"""
        deferred_ids: set[str] = set()
        patrol_abort_retries = 0
        while True:
            robot_pose = self.adapter.get_robot_pose_xyyaw()
            robot_xy = (robot_pose[0], robot_pose[1])

            # 纯净直巡检模式：跳过所有旧空间记忆回访与随机 1m 预观测点，直接走安全北侧航点、看到即抓
            if not self.direct_patrol_only:
                # 优先级 1：CONFIRMED 记忆（本轮单次导航偶发未达的条目先延后到巡检后再试，避免一次抖动永久判死刑）
                conf_cands = [
                    e for e in self.memory.entries if e.status == "CONFIRMED" and e.id not in deferred_ids
                ]
                entry = (
                    min(conf_cands, key=lambda e: math.hypot(e.map_x - robot_xy[0], e.map_y - robot_xy[1]))
                    if conf_cands
                    else None
                )
                if entry is not None:
                    pre_pose = self.memory.plan_ring_pre_observation_pose(entry.id, robot_pose, self.occ_map)
                    if pre_pose is None:
                        # 自动已置 UNREACHABLE，立即跳过找下一个
                        continue
                    nav_ok, early_payload = self.adapter.navigate_to_pre_observation(entry, pre_pose)
                    if not nav_ok:
                        cnt = self._nav_fail_counts.get(entry.id, 0) + 1
                        self._nav_fail_counts[entry.id] = cnt
                        if cnt >= 2:
                            self.memory.set_status(entry.id, "UNREACHABLE")
                        else:
                            deferred_ids.add(entry.id)
                        continue
                    self._nav_fail_counts.pop(entry.id, None)
                    if early_payload is not None:
                        if (
                            isinstance(early_payload, tuple)
                            and len(early_payload) == 2
                            and isinstance(early_payload[0], TrashMemoryEntry)
                        ):
                            return early_payload[0], early_payload[1]
                        return entry, early_payload
                    seen, body_xyz = self.adapter.verify_target_stationary(entry, allow_small_fan_scan=True)
                    if seen and body_xyz is not None:
                        return entry, body_xyz
                    self.memory.set_status(entry.id, "GONE")
                    continue

                # 优先级 2：HINT 记忆
                hint_cands = [
                    e for e in self.memory.entries if e.status == "HINT" and e.id not in deferred_ids
                ]
                hint = (
                    min(hint_cands, key=lambda e: math.hypot(e.map_x - robot_xy[0], e.map_y - robot_xy[1]))
                    if hint_cands
                    else None
                )
                if hint is not None:
                    pre_pose = self.memory.plan_ring_pre_observation_pose(hint.id, robot_pose, self.occ_map)
                    if pre_pose is None:
                        continue
                    nav_ok, early_payload = self.adapter.navigate_to_pre_observation(hint, pre_pose)
                    if not nav_ok:
                        cnt = self._nav_fail_counts.get(hint.id, 0) + 1
                        self._nav_fail_counts[hint.id] = cnt
                        if cnt >= 2:
                            self.memory.set_status(hint.id, "UNREACHABLE")
                        else:
                            deferred_ids.add(hint.id)
                        continue
                    self._nav_fail_counts.pop(hint.id, None)
                    if (
                        isinstance(early_payload, tuple)
                        and len(early_payload) == 2
                        and isinstance(early_payload[0], TrashMemoryEntry)
                    ):
                        return early_payload[0], early_payload[1]
                    if early_payload is not None:
                        hint.static_obs_count = max(hint.static_obs_count, self.memory.confirm_static_hits)
                        self.memory.set_status(hint.id, "CONFIRMED")
                        return hint, early_payload
                    # HINT 到位必须强制停稳静止复核，命中晋升 CONFIRMED，否则标 GONE
                    seen, body_xyz = self.adapter.verify_target_stationary(hint, allow_small_fan_scan=False)
                    if seen and body_xyz is not None:
                        hint.static_obs_count = max(hint.static_obs_count, self.memory.confirm_static_hits)
                        self.memory.set_status(hint.id, "CONFIRMED")
                        return hint, body_xyz
                    self.memory.set_status(hint.id, "GONE")
                    continue

            # 优先级 3：确定性北侧 3 视点巡检 + 360° 补盲兜底
            patrol_res = self.adapter.run_patrol_sweep(self.memory)
            if patrol_res == "CAMERA_STALE":
                self._last_acquire_error = "FRONT_CAMERA_STALE"
                return None
            if patrol_res == "RETRY_PATROL":
                if patrol_abort_retries < 1:
                    patrol_abort_retries += 1
                    deferred_ids.clear()
                    print("[PATROL RECOVER] Nav2 瞬时 TF 抖动中止，重启干净 Nav2 进行 1 次巡检恢复重试...", flush=True)
                    continue
                if deferred_ids:
                    deferred_ids.clear()
                    continue
                return None
            if isinstance(patrol_res, tuple) and len(patrol_res) == 2:
                found_entry, found_body_xyz = patrol_res
                if found_entry is not None and found_body_xyz is not None:
                    return found_entry, found_body_xyz
                return None
            if patrol_res:
                # direct_patrol_only 模式下禁止因沿途未确认候选 (extra_added>0) 触发无意义死循环重巡
                if self.direct_patrol_only:
                    return None
                deferred_ids.clear()
                continue
            if deferred_ids and not self.direct_patrol_only:
                # 全部视点巡检完未见新目标，但尚有一次导航偶发延后的已知候选，放开做最后一次尝试
                deferred_ids.clear()
                continue
            return None

    def _finish_with_safe_posture(self, stop_reason: str) -> dict[str, Any]:
        """任务非满额终止（清场早停或达到尝试上限）时，确保 RL 后端安全缓趴并记录显式日志。"""
        self.ledger["stop_reason"] = stop_reason
        reason_cn = STOP_REASON_CN.get(stop_reason, stop_reason)
        self._set_phase("STOPPED", "任务已停止", reason_cn, status="stopped")
        backend = str(
            getattr(self.adapter, "motion_backend", getattr(self, "motion_backend", "sport")) or "sport"
        ).strip().lower()
        if backend == "rl":
            try:
                self.adapter.lie_down()
                self.ledger["finish_posture"] = "LIE_DOWN_OK"
                print(
                    f"[安全收工] {reason_cn} ({stop_reason})：RL 底盘已完成缓趴与趴稳双重确认。",
                    flush=True,
                )
            except Exception as exc:
                err_msg = f"{type(exc).__name__}: {exc}"
                self.ledger["finish_posture"] = "LIE_DOWN_FAILED"
                self.ledger["finish_posture_error"] = err_msg
                print(
                    f"[严重告警] {reason_cn} ({stop_reason})：RL 自动缓趴失败 ({err_msg})！"
                    "请立即使用遥控器 L2+X 缓趴或 L2+B 急停接管！",
                    file=sys.stderr,
                    flush=True,
                )
        self._save_ledger()
        self._print_progress()
        return self.ledger

    def run(self) -> dict[str, Any]:
        """执行主调度循环直至满足终止条件（先到先停）。"""
        self._clear_approach_lock()
        while self.target_count == 0 or int(self.ledger["collected_count"]) < self.target_count:
            if int(self.ledger["total_attempts"]) >= self.max_attempts:
                return self._finish_with_safe_posture("MAX_ATTEMPTS_REACHED")

            # 每轮循环开头持续核验电量、电机温度与 RL 健康态（防长跑低电/过热失稳）
            health_fn = getattr(self.adapter, "check_runtime_health", None)
            if callable(health_fn):
                ok_h, stop_code, detail_cn = health_fn()
                if not ok_h:
                    print(f"[运行健康门禁阻断] {stop_code}: {detail_cn}", file=sys.stderr, flush=True)
                    return self._finish_with_safe_posture(stop_code or "RL_HEALTH_SAFE_STOP")

            # 若上一轮刚在黄篮前投完且尚未满额，此时才起身稳退 0.45m 并原地掉头面向场地北侧
            if self._need_backoff_before_next_cycle:
                self._set_phase("PATROL", "起立离篮并转向场地", "正在校验机械臂贴背、起立稳退 0.45m 并原地掉头面向场地…", current_target="", new_cycle=True)
                self.adapter.stand_up()
                if self.backoff_after_drop_m > 0.01:
                    depart_fn = getattr(self.adapter, "depart_basket_for_next_cycle", None)
                    if callable(depart_fn):
                        depart_fn(self.backoff_after_drop_m)
                    else:
                        self.adapter.back_off_from_basket(self.backoff_after_drop_m)
                self._need_backoff_before_next_cycle = False

            self._set_phase("PATROL", "巡检搜索目标", "正在巡检区域内搜寻目标物体（碗 / 黄色立方体 / 废纸团 / 西葫芦 / 香蕉）…", current_target="")
            self._last_acquire_error = None
            acquired = self._acquire_next_verified_target()
            if acquired is None:
                return self._finish_with_safe_posture(self._last_acquire_error or "AREA_CLEAN_EARLY_STOP")

            entry, anchor_body_xyz = acquired
            t_disp = f"{entry.id} · {trash_cn(entry.label)}"
            cycle_t0 = time.monotonic()
            self.ledger["total_attempts"] = int(self.ledger["total_attempts"]) + 1
            self._set_phase("APPROACH", f"视觉对准与靠近 · {t_disp}", f"已锁定 {t_disp}，正在精细对准并走近至 0.42m 抓取位…", current_target=t_disp, new_cycle=True)

            # 1) 标记 IN_PROGRESS + 静止刷新锚点 + 激活 3D 实例锁 -> 靠近精停 -> 释放锁
            self.memory.set_status(entry.id, "IN_PROGRESS")
            refresh_fn = getattr(self.adapter, "refresh_stationary_anchor", None)
            if callable(refresh_fn):
                anchor_body_xyz = refresh_fn(entry, anchor_body_xyz)
            anchor_r = math.hypot(float(anchor_body_xyz[0]), float(anchor_body_xyz[1]))
            lock_radius_m = round(max(0.35, min(0.55, 0.28 + 0.15 * anchor_r)), 3)
            atomic_write_json(
                self.lock_file,
                {
                    "active": True,
                    "target_label": entry.label,
                    "fallback_label": entry.label,
                    "match_any_class": True,
                    "anchor_body_xyz": [round(float(v), 4) for v in anchor_body_xyz],
                    "lock_radius_m": lock_radius_m,
                    "allow_reacquire": True,
                    "reacquire_timeout_s": 0.45,
                    "expose_as_class": "open_target",
                    "updated_at": time.time(),
                },
            )
            try:
                approach_ok = self.adapter.approach_locked_target(entry, anchor_body_xyz, self.lock_file)
            finally:
                self._clear_approach_lock()

            if not approach_ok:
                self.memory.record_attempt_failure(entry.id, force_skip=self.direct_patrol_only)
                continue

            # 近距细看定类可能已将远距误判（如 yellow cube -> banana）或深度未知物更新为准确类别，刷新展示名
            t_disp = f"{entry.id} · {trash_cn(entry.label)}"
            if str(entry.label).strip().lower() in ("unknown object", "unknown_object"):
                print(f"[防御拦截] {entry.id} 近距仍未获得有效语义类别，拒绝盲抓并跳过。", flush=True)
                self.memory.record_attempt_failure(entry.id, force_skip=self.direct_patrol_only)
                continue

            # 2) 趴下 + 板端 auto_geometry 通用抓取（若因过近顶到狗头下巴，2 秒直退 0.10m 后原地重抓 1 次）
            self._set_phase("LIE_GRASP", f"卧倒并抓取 · {t_disp}", f"Go2 已到达 {t_disp} 前方，正在缓趴并由 PiPER-L 执行 6-DoF 抓取…", current_target=t_disp)
            self.adapter.lie_down()
            pick = self.adapter.execute_grasp(entry)
            if not pick.success and pick.error_code == "HEAD_COLLISION_TOO_CLOSE":
                print(
                    f"[近距直退重抓] {t_disp} 距狗头过近触发 FCL 碰撞保护，起立温和直退 0.10m 后原地重抓 1 次...",
                    flush=True,
                )
                self._set_phase("LIE_GRASP", f"直退拉开净空重抓 · {t_disp}", f"{t_disp} 距狗头偏近，正在起立温和直退 0.10m 后原地重抓…", current_target=t_disp)
                self.adapter.stand_up()
                self.adapter.back_off_from_basket(0.10)
                self.adapter.lie_down()
                pick = self.adapter.execute_grasp(entry)
            if not pick.success:
                if pick.error_code == "ARM_NOT_STOWED":
                    # 机械臂未确认收回贴背位：严禁起立！保持趴卧安全停机
                    self.memory.record_attempt_failure(entry.id, force_skip=True)
                    return self._finish_with_safe_posture("ARM_NOT_STOWED_SAFE_STOP")
                if pick.error_code == "GRIPPER_OR_ARM_PREFLIGHT_ERROR":
                    # 贴背空载夹爪开度异常或贴背位偏差：拒绝带着异常机械臂满场跑，直接趴卧停机
                    self.memory.record_attempt_failure(entry.id, force_skip=True)
                    return self._finish_with_safe_posture("GRIPPER_PREFLIGHT_SAFE_STOP")
                ungraspable = self.direct_patrol_only or (
                    pick.error_code in ("OBJECT_TOO_WIDE", "DEPTH_INSUFFICIENT", "HEAD_COLLISION_TOO_CLOSE")
                )
                self.memory.record_attempt_failure(entry.id, force_skip=ungraspable)
                self._set_phase("PATROL", "抓取未成 · 恢复起立继续巡检", f"{t_disp} 抓取失败({pick.error_code})，已跳过并起立继续巡检…", current_target=t_disp)
                self.adapter.stand_up()
                continue

            # 3) 抓取确认持物 -> 原子置为 PICKED_IN_TRANSIT（严禁提前计件！）
            self.memory.set_status(entry.id, "PICKED_IN_TRANSIT")
            self._set_phase("RETURN_BASKET", f"起立并携物返篮 · {t_disp}", f"已抓稳 {t_disp} 并贴背，正在起立并携物返回黄篮…", current_target=t_disp)
            self.adapter.stand_up()

            # 4) 携物返篮 + 篮前投放（期间持续写入沿途 HINT）
            self._set_phase("DOCK_BASKET", f"返篮与篮前视觉精停 · {t_disp}", f"正在返回黄色篮子（优先直线快车道+前视深度防撞）并执行篮前投篮…", current_target=t_disp)
            drop_ok = self.adapter.return_and_drop(self.memory)
            if not drop_ok:
                # 返篮或投放失败：禁止盲目恢复巡检，安全缓趴终止等待核查
                self.memory.set_status(entry.id, "GONE")
                return self._finish_with_safe_posture("RETURN_OR_DROP_FAILED")

            # 5) 投放确认成功：原子更新 COLLECTED + collected_count += 1 + 落盘账本
            self.memory.set_status(entry.id, "COLLECTED")
            new_count = int(self.ledger["collected_count"]) + 1
            self.ledger["collected_count"] = new_count
            self.ledger["collected_items"].append(
                {
                    "index": new_count,
                    "memory_id": entry.id,
                    "label": entry.label,
                    "map_xy": [round(float(entry.map_x), 4), round(float(entry.map_y), 4)],
                    "grasp_mode_used": pick.grasp_mode_used,
                    "grasp_duration_s": round(float(pick.duration_s), 2),
                    "cycle_duration_s": round(time.monotonic() - cycle_t0, 2),
                }
            )
            self._set_phase("DROP_IN_BASKET", f"已入篮 ({new_count} 件) · {t_disp}", f"{t_disp} 已成功投入黄篮，机械臂已收回贴背位。", current_target=t_disp)
            self._print_progress()

            # 6) 满额优雅收工：跳过后续 back-off，稳稳趴在黄篮前退出
            if self.target_count > 0 and new_count >= self.target_count:
                self.ledger["stop_reason"] = "TARGET_COUNT_REACHED"
                self._set_phase("COMPLETED", "任务已完成", STOP_REASON_CN["TARGET_COUNT_REACHED"], status="completed")
                return self.ledger

            self._need_backoff_before_next_cycle = True

        self.ledger["stop_reason"] = "TARGET_COUNT_REACHED"
        self._set_phase("COMPLETED", "任务已完成", STOP_REASON_CN["TARGET_COUNT_REACHED"], status="completed")
        return self.ledger


class PreflightBlockedError(RuntimeError):
    """实机启动前安全/定位门禁未通过（直接输出清晰中文提示，不打印冗余 Python Traceback）。"""


class LiveGo2RobotAdapter:
    """真机适配器：零改动复用既有冻结脚本（go2_posture / go2_look_move_object / patrol_waypoint_runner / run_commissioning_return_only / run_go2.sh）。"""

    def __init__(
        self,
        *,
        run_dir: Path,
        detector_state_file: Path,
        go2_setup: Path,
        mission_yaml: Path,
        dev_yoloe_wrist_url: str,
        prompts_list: list[str],
        memory: SpatialTrashMemory | None = None,
        boundary_file: Path | None = None,
        rgbd_host: str = "192.168.123.117",
        board_host: str = "192.168.123.117",
        motion_backend: str = "sport",
        execute: bool = False,
    ) -> None:
        self.run_dir = Path(run_dir).resolve()
        self.detector_state_file = Path(detector_state_file).resolve()
        self.go2_setup = Path(go2_setup).resolve()
        self.mission_yaml = Path(mission_yaml).resolve()
        self.boundary_file = Path(boundary_file).resolve() if boundary_file is not None else (
            INTEGRATION_DIR / "config" / "lab_full_v1_patrol_boundary.json"
        )
        self.dev_yoloe_wrist_url = str(dev_yoloe_wrist_url)
        self.prompts_list = list(prompts_list)
        self.memory = memory
        self.rgbd_host = str(rgbd_host)
        self.board_host = str(board_host)
        self.motion_backend = str(motion_backend or "sport").strip().lower()
        if self.motion_backend not in ("sport", "rl"):
            raise ValueError(f"Unsupported motion_backend: {self.motion_backend}")
        if self.motion_backend == "rl":
            os.environ["GO2_MOTION_BACKEND"] = "rl"
        self.execute = bool(execute)
        self._step_idx = 0
        self._avoidance_lease = False
        self._nav2_proc: subprocess.Popen | None = None
        self._nav2_log_f: Any = None
        self._collector: Any = None
        self._last_found_xy: tuple[float, float] | None = None
        if self.motion_backend == "rl":
            self._ros_domain_id = str(os.environ.get("GO2_RL_LOCAL_DOMAIN_ID", "10"))
            self._net_iface = "lo"
            self._cyclone_xml = INTEGRATION_DIR / "config" / "cyclonedds_local_lo.xml"
        else:
            self._ros_domain_id = "0"
            self._net_iface = os.environ.get("GO2_WIFI_IFACE", "wlp4s0").strip() or "wlp4s0"
            self._cyclone_xml = INTEGRATION_DIR / "config" / "cyclonedds_wireless.xml"

    def _ros_clean_env(self) -> dict[str, str]:
        env = dict(os.environ)
        for k in ("CONDA_PREFIX", "CONDA_DEFAULT_ENV", "CONDA_PROMPT_MODIFIER", "VIRTUAL_ENV"):
            env.pop(k, None)
        env["UNITREE_NET_IFACE"] = self._net_iface
        env["ROS_DOMAIN_ID"] = self._ros_domain_id
        if self._cyclone_xml.is_file():
            env["CYCLONEDDS_URI"] = f"file://{self._cyclone_xml}"
        env.setdefault("GO2_RGBD_HOST", self.rgbd_host)
        env.setdefault("GO2_TASK_RGBD_RELAY", "127.0.0.1:5606")
        env.setdefault("GO2_TASK_DASHBOARD", "1")
        if self.motion_backend == "rl":
            env["GO2_MOTION_BACKEND"] = "rl"
        return env

    @staticmethod
    def _stop_process_group(proc: subprocess.Popen | None, *, wait_s: float = 12.0) -> None:
        if proc is None or proc.poll() is not None:
            return
        try:
            os.killpg(proc.pid, signal.SIGINT)
        except ProcessLookupError:
            return
        try:
            proc.wait(timeout=wait_s)
            return
        except subprocess.TimeoutExpired:
            pass
        try:
            os.killpg(proc.pid, signal.SIGTERM)
        except ProcessLookupError:
            return
        try:
            proc.wait(timeout=5.0)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(proc.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass

    def _run_ros_bash(self, cmd: str, *, timeout: float = 60.0, check: bool = True) -> subprocess.CompletedProcess:
        cyclone_export = f'export CYCLONEDDS_URI="file://{self._cyclone_xml}"\n' if self._cyclone_xml.is_file() else ""
        script = (
            "set -eo pipefail\n"
            f'export UNITREE_NET_IFACE="{self._net_iface}"\n'
            f'export ROS_DOMAIN_ID="{self._ros_domain_id}"\n'
            "set +u\n"
            f'source "{self.go2_setup}"\n'
            "set -u\n"
            # setup_go2_nav.sh 可能会覆盖 CYCLONEDDS_URI/ROS_DOMAIN_ID，RL 双域隔离模式下在 source 后重新锁定
            f'export UNITREE_NET_IFACE="{self._net_iface}"\n'
            f'export ROS_DOMAIN_ID="{self._ros_domain_id}"\n'
            + cyclone_export
            + f"{cmd}\n"
        )
        return subprocess.run(
            ["/bin/bash", "--noprofile", "--norc", "-c", script],
            env=self._ros_clean_env(),
            check=check,
            timeout=timeout,
            text=True,
            capture_output=True,
        )

    def _manage_avoidance(self, operation: str, confirm: str) -> None:
        if not self.execute:
            return
        self._run_ros_bash(
            f'/usr/bin/python3 "{INTEGRATION_DIR / "manage_return_obstacle_avoidance.py"}" '
            f'"{operation}" --confirm "{confirm}"',
            check=False,
            timeout=25.0,
        )

    def _acquire_avoidance_off(self) -> None:
        if self.motion_backend == "rl":
            return
        if self.execute and not self._avoidance_lease:
            self._avoidance_lease = True
            self._manage_avoidance("prepare-disable", "ATTENDED_RETURN_AVOIDANCE_OFF")

    def _release_avoidance_off(self) -> None:
        if self.motion_backend == "rl":
            return
        if self.execute and self._avoidance_lease:
            self._manage_avoidance("stop-and-restore", "RESTORE_AVOIDANCE_AND_STOP")
            self._avoidance_lease = False

    def _build_nav2_launch_cmd(self) -> str:
        boundary_arg = f'boundary_file:="{self.boundary_file}"' if self.boundary_file.is_file() else 'boundary_file:=""'
        if self.motion_backend == "rl":
            exec_line = (
                f'exec ros2 launch "{INTEGRATION_DIR / "return_to_drop_navigation.launch.py"}" '
                f'use_existing_localization:=true enable_motion_bridge:=false use_rl_odom:=true '
                f'controller_params_file:="{INTEGRATION_DIR / "config" / "drop_return_controller_rl.yaml"}" '
                f'speed:=0.26 angular_speed:=0.38 use_rviz:=false {boundary_arg}\n'
            )
        else:
            exec_line = (
                f'exec ros2 launch "{INTEGRATION_DIR / "return_to_drop_navigation.launch.py"}" '
                f'use_existing_localization:=true speed:=0.14 angular_speed:=0.22 use_rviz:=false {boundary_arg}\n'
            )
        cyclone_export = f'export CYCLONEDDS_URI="file://{self._cyclone_xml}"\n' if self._cyclone_xml.is_file() else ""
        return (
            "set -eo pipefail\n"
            f'export UNITREE_NET_IFACE="{self._net_iface}" ROS_DOMAIN_ID="{self._ros_domain_id}"\n'
            "set +u\n"
            f'source "{self.go2_setup}"\n'
            "set -u\n"
            f'export UNITREE_NET_IFACE="{self._net_iface}" ROS_DOMAIN_ID="{self._ros_domain_id}"\n'
            + cyclone_export
            + exec_line
        )

    def _wait_map_tf_fresh(self, *, max_age_s: float = 1.5, timeout_s: float = 8.0) -> bool:
        """原生 ROS 2 TF 新鲜度门禁：确保 map->base 时间戳已追上当前时钟，避免 Nav2 global_costmap 永久外推超时。"""
        if not self.execute:
            return True
        code = (
            "import sys,time,rclpy\n"
            "from tf2_ros import Buffer, TransformListener\n"
            "rclpy.init(); n=rclpy.create_node('open_trash_tf_fresh_gate')\n"
            "b=Buffer(); l=TransformListener(b,n)\n"
            f"dl=time.monotonic()+{float(timeout_s):.2f}; ok=False\n"
            "while time.monotonic()<dl and rclpy.ok():\n"
            " rclpy.spin_once(n,timeout_sec=0.06)\n"
            " now_s=n.get_clock().now().nanoseconds*1e-9\n"
            " for cf in ('base','base_link'):\n"
            "  try:\n"
            "   tr=b.lookup_transform('map',cf,rclpy.time.Time())\n"
            "   ts=tr.header.stamp.sec+tr.header.stamp.nanosec*1e-9\n"
            f"   if ts<=0.0 or abs(now_s-ts)<={float(max_age_s):.2f}: ok=True; break\n"
            "  except Exception: pass\n"
            " if ok: break\n"
            "n.destroy_node(); rclpy.shutdown(); sys.exit(0 if ok else 1)\n"
        )
        res = self._run_ros_bash(f"/usr/bin/python3 - <<'PYEOF'\n{code}PYEOF", timeout=timeout_s + 5.0, check=False)
        if res.returncode != 0:
            print("[NAV TF GATE WARN] map->base TF 尚未完全追平当前时钟，继续启动 Nav2 并由生命周期等待兜底。", flush=True)
            return False
        return True

    def _start_nav2(self, tag: str) -> None:
        if not self.execute:
            return
        self._stop_nav2()
        self._wait_map_tf_fresh(max_age_s=1.5, timeout_s=6.0)
        self._step_idx += 1
        log_path = self.run_dir / f"step_{self._step_idx:02d}_{tag}_nav2.log"
        self._nav2_log_f = log_path.open("w", encoding="utf-8")
        launch_cmd = self._build_nav2_launch_cmd()
        self._nav2_proc = subprocess.Popen(
            ["/bin/bash", "--noprofile", "--norc", "-c", launch_cmd],
            stdout=self._nav2_log_f,
            stderr=subprocess.STDOUT,
            env=self._ros_clean_env(),
            start_new_session=True,
        )

    def _stop_nav2(self) -> None:
        if self._nav2_proc is not None:
            self._stop_process_group(self._nav2_proc)
            self._nav2_proc = None
            if self.motion_backend == "rl":
                self._run_ros_bash(
                    f'/usr/bin/python3 "{INTEGRATION_DIR / "rl_locomotion_bridge.py"}" --cli stop',
                    timeout=10.0,
                    check=False,
                )
            else:
                self._manage_avoidance("handoff", "STOP_BEFORE_VISUAL_HANDOFF")
        if self._nav2_log_f is not None:
            try:
                self._nav2_log_f.close()
            except Exception:
                pass
            self._nav2_log_f = None

    def preflight(self, *, check_localization: bool = True) -> None:
        """实机预检：(可选RL桥接遥测) -> 温度/定位 -> 板端双相机隧道/:5606中继 -> PiPER准备位 -> 后台TF空间记忆采集器。"""
        if not self.execute:
            print("[DRY-RUN] preflight() 跳过实机检查", flush=True)
            return
        if self.motion_backend == "rl":
            print("[OPEN-TRASH 预检 0/4] 核验 RL 运控桥接遥测 (UDP 19001/19002) 新鲜度与 FSM 状态...", flush=True)
            state_path = Path(os.environ.get("GO2_RL_BRIDGE_STATE_FILE", "/tmp/go2_rl_bridge_state.json"))
            rl_st: dict[str, Any] | None = None
            if state_path.is_file():
                try:
                    rl_st = json.loads(state_path.read_text(encoding="utf-8"))
                except Exception:
                    rl_st = None
            now_w = time.time()
            age_s = (now_w - float(rl_st.get("wall_ts", 0.0))) if isinstance(rl_st, dict) else 999.0
            if not isinstance(rl_st, dict) or not rl_st.get("tel_fresh") or not (0.0 <= age_s <= 1.2):
                raise RuntimeError(
                    f"RL 运控桥接遥测未就绪或已过期 (file={state_path}, age_s={age_s:.2f})！"
                    "请先在板端启动 run_rl_ctrl.sh，并在开发机启动: "
                    "/usr/bin/python3 integration/rl_locomotion_bridge.py --board-ip 192.168.123.117"
                )
            if int(rl_st.get("fsm", -1)) == 4:
                raise RuntimeError("板端 go2_rl_ctrl 当前处于 ESTOP (fsm=4)，拒绝自动启动任务！")
            print(
                f"RL BRIDGE READY: fsm={rl_st.get('fsm_name')}({rl_st.get('fsm')}) "
                f"soc={rl_st.get('soc')}% V={rl_st.get('power_v')}V tilt={rl_st.get('tilt_deg')}deg",
                flush=True,
            )
            rl_need_stand = (int(rl_st.get('fsm', -1)) != 2)
        print("[OPEN-TRASH 预检 1/4] 核验 Go2 电机温度(<65°C) 与 lab_full_v1 定位...", flush=True)
        if self.motion_backend == "rl":
            max_temp_c = float(rl_st.get("max_temp", -1.0)) if isinstance(rl_st, dict) else -1.0
            if max_temp_c < 0.0:
                raise RuntimeError("RL 运控桥接遥测缺少有效电机温度 max_temp，拒绝启动任务！")
            if max_temp_c >= 65.0:
                raise RuntimeError(f"RL 高温阻断：max_temp={max_temp_c:.1f}°C >= 65.0°C，请先卧倒散热！")
            print(f"GO2 THERMAL GUARD (RL UDP): max={max_temp_c:.1f}°C soc={rl_st.get('soc')}% -> 健康区间", flush=True)
        else:
            self._run_ros_bash(
                f'/usr/bin/python3 "{INTEGRATION_DIR / "piper_return_guard.py"}" --check-thermal --timeout 6.0',
                check=True,
                timeout=25.0,
            )
        if check_localization:
            loc_res = self._run_ros_bash(
                f'/usr/bin/python3 "{INTEGRATION_DIR / "check_return_localization.py"}"',
                check=False,
                timeout=25.0,
            )
            loc_out = ((loc_res.stdout or "") + "\n" + (loc_res.stderr or "")).strip()
            if loc_res.returncode != 0:
                if loc_out:
                    print(loc_out, flush=True)
                raise PreflightBlockedError(
                    "地图定位未就绪或尚未在 RViz 点击 '2D Pose Estimate' 对齐初始位姿，已安全阻止发车。"
                )
            if loc_res.stdout:
                print(loc_res.stdout.strip(), flush=True)
        print("[OPEN-TRASH 预检 2/4] 启动/复用板端双相机与监看台 (:5606 中继)...", flush=True)
        pre_st = self._read_state(max_age_s=2.5)
        pre_front_ok = bool(pre_st and pre_st.get("camera_ok") is True)
        pre_piper_ok = False
        try:
            from integration.piper_return_guard import fetch_piper_monitor_state
            mon_data = fetch_piper_monitor_state(timeout_s=0.8)
            pre_piper_ok = bool(mon_data and (mon_data.get("can") or {}).get("connected"))
        except Exception:
            pre_piper_ok = False
        if pre_front_ok and pre_piper_ok:
            print("[OPEN-TRASH 预检 2/4] 板端双相机、监看台(:5606中继)与 PiPER 监视已就绪，直接复用跳过重复拉起。", flush=True)
        else:
            run_go2_env = dict(os.environ)
            run_go2_env["GO2_MOTION_BACKEND"] = self.motion_backend
            subprocess.run(
                ["bash", str(PIPER_DIR / "run_go2.sh"), "start", "--transport", "wireless", "--fast-prepare"],
                env=run_go2_env,
                check=True,
                timeout=45.0,
            )
            dash_net_flag = "--rl" if self.motion_backend == "rl" else "--wireless"
            subprocess.run(
                [
                    "bash",
                    str(INTEGRATION_DIR / "run_task_dashboard.sh"),
                    "--open-once",
                    dash_net_flag,
                    "--host",
                    self.rgbd_host,
                    "--board",
                    self.board_host,
                    "--wrist-mjpeg-url",
                    "http://127.0.0.1:18866/stream.mjpg",
                ],
                env=run_go2_env,
                check=True,
                timeout=30.0,
            )
            env_relay = dict(os.environ)
            env_relay["GO2_TASK_RGBD_RELAY"] = "127.0.0.1:5606"
            subprocess.run(
                ["/usr/bin/python3", str(INTEGRATION_DIR / "wait_front_rgbd_ready.py"), "--timeout", "15"],
                env=env_relay,
                check=True,
                timeout=25.0,
            )
        print("[OPEN-TRASH 预检 3/4] 核验 PiPER-L 贴背平衡准备位...", flush=True)
        subprocess.run(
            ["/usr/bin/python3", str(INTEGRATION_DIR / "piper_return_guard.py"), "--check-piper-carry"],
            check=True,
            timeout=15.0,
        )
        if self.motion_backend == "rl" and locals().get("rl_need_stand", False):
            print("[OPEN-TRASH 预检 3/4] 机械臂已确认贴背，自动切换 Go2 起立至 RL_ACTIVE(2)...", flush=True)
            self.stand_up()
        if self.memory is not None and os.environ.get("GO2_OPEN_TRASH_ENABLE_MEMORY_COLLECTOR", "0") == "1":
            print("[OPEN-TRASH 预检 4/4] 启动后台 TF 连续空间记忆采集器...", flush=True)
            from integration.open_trash.tf_memory_collector import Ros2SpatialMemoryCollector

            self._collector = Ros2SpatialMemoryCollector(
                memory=self.memory,
                detector_state_file=self.detector_state_file,
            )
            self._collector.start()
            # 等待首帧位姿就绪（最多 2.5s）
            t_wait = time.monotonic() + 2.5
            while time.monotonic() < t_wait:
                if self._collector.get_latest_map_pose() is not None:
                    break
                time.sleep(0.1)
        else:
            print("[OPEN-TRASH 预检 4/4] 跳过后台空间记忆采集器（直巡检模式：看到即抓）", flush=True)

    def close(self) -> None:
        if self._collector is not None:
            try:
                self._collector.stop()
            except Exception:
                pass
            self._collector = None
        self._stop_nav2()
        self._release_avoidance_off()

    def _read_state(self, max_age_s: float = 2.5) -> dict[str, Any] | None:
        if not self.detector_state_file.is_file():
            return None
        try:
            st = json.loads(self.detector_state_file.read_text(encoding="utf-8"))
        except Exception:
            return None
        if (time.time() - float(st.get("wall_s", 0.0))) > max_age_s:
            return None
        return st

    def get_robot_pose_xyyaw(self) -> tuple[float, float, float]:
        if not self.execute:
            return (1.676, -0.062, math.radians(90.0))
        if self._collector is not None:
            pose = self._collector.get_latest_map_pose()
            if pose is not None:
                return pose
        res = self._run_ros_bash(
            '/usr/bin/python3 -c "import rclpy,math,time; from tf2_ros import Buffer,TransformListener; '
            'rclpy.init(); n=rclpy.create_node(\'open_trash_tf_once\'); b=Buffer(); l=TransformListener(b,n); '
            't0=time.monotonic(); out=None\n'
            'while time.monotonic()-t0<2.5:\n'
            ' rclpy.spin_once(n,timeout_sec=0.05)\n'
            ' for cf in (\'base\',\'base_link\'):\n'
            '  try:\n'
            '   tr=b.lookup_transform(\'map\',cf,rclpy.time.Time()); q=tr.transform.rotation\n'
            '   yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))\n'
            '   out=(tr.transform.translation.x,tr.transform.translation.y,yaw); break\n'
            '  except Exception: pass\n'
            ' if out is not None: break\n'
            'n.destroy_node(); rclpy.shutdown(); print(out if out else \'(0.0,0.0,0.0)\')"',
            timeout=10.0,
            check=False,
        )
        txt = (res.stdout or "").strip().splitlines()
        if txt:
            try:
                vals = eval(txt[-1], {"__builtins__": {}})  # noqa: S307
                if isinstance(vals, tuple) and len(vals) == 3:
                    return (float(vals[0]), float(vals[1]), float(vals[2]))
            except Exception:
                pass
        return (1.676, -0.062, 0.0)

    def stand_up(self) -> None:
        if not self.execute:
            print(f"[DRY-RUN] stand_up(backend={self.motion_backend})", flush=True)
            return
        chk = subprocess.run(
            ["/usr/bin/python3", str(INTEGRATION_DIR / "piper_return_guard.py"), "--check-piper-carry", "--timeout", "5.0"],
            check=False,
            text=True,
            capture_output=True,
            timeout=12.0,
        )
        if chk.returncode != 0:
            detail = ((chk.stderr or "") + "\n" + (chk.stdout or "")).strip()
            raise RuntimeError(
                "安全联锁阻断起立：PiPER-L 未确认处于贴背平衡位，严禁 Go2 起立！"
                f"请保持趴卧并核查机械臂。detail={detail}"
            )
        if self.motion_backend == "rl":
            self._run_ros_bash(
                f'/usr/bin/python3 "{INTEGRATION_DIR / "rl_locomotion_bridge.py"}" --cli stand',
                timeout=30.0,
                check=True,
            )
            return
        subprocess.run(["bash", str(INTEGRATION_DIR / "go2_posture.sh"), "stand", "--wireless"], check=True, timeout=35.0)

    def lie_down(self) -> None:
        if not self.execute:
            print(f"[DRY-RUN] lie_down(backend={self.motion_backend})", flush=True)
            return
        self._stop_nav2()
        self._release_avoidance_off()
        if self.motion_backend == "rl":
            self._run_ros_bash(
                f'/usr/bin/python3 "{INTEGRATION_DIR / "rl_locomotion_bridge.py"}" --cli lie',
                timeout=30.0,
                check=True,
            )
            return
        subprocess.run(["bash", str(INTEGRATION_DIR / "go2_posture.sh"), "lie", "--wireless"], check=True, timeout=30.0)

    def check_runtime_health(self) -> tuple[bool, str, str]:
        """每轮循环开头持续核验 RL 遥测、电量、温度以及前视视觉流存活状态。"""
        if not self.execute:
            return True, "", "dry-run"
        if self.motion_backend == "rl":
            state_path = Path(os.environ.get("GO2_RL_BRIDGE_STATE_FILE", "/tmp/go2_rl_bridge_state.json"))
            st_doc = None
            if state_path.is_file():
                try:
                    st_doc = json.loads(state_path.read_text(encoding="utf-8"))
                except Exception:
                    st_doc = None
            ok_rl, code_rl, msg_rl = evaluate_rl_runtime_health(st_doc, time.time())
            if not ok_rl:
                return False, code_rl, msg_rl
        st_cam = self._read_state(max_age_s=6.0)
        if not st_cam or st_cam.get("camera_ok") is not True:
            return False, "FRONT_CAMERA_STALE", "前视视觉状态文件已超过 6s 未刷新或 camera_ok!=true"
        return True, "", "ok"

    def back_off_from_basket(self, distance_m: float) -> None:
        if not self.execute:
            print(f"[DRY-RUN] back_off_from_basket({distance_m:.2f}m, backend={self.motion_backend})", flush=True)
            return
        script = INTEGRATION_DIR / ("rl_chassis_actions.py" if self.motion_backend == "rl" else "go2_look_move_object.py")
        self._acquire_avoidance_off()
        try:
            res = self._run_ros_bash(
                f'/usr/bin/python3 "{script}" '
                f'--mode back-off --distance-m {float(distance_m):.3f} '
                f'--execute --confirm GO2_OBJECT_LOOK_MOVE',
                timeout=30.0,
            )
            for ln in (res.stdout or "").splitlines():
                if "BACK-OFF" in ln or "rl_reverse" in ln:
                    print(f"[离篮倒退] {ln.strip()}", flush=True)
        finally:
            self._release_avoidance_off()

    def depart_basket_for_next_cycle(self, distance_m: float) -> None:
        """投篮后安全离篮两步法：① 激光防撞稳退 0.45m；② 按当前侧向动态计算径向脱困方向原地掉头面向开阔场地。"""
        self.back_off_from_basket(distance_m)
        if not self.execute or self.motion_backend != "rl":
            return
        from integration.patrol_controller import compute_basket_radial_escape_point

        cur_pose = self.get_robot_pose_xyyaw()
        basket_xy = self.memory.basket_center_xy if self.memory is not None else (1.849, -0.216)
        fx, fy = compute_basket_radial_escape_point(
            (cur_pose[0], cur_pose[1]), basket_xy, escape_radius_m=1.15, min_y_m=0.65
        )
        print(f"[离篮转向] 已脱离篮沿，原地掉头面向径向开阔脱困方向 ({fx:.2f}, {fy:.2f})...", flush=True)
        res = self._run_ros_bash(
            f'/usr/bin/python3 "{INTEGRATION_DIR / "rl_chassis_actions.py"}" '
            f'--mode face-point --target-x {fx:.3f} --target-y {fy:.3f} '
            f'--skip-if-within-deg 30.0 --yaw-tolerance-deg 18.0 '
            f'--execute --confirm GO2_OBJECT_LOOK_MOVE',
            timeout=25.0,
            check=False,
        )
        if res.returncode != 0:
            print(f"[离篮转向告警] face-point 返回 rc={res.returncode}，继续由巡检安全护栏接管。", flush=True)

    def _excluded_map_points(self, memory: SpatialTrashMemory | None = None) -> list[list[float]]:
        mem = memory if memory is not None else self.memory
        if mem is None:
            return []
        pts: list[list[float]] = []
        with mem._lock:
            for e in mem.entries:
                if e.status in ("COLLECTED", "SKIP_TEMP", "UNREACHABLE", "PICKED_IN_TRANSIT"):
                    pts.append([round(float(e.map_x), 4), round(float(e.map_y), 4)])
        return pts

    def _upsert_extra_candidates(self, memory: SpatialTrashMemory, candidates: list[dict[str, Any]]) -> int:
        """将巡检或导航沿途顺带发现的合法场内目标去重写入记忆队列（obs_count>=3 置 CONFIRMED，否则置 HINT）。"""
        added = 0
        if not candidates:
            return 0
        bx_b, by_b = memory.basket_center_xy
        with memory._lock:
            for c in candidates:
                cls_name = str(c.get("class_name") or c.get("label") or "").strip()
                mxy = c.get("map_xy")
                if not cls_name or not isinstance(mxy, (list, tuple)) or len(mxy) < 2:
                    continue
                mx, my = float(mxy[0]), float(mxy[1])
                if math.hypot(mx - bx_b, my - by_b) <= memory.ignore_basket_radius_m:
                    continue
                conflict = next(
                    (
                        e
                        for e in memory.entries
                        if math.hypot(e.map_x - mx, e.map_y - my) <= 0.32
                        and (
                            e.status in ("COLLECTED", "SKIP_TEMP", "UNREACHABLE", "IN_PROGRESS", "PICKED_IN_TRANSIT")
                            or e.label == cls_name
                        )
                    ),
                    None,
                )
                obs_cnt = int(c.get("obs_count", 2) or 2)
                if conflict is not None:
                    if conflict.status in ("HINT", "TENTATIVE", "GONE") and conflict.label == cls_name:
                        conflict.last_seen_ts = time.time()
                        if obs_cnt >= 3:
                            conflict.static_obs_count = max(conflict.static_obs_count, 3)
                            conflict.status = "CONFIRMED"
                    continue
                status = "CONFIRMED" if obs_cnt >= 3 else "HINT"
                new_e = TrashMemoryEntry(
                    id=memory._new_id(),
                    label=cls_name,
                    map_x=mx,
                    map_y=my,
                    status=status,
                    static_obs_count=3 if status == "CONFIRMED" else 0,
                    hint_obs_count=obs_cnt,
                    last_seen_ts=time.time(),
                    static_samples_xy=[[mx, my]] if status == "CONFIRMED" else [],
                )
                memory.entries.append(new_e)
                added += 1
                print(
                    f"[QUEUE+1] 沿途发现场内候选 {new_e.id}({cls_name}) map=({mx:.2f},{my:.2f}) status={status}",
                    flush=True,
                )
            if added > 0:
                memory.save()
        return added

    def refresh_stationary_anchor(
        self,
        entry: TrashMemoryEntry,
        anchor_body_xyz: tuple[float, float, float],
    ) -> tuple[float, float, float]:
        """写 approach_lock 前读取最新静止帧校正刹停惯性带来的 body_xyz 偏移。"""
        if not self.execute:
            return anchor_body_xyz
        st = self._read_state(max_age_s=1.0)
        if not st:
            return anchor_body_xyz
        r_ref = math.hypot(float(anchor_body_xyz[0]), float(anchor_body_xyz[1]))
        best_xyz: tuple[float, float, float] | None = None
        best_score = float("inf")
        for d in (st.get("open_detections") or []):
            dlbl = str(d.get("label") or "").strip()
            xyz = d.get("body_xyz")
            if not isinstance(xyz, (list, tuple)) or len(xyz) < 3:
                continue
            bx, by, bz = float(xyz[0]), float(xyz[1]), float(xyz[2])
            r_cur = math.hypot(bx, by)
            if abs(r_cur - r_ref) > max(0.50, 0.45 * r_ref):
                continue
            euclid = math.hypot(bx - anchor_body_xyz[0], by - anchor_body_xyz[1])
            if euclid > max(0.55, 0.45 * r_ref):
                continue
            # 3D 位置优先刷新，同类或语义标签仅给轻微加分，不因刹停瞬间标签微跳而拒绝刷新
            bonus = -0.05 if dlbl == entry.label else (-0.02 if dlbl.lower() != "unknown object" else 0.0)
            score = abs(r_cur - r_ref) + 0.4 * euclid + bonus
            if score < best_score:
                best_score = score
                best_xyz = (bx, by, bz)
        if best_xyz is not None:
            print(
                f"[LOCK-REFRESH] {entry.id}({entry.label}) 静止锚点校正: "
                f"({anchor_body_xyz[0]:.2f},{anchor_body_xyz[1]:+.2f}) -> ({best_xyz[0]:.2f},{best_xyz[1]:+.2f})",
                flush=True,
            )
            return best_xyz
        return anchor_body_xyz

    def navigate_to_pre_observation(
        self,
        entry: TrashMemoryEntry,
        pose: PreObservationPose,
    ) -> tuple[bool, Any]:
        if not self.execute:
            print(
                f"[DRY-RUN] navigate_to_pre_observation({entry.id}:{entry.label} -> "
                f"map=({pose.map_x:.2f},{pose.map_y:.2f},yaw={math.degrees(pose.map_yaw_rad):.1f}deg))",
                flush=True,
            )
            return True, (1.0, 0.0, 0.05)
        yaw_deg = math.degrees(pose.map_yaw_rad)
        print(f"[NAV] 前往 {entry.id}({entry.label}) 预观测点 ({pose.map_x:.2f}, {pose.map_y:.2f}, {yaw_deg:.1f}°)", flush=True)
        self._release_avoidance_off()
        if self.motion_backend == "rl":
            self._run_ros_bash(
                f'/usr/bin/python3 "{INTEGRATION_DIR / "rl_chassis_actions.py"}" '
                f'--mode face-point --target-x {pose.map_x:.4f} --target-y {pose.map_y:.4f} '
                f'--skip-if-within-deg 45.0 --yaw-tolerance-deg 22.0 '
                f'--execute --confirm GO2_OBJECT_LOOK_MOVE',
                timeout=20.0,
                check=False,
            )
        excluded_pts = self._excluded_map_points()
        allowed_labels = list(self.prompts_list)
        self._start_nav2(f"nav_{entry.id}")
        try:
            helper_code = (
                "import json,math,sys,time,rclpy\n"
                "from pathlib import Path\n"
                "from rclpy.action import ActionClient\n"
                "from rclpy.time import Time\n"
                "from rclpy.duration import Duration\n"
                "from tf2_ros import Buffer, TransformListener\n"
                "from lifecycle_msgs.msg import State as LifecycleState\n"
                "from lifecycle_msgs.srv import GetState\n"
                "from nav2_msgs.action import NavigateToPose\n"
                "from geometry_msgs.msg import PoseStamped, Twist\n"
                "from std_srvs.srv import Trigger\n"
                f"sys.path.insert(0, {str(INTEGRATION_DIR)!r})\n"
                "from patrol_waypoint_runner import is_target_allowed_in_map, load_patrol_site_config\n"
                f"SITE_CFG=load_patrol_site_config(Path({str(self.mission_yaml)!r}), Path({str(self.boundary_file)!r}) if Path({str(self.boundary_file)!r}).is_file() else None)\n"
                f"STATE=Path({str(self.detector_state_file)!r})\n"
                f"LABEL={entry.label!r}\n"
                f"ALLOWED=set({allowed_labels!r})\n"
                f"EXCLUDED={excluded_pts!r}\n"
                f"TX,TY={entry.map_x:.4f},{entry.map_y:.4f}\n"
                "def yaw_q(q): return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))\n"
                "def is_excl(xy): return any(math.hypot(xy[0]-p[0],xy[1]-p[1])<=0.28 for p in EXCLUDED)\n"
                "rclpy.init(); n=rclpy.create_node('open_trash_nav_pre')\n"
                "tb=Buffer(); tl=TransformListener(tb,n)\n"
                "brake_pub=n.create_publisher(Twist,'/cmd_vel',10)\n"
                "rl_stop=n.create_client(Trigger,'/go2_rl/stop')\n"
                "def fast_brake(gh_obj):\n"
                " z=Twist()\n"
                " for _ in range(4): brake_pub.publish(z)\n"
                " if rl_stop.service_is_ready():\n"
                "  try: rl_stop.call_async(Trigger.Request())\n"
                "  except Exception: pass\n"
                " cfut=gh_obj.cancel_goal_async(); t_c=time.monotonic()+1.2\n"
                " while time.monotonic()<t_c and not cfut.done(): brake_pub.publish(z); rclpy.spin_once(n,timeout_sec=0.03)\n"
                "c=ActionClient(n,NavigateToPose,'/navigate_to_pose')\n"
                "lnodes=('planner_server','controller_server','behavior_server','bt_navigator','velocity_smoother','smoother_server')\n"
                "lclis={nm:n.create_client(GetState,f'/{nm}/get_state') for nm in lnodes}\n"
                "act_set=set(); pend={}; dl_act=time.monotonic()+35.0\n"
                "while time.monotonic()<dl_act and rclpy.ok():\n"
                " rclpy.spin_once(n,timeout_sec=0.06)\n"
                " for nm,cl in lclis.items():\n"
                "  if nm in act_set: continue\n"
                "  f=pend.get(nm)\n"
                "  if f is None:\n"
                "   if cl.service_is_ready(): pend[nm]=cl.call_async(GetState.Request())\n"
                "  elif f.done():\n"
                "   pend.pop(nm,None)\n"
                "   try:\n"
                "    r=f.result()\n"
                "    if r and int(r.current_state.id)==int(LifecycleState.PRIMARY_STATE_ACTIVE): act_set.add(nm)\n"
                "   except Exception: pass\n"
                " if c.server_is_ready() and len(act_set)==len(lnodes): break\n"
                "if not (c.server_is_ready() and len(act_set)==len(lnodes)):\n"
                " print('NAV_SERVER_TIMEOUT'); n.destroy_node(); rclpy.shutdown(); raise SystemExit(3)\n"
                "t_warm=time.monotonic()+0.6\n"
                "while time.monotonic()<t_warm and rclpy.ok(): rclpy.spin_once(n,timeout_sec=0.05)\n"
                "g=NavigateToPose.Goal(); g.pose=PoseStamped(); g.pose.header.frame_id='map'\n"
                "g.pose.header.stamp=n.get_clock().now().to_msg()\n"
                f"g.pose.pose.position.x={pose.map_x:.4f}; g.pose.pose.position.y={pose.map_y:.4f}\n"
                f"g.pose.pose.orientation.z=math.sin({pose.map_yaw_rad:.5f}/2); g.pose.pose.orientation.w=math.cos({pose.map_yaw_rad:.5f}/2)\n"
                "sf=c.send_goal_async(g); rclpy.spin_until_future_complete(n,sf,timeout_sec=8.0)\n"
                "gh=sf.result()\n"
                "if not gh or not gh.accepted: print('NAV_REJECTED'); n.destroy_node(); rclpy.shutdown(); raise SystemExit(4)\n"
                "rf=gh.get_result_async(); deadline=time.monotonic()+45.0\n"
                "last_seq=-1; hits=[]; extra_clusters=[]; preempt_streak={}\n"
                "def rec_extra(lbl,mx,my,bx,by,conf):\n"
                " for ec in extra_clusters:\n"
                "  if ec['class_name']==lbl and math.hypot(mx-ec['map_xy'][0],my-ec['map_xy'][1])<=0.32:\n"
                "   ec['obs_count']+=1; ec['map_xy']=[0.5*ec['map_xy'][0]+0.5*mx,0.5*ec['map_xy'][1]+0.5*my]; ec['body_xyz']=[bx,by,0.05]; return ec\n"
                " ec={'class_name':lbl,'map_xy':[mx,my],'body_xyz':[bx,by,0.05],'confidence':conf,'obs_count':1}; extra_clusters.append(ec); return ec\n"
                "def settle_latest(want_lbl,ref_xy,wait_s=0.45):\n"
                " te=time.monotonic()+wait_s; best=None; sseq=last_seq\n"
                " while time.monotonic()<te and rclpy.ok():\n"
                "  rclpy.spin_once(n,timeout_sec=0.04)\n"
                "  try: st2=json.loads(STATE.read_text(encoding='utf-8'))\n"
                "  except Exception: continue\n"
                "  if not st2.get('camera_ok') or int(st2.get('seq',-1))<=sseq: continue\n"
                "  sseq=int(st2['seq'])\n"
                "  for d2 in (st2.get('open_detections') or []):\n"
                "   if str(d2.get('label'))!=want_lbl: continue\n"
                "   bx2,by2,bz2=[float(v) for v in d2['body_xyz']]\n"
                "   best=(bx2,by2,bz2); break\n"
                " return best\n"
                "while time.monotonic()<deadline and not rf.done() and rclpy.ok():\n"
                " rclpy.spin_once(n,timeout_sec=0.05)\n"
                " if STATE.is_file():\n"
                "  try: st=json.loads(STATE.read_text(encoding='utf-8'))\n"
                "  except Exception: st=None\n"
                "  if st and st.get('camera_ok') and int(st.get('seq',-1))>last_seq:\n"
                "   last_seq=int(st['seq']); matched=None; tr=None\n"
                "   for cf in ('base','base_link'):\n"
                "    try: tr=tb.lookup_transform('map',cf,Time(),timeout=Duration(seconds=0.03)); break\n"
                "    except Exception: tr=None\n"
                "   if tr is not None:\n"
                "    rx,ry=tr.transform.translation.x,tr.transform.translation.y; ryaw=yaw_q(tr.transform.rotation)\n"
                "    mp=(rx,ry,ryaw); dist_to_goal_obj=math.hypot(TX-rx,TY-ry); seen_other=set()\n"
                "    for d in (st.get('open_detections') or []):\n"
                "     lbl=str(d.get('label') or '').strip()\n"
                "     if lbl not in ALLOWED: continue\n"
                "     bx,by,bz=[float(v) for v in d['body_xyz']]\n"
                "     ok_m,_,oxy=is_target_allowed_in_map(mp,bx,by,SITE_CFG)\n"
                "     if not ok_m or oxy is None or is_excl(oxy): continue\n"
                "     mx,my=oxy\n"
                "     if lbl==LABEL and math.hypot(mx-TX,my-TY)<=0.42:\n"
                "      if bx<=1.45: matched=(bx,by,bz)\n"
                "     else:\n"
                "      ec=rec_extra(lbl,mx,my,bx,by,float(d.get('confidence',0.5)))\n"
                "      seen_other.add(lbl)\n"
                "      if bx<=1.15 and bx+0.25<dist_to_goal_obj:\n"
                "       preempt_streak[lbl]=preempt_streak.get(lbl,0)+1\n"
                "       if preempt_streak[lbl]>=2:\n"
                "        fast_brake(gh)\n"
                "        ref_b=settle_latest(lbl,(mx,my)) or (bx,by,bz)\n"
                "        print('NAV_EXTRA_CANDS:'+json.dumps([x for x in extra_clusters if x['obs_count']>=2]))\n"
                "        print('NAV_PREEMPT_HIT:'+json.dumps({'label':lbl,'map_xy':[mx,my],'body_xyz':list(ref_b)}))\n"
                "        n.destroy_node(); rclpy.shutdown(); raise SystemExit(0)\n"
                "    for k in list(preempt_streak.keys()):\n"
                "     if k not in seen_other: preempt_streak.pop(k,None)\n"
                "   if matched is not None:\n"
                "    hits.append(matched)\n"
                "    if len(hits)>=2:\n"
                "     fast_brake(gh)\n"
                "     ref_b=settle_latest(LABEL,(TX,TY)) or hits[-1]\n"
                "     print('NAV_EXTRA_CANDS:'+json.dumps([x for x in extra_clusters if x['obs_count']>=2]))\n"
                "     print('NAV_EARLY_HIT:' + json.dumps(list(ref_b)))\n"
                "     n.destroy_node(); rclpy.shutdown(); raise SystemExit(0)\n"
                "   else: hits.clear()\n"
                "print('NAV_EXTRA_CANDS:'+json.dumps([x for x in extra_clusters if x['obs_count']>=2]))\n"
                "if not rf.done():\n"
                " cfut=gh.cancel_goal_async(); t_c=time.monotonic()+2.0\n"
                " while time.monotonic()<t_c and not cfut.done(): rclpy.spin_once(n,timeout_sec=0.04)\n"
                " print('NAV_TIMEOUT'); n.destroy_node(); rclpy.shutdown(); raise SystemExit(5)\n"
                "res=rf.result()\n"
                "st_code=getattr(res,'status',-1)\n"
                "print('NAV_OK' if res and int(st_code)==4 else f'NAV_STATUS_{st_code}')\n"
                "n.destroy_node(); rclpy.shutdown()\n"
            )
            res = self._run_ros_bash(
                "/usr/bin/python3 - <<'PYEOF'\n" + helper_code + "PYEOF",
                timeout=110.0,
                check=False,
            )
            out_txt = (res.stdout or "").strip()
            if self.memory is not None:
                for line in out_txt.splitlines():
                    if line.startswith("NAV_EXTRA_CANDS:"):
                        try:
                            cands = json.loads(line.split("NAV_EXTRA_CANDS:", 1)[1])
                            self._upsert_extra_candidates(self.memory, cands)
                        except Exception:
                            pass
            for line in reversed(out_txt.splitlines()):
                if line.startswith("NAV_PREEMPT_HIT:") and self.memory is not None:
                    pdoc = json.loads(line.split("NAV_PREEMPT_HIT:", 1)[1])
                    pmx, pmy = float(pdoc["map_xy"][0]), float(pdoc["map_xy"][1])
                    plbl = str(pdoc["label"])
                    pxyz = tuple(float(v) for v in pdoc["body_xyz"])
                    with self.memory._lock:
                        pe = next(
                            (
                                e
                                for e in self.memory.entries
                                if e.label == plbl
                                and e.status not in ("COLLECTED", "SKIP_TEMP", "PICKED_IN_TRANSIT")
                                and math.hypot(e.map_x - pmx, e.map_y - pmy) <= 0.35
                            ),
                            None,
                        )
                        if pe is None:
                            pe = TrashMemoryEntry(
                                id=self.memory._new_id(),
                                label=plbl,
                                map_x=pmx,
                                map_y=pmy,
                                status="CONFIRMED",
                                static_obs_count=3,
                                last_seen_ts=time.time(),
                                static_samples_xy=[[pmx, pmy]],
                            )
                            self.memory.entries.append(pe)
                        else:
                            pe.status = "CONFIRMED"
                            pe.static_obs_count = max(pe.static_obs_count, 3)
                            pe.last_seen_ts = time.time()
                        self.memory.save()
                    print(
                        f"[NAV PREEMPT->GRASP] 导航途中发现更近合法目标 {pe.id}({plbl}) "
                        f"body=({pxyz[0]:.2f},{pxyz[1]:+.2f})，立即抢占接管！（原目标 {entry.id} 保留队列）",
                        flush=True,
                    )
                    return True, (pe, pxyz)
                if line.startswith("NAV_EARLY_HIT:"):
                    xyz = json.loads(line.split("NAV_EARLY_HIT:", 1)[1])
                    return True, (float(xyz[0]), float(xyz[1]), float(xyz[2]))
                if line == "NAV_OK":
                    return True, None
            err_tail = ((res.stderr or "") + "\n" + out_txt).strip().splitlines()[-4:]
            print(f"[NAV WARN] {entry.id}({entry.label}) 预观测点导航未达 (rc={res.returncode}): {' | '.join(err_tail)}", flush=True)
            return False, None
        finally:
            self._stop_nav2()

    def verify_target_stationary(
        self,
        entry: TrashMemoryEntry,
        *,
        allow_small_fan_scan: bool,
    ) -> tuple[bool, tuple[float, float, float] | None]:
        if not self.execute:
            return True, (1.0, 0.0, 0.05)
        hits: list[tuple[float, float, float]] = []
        deadline = time.monotonic() + 2.5
        last_seq = -1
        while time.monotonic() < deadline and len(hits) < 3:
            st = self._read_state()
            if st and int(st.get("seq", -1)) > last_seq:
                last_seq = int(st["seq"])
                for d in st.get("open_detections") or []:
                    if str(d.get("label")) == entry.label:
                        xyz = d["body_xyz"]
                        hits.append((float(xyz[0]), float(xyz[1]), float(xyz[2])))
                        break
            time.sleep(0.06)
        if len(hits) >= 3:
            bx = sorted(p[0] for p in hits)[len(hits) // 2]
            by = sorted(p[1] for p in hits)[len(hits) // 2]
            bz = sorted(p[2] for p in hits)[len(hits) // 2]
            return True, (bx, by, bz)
        if allow_small_fan_scan:
            self._step_idx += 1
            res_file = self.run_dir / f"step_{self._step_idx:02d}_fan_scan.json"
            self._acquire_avoidance_off()
            try:
                _scan_script = INTEGRATION_DIR / ("rl_chassis_actions.py" if self.motion_backend == "rl" else "go2_look_move_object.py")
                res = self._run_ros_bash(
                    f'/usr/bin/python3 "{_scan_script}" '
                    f'--mode scan360 --classes "{entry.label}" '
                    f'--detector-state-file "{self.detector_state_file}" '
                    f'--result-file "{res_file}" '
                    f'--mission-yaml "{self.mission_yaml}" '
                    f'--scan-step-deg 25.0 --scan-max-steps 2 --scan-dwell-s 1.2 '
                    f'--execute --confirm GO2_OBJECT_LOOK_MOVE',
                    timeout=35.0,
                    check=False,
                )
            finally:
                self._release_avoidance_off()
            if res.returncode == 0 and res_file.is_file():
                doc = json.loads(res_file.read_text(encoding="utf-8"))
                return True, (float(doc["body_x_m"]), float(doc["body_y_m"]), 0.05)
        return False, None

    def run_patrol_sweep(self, memory: SpatialTrashMemory) -> Any:
        if not self.execute:
            print("[DRY-RUN] run_patrol_sweep() -> 无新增目标", flush=True)
            return False
        self._step_idx += 1
        res_file = self.run_dir / f"step_{self._step_idx:02d}_patrol.json"
        excl_file = self.run_dir / "patrol_exclude.json"
        atomic_write_json(excl_file, {"excluded_map_xy": self._excluded_map_points(memory)})
        patrol_classes = list(self.prompts_list)
        if os.environ.get("GO2_DEPTH_FOREGROUND_ENABLE", "1").strip().lower() not in ("0", "false", "no", "off"):
            if "unknown object" not in patrol_classes:
                patrol_classes.append("unknown object")
        classes_csv = ",".join(patrol_classes)
        boundary_flag = f'--boundary-file "{self.boundary_file}" ' if self.boundary_file.is_file() else ""
        last_xy_flag = (
            f'--last-found-xy "{self._last_found_xy[0]:.4f},{self._last_found_xy[1]:.4f}" '
            if self._last_found_xy is not None
            else ""
        )
        self._release_avoidance_off()

        # RL 后端首选方案 B 统一三站 360° 巡检控制器（免 Nav2 冷启，100% 无盲区覆盖；仅遇未知障碍 code=20 回退 Nav2）
        used_scheme_b = False
        if self.motion_backend == "rl" and os.environ.get("GO2_RL_SCHEME_B_PATROL", "1") != "0":
            res_b = self._run_ros_bash(
                f'/usr/bin/python3 "{INTEGRATION_DIR / "patrol_controller.py"}" '
                f'--classes "{classes_csv}" '
                f'--detector-state-file "{self.detector_state_file}" '
                f'--mission-yaml "{self.mission_yaml}" '
                f'{boundary_flag}'
                f'{last_xy_flag}'
                f'--exclude-file "{excl_file}" '
                f'--result-file "{res_file}" '
                f'--timeout-s 165.0 '
                f'--execute --confirm GO2_WAYPOINT_PATROL',
                timeout=195.0,
                check=False,
            )
            b_lines = [ln.strip() for ln in ((res_b.stdout or "") + "\n" + (res_b.stderr or "")).splitlines() if ln.strip() and not ln.startswith("[unitree setup]") and not ln.startswith("[go2 nav setup]")]
            for ln in b_lines[-10:]:
                print(ln, flush=True)
            if res_b.returncode != 20:
                res = res_b
                used_scheme_b = True
            else:
                reason_tail = b_lines[-1] if b_lines else "未知原因"
                print(f"[三站巡检-方案B] 触发回退 Nav2 (code=20，原因: {reason_tail})...", flush=True)

        if not used_scheme_b:
            self._start_nav2("patrol")
            try:
                res = self._run_ros_bash(
                    f'/usr/bin/python3 "{INTEGRATION_DIR / "patrol_waypoint_runner.py"}" '
                    f'--classes "{classes_csv}" '
                    f'--detector-state-file "{self.detector_state_file}" '
                    f'--mission-yaml "{self.mission_yaml}" '
                    f'{boundary_flag}'
                    f'{last_xy_flag}'
                    f'--exclude-file "{excl_file}" '
                    f'--result-file "{res_file}" '
                    f'--timeout-s 150.0 '
                    f'--execute --confirm GO2_WAYPOINT_PATROL',
                    timeout=190.0,
                    check=False,
                )
            finally:
                self._stop_nav2()

        doc: dict[str, Any] = {}
        if res_file.is_file():
            try:
                doc = json.loads(res_file.read_text(encoding="utf-8"))
            except Exception:
                doc = {}
        extra_added = self._upsert_extra_candidates(memory, list(doc.get("candidates") or []))

        if res.returncode == 0 and doc:
            raw_xy = doc.get("map_xy") or doc.get("target_map_xy")
            if doc.get("found") and isinstance(raw_xy, list) and len(raw_xy) == 2:
                mx, my = float(raw_xy[0]), float(raw_xy[1])
                self._last_found_xy = (mx, my)
                cls_name = str(doc.get("class_name") or "plastic bottle")
                bx = float(doc.get("body_x", 0.0) or 0.0)
                by = float(doc.get("body_y", 0.0) or 0.0)
                bz = float(doc.get("body_z", 0.05) or 0.05)
                with memory._lock:
                    existing = next(
                        (
                            e
                            for e in memory.entries
                            if e.label == cls_name
                            and e.status not in ("PICKED_IN_TRANSIT", "COLLECTED", "SKIP_TEMP", "UNREACHABLE")
                            and math.hypot(e.map_x - mx, e.map_y - my) <= 0.35
                        ),
                        None,
                    )
                    if existing is not None:
                        existing.last_seen_ts = time.time()
                        existing.status = "CONFIRMED"
                        existing.static_obs_count = max(existing.static_obs_count, 3)
                        entry_obj = existing
                    else:
                        entry_obj = TrashMemoryEntry(
                            id=memory._new_id(),
                            label=cls_name,
                            map_x=mx,
                            map_y=my,
                            status="CONFIRMED",
                            static_obs_count=3,
                            last_seen_ts=time.time(),
                            static_samples_xy=[[mx, my]],
                        )
                        memory.entries.append(entry_obj)
                    memory.save()
                if bx > 0.05:
                    print(
                        f"[PATROL->GRASP] 巡检锁定 {entry_obj.id}({cls_name}) "
                        f"body=({bx:.2f},{by:+.2f}) -> 直接靠近抓取！",
                        flush=True,
                    )
                    return entry_obj, (bx, by, bz)
                return True
        if res.returncode == 12 or doc.get("reason") == "front_camera_stale":
            print("[巡检中止] 前视视觉流断流超过 6s，拒绝误报清场。", file=sys.stderr, flush=True)
            return "CAMERA_STALE"
        if doc.get("reason") == "nav2_aborted_consecutive":
            return "RETRY_PATROL"
        if used_scheme_b and res.returncode == 10:
            # 方案 B 已在全部 3 个观察站完成 360° 零死角覆盖，直接确认清场，无需重复跑终点 scan360
            return False

        # 仅在回退 Nav2 传统 3 航点模式未命中时，在当前安全北侧点补 1 次 RL 360° 原地环视
        if self.motion_backend == "rl" and not used_scheme_b:
            self._step_idx += 1
            scan_file = self.run_dir / f"step_{self._step_idx:02d}_scan360.json"
            print("[巡检 360° 补盲] 北侧 3 航点沿途未命中，当前安全点启动 RL 360° 原地环视补扫...", flush=True)
            scan_res = self._run_ros_bash(
                f'/usr/bin/python3 "{INTEGRATION_DIR / "rl_chassis_actions.py"}" '
                f'--mode scan360 --classes "{classes_csv}" '
                f'--detector-state-file "{self.detector_state_file}" '
                f'--mission-yaml "{self.mission_yaml}" '
                f'--exclude-file "{excl_file}" '
                f'--result-file "{scan_file}" '
                f'--scan-step-deg 45.0 --scan-max-steps 8 --scan-dwell-s 1.1 --scan-consecutive 2 '
                f'--execute --confirm GO2_OBJECT_LOOK_MOVE',
                timeout=55.0,
                check=False,
            )
            if scan_res.returncode == 0 and scan_file.is_file():
                try:
                    sdoc = json.loads(scan_file.read_text(encoding="utf-8"))
                except Exception:
                    sdoc = {}
                if sdoc.get("found"):
                    cls_name = str(sdoc.get("class_name") or "plastic bottle")
                    bx = float(sdoc.get("body_x_m", 0.0) or 0.0)
                    by = float(sdoc.get("body_y_m", 0.0) or 0.0)
                    mxy = sdoc.get("map_xy")
                    if isinstance(mxy, list) and len(mxy) == 2:
                        mx, my = float(mxy[0]), float(mxy[1])
                    else:
                        rp = self.get_robot_pose_xyyaw()
                        mx = rp[0] + math.cos(rp[2]) * bx - math.sin(rp[2]) * by
                        my = rp[1] + math.sin(rp[2]) * bx + math.cos(rp[2]) * by
                    self._last_found_xy = (mx, my)
                    with memory._lock:
                        entry_obj = TrashMemoryEntry(
                            id=memory._new_id(),
                            label=cls_name,
                            map_x=mx,
                            map_y=my,
                            status="CONFIRMED",
                            static_obs_count=3,
                            last_seen_ts=time.time(),
                            static_samples_xy=[[mx, my]],
                        )
                        memory.entries.append(entry_obj)
                        memory.save()
                    if bx > 0.05:
                        print(
                            f"[360°补盲->GRASP] 原地环视锁定 {entry_obj.id}({trash_cn(cls_name)}) "
                            f"body=({bx:.2f},{by:+.2f}) -> 直接靠近抓取！",
                            flush=True,
                        )
                        return entry_obj, (bx, by, 0.05)

        if extra_added > 0:
            return True
        return False

    def approach_locked_target(
        self,
        entry: TrashMemoryEntry,
        anchor_body_xyz: tuple[float, float, float],
        lock_file: Path,
    ) -> bool:
        if not self.execute:
            print(f"[DRY-RUN] approach_locked_target({entry.id}:{entry.label}, lock={lock_file.name})", flush=True)
            return True
        self._step_idx += 1
        res_file = self.run_dir / f"step_{self._step_idx:02d}_approach_{entry.id}.json"
        self._acquire_avoidance_off()
        try:
            _app_script = INTEGRATION_DIR / ("rl_chassis_actions.py" if self.motion_backend == "rl" else "go2_look_move_object.py")
            lock_arg = f'--lock-file "{lock_file}" ' if self.motion_backend == "rl" else ""
            sem_csv = ",".join(self.prompts_list)
            extra_verify_args = (
                f'--initial-label "{entry.label}" --semantic-classes "{sem_csv}" '
                if self.motion_backend == "rl"
                else ""
            )
            res = self._run_ros_bash(
                f'/usr/bin/python3 "{_app_script}" '
                f'--mode approach --target-class open_target '
                f'--fallback-class "{entry.label}" '
                f'{extra_verify_args}'
                f'--detector-state-file "{self.detector_state_file}" '
                f'{lock_arg}'
                f'--result-file "{res_file}" '
                f'--mission-yaml "{self.mission_yaml}" '
                f'--final-body-x 0.420 '
                f'--hint-body-x {anchor_body_xyz[0]:.3f} --hint-body-y {anchor_body_xyz[1]:.3f} '
                f'--execute --confirm GO2_OBJECT_LOOK_MOVE',
                timeout=80.0,
                check=False,
            )
            if res.returncode == 0 and res_file.is_file():
                try:
                    rdoc = json.loads(res_file.read_text(encoding="utf-8"))
                    v_lbl = str(rdoc.get("verified_label") or "").strip()
                    if v_lbl and v_lbl.lower() not in ("unknown object", "unknown_object") and v_lbl != entry.label:
                        old_lbl = entry.label
                        entry.label = v_lbl
                        if self.memory is not None:
                            self.memory.save()
                        print(
                            f"[近距定类纠偏] {entry.id}: {trash_cn(old_lbl)}({old_lbl}) -> "
                            f"{trash_cn(v_lbl)}({v_lbl})，已同步传给腕部抓取！",
                            flush=True,
                        )
                except Exception:
                    pass
            if res.returncode == 6 and res_file.is_file():
                try:
                    rdoc6 = json.loads(res_file.read_text(encoding="utf-8"))
                    rej_xy = rdoc6.get("rejected_map_xy")
                    if isinstance(rej_xy, list) and len(rej_xy) == 2:
                        entry.map_x = float(rej_xy[0])
                        entry.map_y = float(rej_xy[1])
                        if self.memory is not None:
                            self.memory.save()
                except Exception:
                    pass
            if res.returncode != 0:
                log_file = self.run_dir / f"step_{self._step_idx:02d}_approach_{entry.id}.log"
                try:
                    log_file.write_text(
                        f"rc={res.returncode}\n--- STDOUT ---\n{res.stdout or ''}\n--- STDERR ---\n{res.stderr or ''}\n",
                        encoding="utf-8",
                    )
                except Exception:
                    pass
                tail = ((res.stderr or "") + "\n" + (res.stdout or "")).strip().splitlines()[-8:]
                tag = "[近距细看排除]" if res.returncode == 6 else "[靠近失败]"
                print(
                    f"{tag} {entry.id}({trash_cn(entry.label)}) rc={res.returncode} "
                    f"日志={log_file.name}: {' | '.join(tail)}",
                    flush=True,
                )
            return res.returncode == 0
        finally:
            self._release_avoidance_off()

    def execute_grasp(self, entry: TrashMemoryEntry) -> PickOutcome:
        if not self.execute:
            print(f"[DRY-RUN] execute_grasp({entry.id}:{entry.label})", flush=True)
            return PickOutcome(success=True, grasp_mode_used="solid_antipodal", duration_s=0.1)
        t0 = time.monotonic()
        cmd = [
            "bash",
            str(PIPER_DIR / "run_go2.sh"),
            "start",
            "--transport", "wireless",
            "--fast-prepare",
            "--grasp-backend", "grasp6dof",
            "--grasp-mode", "auto_geometry",
            "--vision-backend", "dev_yoloe",
            "--vision-url", self.dev_yoloe_wrist_url,
            "--target-prompt", entry.label,
            "--object", entry.label.replace(" ", "_"),
            "--side", "front",
            "--sdk-checked-waypoints",
            "--execute",
            "--confirm", "ATTENDED_GO2_PIPER",
        ]
        grasp_env = dict(os.environ)
        if self.motion_backend == "rl":
            grasp_env["GO2_MOTION_BACKEND"] = "rl"
        try:
            proc = subprocess.run(cmd, env=grasp_env, check=False, text=True, capture_output=True, timeout=180.0)
            rc = proc.returncode
            out_all = (proc.stdout or "") + "\n" + (proc.stderr or "")
        except subprocess.TimeoutExpired as exc:
            rc = 124
            out_all = f"GRASP_TIMEOUT_180S: {exc}\n{(exc.stdout or '')}\n{(exc.stderr or '')}"
            print(f"[GRASP TIMEOUT] {entry.id}({entry.label}) 超过 180s，等待板端租约安全中止后核查机械臂...", flush=True)
            time.sleep(3.0)
        elapsed = time.monotonic() - t0
        if rc == 0:
            mode_used = "rim_wall" if "mode=rim_wall" in out_all else "solid_antipodal"
            return PickOutcome(success=True, grasp_mode_used=mode_used, duration_s=elapsed)
        err_code = "TIMEOUT" if rc == 124 else "ERROR"
        if "OBJECT_TOO_WIDE" in out_all:
            err_code = "OBJECT_TOO_WIDE"
        elif "DEPTH_INSUFFICIENT" in out_all:
            err_code = "DEPTH_INSUFFICIENT"
        elif "贴背空载夹爪开度异常" in out_all or "贴背准备位偏差过大" in out_all:
            err_code = "GRIPPER_OR_ARM_PREFLIGHT_ERROR"
        elif "go2_official_head_lower" in out_all or "go2_official_head_upper" in out_all:
            err_code = "HEAD_COLLISION_TOO_CLOSE"
        tail = [ln.strip() for ln in out_all.splitlines() if ln.strip()][-6:]
        print(
            f"[GRASP FAILED] {entry.id}({entry.label}) rc={rc} err={err_code}: "
            + " | ".join(tail),
            flush=True,
        )
        # 抓取失败后在趴卧态检查机械臂；若未收回贴背位，自动执行 RL 趴卧态 recover 收臂并二次复核
        chk_arm = subprocess.run(
            ["/usr/bin/python3", str(INTEGRATION_DIR / "piper_return_guard.py"), "--check-piper-carry", "--timeout", "5.0"],
            check=False,
            text=True,
            capture_output=True,
            timeout=12.0,
        )
        if chk_arm.returncode != 0:
            print("[GRASP RECOVER] 检测到机械臂未在贴背位，保持 Go2 趴卧并自动执行 run_go2.sh recover 收臂...", flush=True)
            rec_cmd = [
                "bash",
                str(PIPER_DIR / "run_go2.sh"),
                "recover",
                "--transport", "wireless",
                "--execute",
                "--confirm", "ATTENDED_GO2_PIPER",
            ]
            try:
                rec_proc = subprocess.run(rec_cmd, env=grasp_env, check=False, text=True, capture_output=True, timeout=150.0)
                rec_tail = [ln.strip() for ln in ((rec_proc.stdout or "") + "\n" + (rec_proc.stderr or "")).splitlines() if ln.strip()][-4:]
                print(f"[GRASP RECOVER RESULT] rc={rec_proc.returncode}: " + " | ".join(rec_tail), flush=True)
            except subprocess.TimeoutExpired:
                print("[GRASP RECOVER TIMEOUT] run_go2.sh recover 超过 150s！严禁 Go2 起立，请人工检查机械臂。", file=sys.stderr, flush=True)
                return PickOutcome(success=False, duration_s=elapsed, error_code="ARM_NOT_STOWED")
            chk_arm2 = subprocess.run(
                ["/usr/bin/python3", str(INTEGRATION_DIR / "piper_return_guard.py"), "--check-piper-carry", "--timeout", "5.0"],
                check=False,
                text=True,
                capture_output=True,
                timeout=12.0,
            )
            if chk_arm2.returncode != 0:
                print("[GRASP RECOVER BLOCKED] 自动 recover 后机械臂仍未确认处于贴背位，严禁 Go2 起立！", file=sys.stderr, flush=True)
                return PickOutcome(success=False, duration_s=elapsed, error_code="ARM_NOT_STOWED")
        return PickOutcome(success=False, duration_s=elapsed, error_code=err_code)

    def _is_rl_standing_healthy(self) -> tuple[bool, str]:
        """重试返篮或倒车前强核验 RL 底盘仍处于站立 RL_ACTIVE(2) 且温度健康，严禁趴地强行倒车/导航。"""
        if self.motion_backend != "rl":
            return True, "sport"
        state_path = Path(os.environ.get("GO2_RL_BRIDGE_STATE_FILE", "/tmp/go2_rl_bridge_state.json"))
        if not state_path.is_file():
            return False, "rl bridge state missing"
        try:
            st = json.loads(state_path.read_text(encoding="utf-8"))
        except Exception as exc:
            return False, f"rl bridge state unreadable: {exc}"
        age = time.time() - float(st.get("wall_ts", 0.0))
        if not st.get("tel_fresh") or not (0.0 <= age <= 1.5):
            return False, f"rl telemetry stale (age={age:.2f}s)"
        fsm = int(st.get("fsm", -1))
        if fsm != 2:
            return False, f"fsm={st.get('fsm_name')}({fsm}) != RL_ACTIVE(2)"
        max_temp = float(st.get("max_temp", -1.0))
        if max_temp >= 65.0:
            return False, f"max_temp={max_temp:.1f}C >= 65.0C"
        return True, "ok"

    def return_and_drop(self, memory: SpatialTrashMemory) -> bool:
        if not self.execute:
            print("[DRY-RUN] return_and_drop()", flush=True)
            return True
        self._stop_nav2()
        self._release_avoidance_off()
        env = dict(os.environ)
        env["GO2_FAST_HANDOFF"] = "1"
        env["UNITREE_NET_IFACE"] = self._net_iface
        env["ROS_DOMAIN_ID"] = self._ros_domain_id
        if self._cyclone_xml.is_file():
            env["CYCLONEDDS_URI"] = f"file://{self._cyclone_xml}"
        if self.motion_backend == "rl":
            env["GO2_MOTION_BACKEND"] = "rl"
        cmd = [
            "bash",
            str(INTEGRATION_DIR / "run_commissioning_return_only.sh"),
            "--execute",
            "--confirm", "GO2_STANDING_PAYLOAD_HELD",
            "--use-existing-localization",
        ]
        for r_try in range(1, 4):
            try:
                proc = subprocess.run(cmd, env=env, check=False, timeout=240.0)
                rc = proc.returncode
            except subprocess.TimeoutExpired:
                print(f"[RETURN TIMEOUT] return_and_drop 第 {r_try}/3 次超过 240s，停止重试。", file=sys.stderr, flush=True)
                return False
            if rc == 0:
                return True
            if rc in (12, 13):
                # 12=已趴下投篮阶段失败，13=趴下失败：严禁在趴卧/未知姿态下重试行驶！
                print(f"[RETURN ABORT] 返篮末端趴卧/投篮阶段失败 (code={rc})，严禁盲目重试。", file=sys.stderr, flush=True)
                return False
            if r_try >= 3:
                return False
            # 重试前双门禁：1) 机械臂仍稳稳贴背携物；2) RL 底盘仍处于站立健康态
            chk = subprocess.run(
                ["/usr/bin/python3", str(INTEGRATION_DIR / "piper_return_guard.py"), "--check-piper-carry", "--require-payload"],
                check=False,
                timeout=15.0,
            )
            if chk.returncode != 0:
                return False
            stand_ok, stand_reason = self._is_rl_standing_healthy()
            if not stand_ok:
                print(f"[RETURN ABORT] 底盘非站立健康态 ({stand_reason})，禁止重试返篮/倒车！", file=sys.stderr, flush=True)
                return False
            if rc == 3:
                print("[RETURN ABORT] 返篮预检被拦(code=3，高温/定位异常/端口冲突)，停止盲目重试并安全收工。", file=sys.stderr, flush=True)
                return False
            elif rc in (5, 7):
                print(f"[RETURN RETRY {r_try}/3] 视觉停靠偶发未收敛(code={rc})，重新接管...", flush=True)
            else:
                return False
        return False


def parse_args() -> argparse.Namespace:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--target-count", type=int, default=0, help="目标捡取定额（0=清场模式；>0=定额模式）")
    ap.add_argument("--prompts-config", type=Path, default=REPO_ROOT / "vision" / "config" / "open_trash_prompts.yaml")
    ap.add_argument("--mission-yaml", type=Path, default=DEFAULT_MISSION_YAML)
    ap.add_argument("--map-yaml", type=Path, default=DEFAULT_MAP_YAML)
    default_setup = Path(
        os.environ.get("GO2_SETUP")
        or os.environ.get("GO2_NAV_SETUP")
        or str(Path.home() / "EAI" / "go2" / "go2_ros2_nav" / "setup_go2_nav.sh")
    )
    default_dev_ip = os.environ.get("GO2_DEV_IP", "192.168.123.111").strip() or "192.168.123.111"
    default_yoloe_port = os.environ.get("GO2_YOLOE_PORT", "18875").strip() or "18875"
    ap.add_argument("--go2-setup", type=Path, default=default_setup)
    ap.add_argument("--detector-state-file", type=Path, default=Path("/tmp/open_trash_front_state.json"))
    ap.add_argument("--dev-yoloe-wrist-url", default=f"http://{default_dev_ip}:{default_yoloe_port}/infer_wrist")
    ap.add_argument("--run-dir", type=Path, default=None)
    ap.add_argument("--resume-from", type=Path, default=None, help="从已有 run_dir 断点续跑")
    ap.add_argument(
        "--motion-backend",
        choices=("sport", "rl"),
        default=(os.environ.get("GO2_MOTION_BACKEND", "sport").strip().lower() or "sport"),
        help="底盘运控后端：sport（原厂 SportMode）或 rl（v19 RL 桥接）",
    )
    ap.add_argument("--dry-run", action="store_true", help="仅演练状态机与规划，不下发实机运动指令")
    ap.add_argument("--execute", action="store_true", help="允许下发实机运动指令（须配合 --confirm OPEN_TRASH_MISSION）")
    ap.add_argument("--confirm", default="")
    return ap.parse_args()


def main() -> int:
    args = parse_args()
    live_exec = bool(args.execute and not args.dry_run)
    if live_exec and args.confirm != "OPEN_TRASH_MISSION":
        print("拒绝实机执行：必须显式提供 --execute --confirm OPEN_TRASH_MISSION", file=sys.stderr, flush=True)
        return 2

    run_dir = args.resume_from or args.run_dir or (
        REPO_ROOT / "integration" / "logs" / f"open_trash_{datetime.now().strftime('%Y%m%d_%H%M%S')}"
    )
    basket_xy, ignore_r, poly = load_site_geometry(args.mission_yaml)
    mem = SpatialTrashMemory(
        persist_path=run_dir / "trash_memory.json",
        basket_center_xy=basket_xy,
        ignore_basket_radius_m=ignore_r,
        boundary_polygon=poly,
    )
    if args.resume_from is not None:
        mem.load()

    occ_map = OccupancyMapClearance(args.map_yaml)
    import yaml

    prompts_doc = yaml.safe_load(args.prompts_config.read_text(encoding="utf-8")) or {}
    prompts_list = [str(x).strip() for x in (prompts_doc.get("positive_prompts") or []) if str(x).strip()]

    adapter = LiveGo2RobotAdapter(
        run_dir=run_dir,
        detector_state_file=args.detector_state_file,
        go2_setup=args.go2_setup,
        mission_yaml=args.mission_yaml,
        dev_yoloe_wrist_url=args.dev_yoloe_wrist_url,
        prompts_list=prompts_list,
        memory=mem,
        motion_backend=args.motion_backend,
        execute=live_exec,
    )
    direct_patrol = os.environ.get("GO2_OPEN_TRASH_ENABLE_MEMORY_COLLECTOR", "0") != "1"
    ctrl = OpenTrashMissionController(
        run_dir=run_dir,
        memory=mem,
        occ_map=occ_map,
        adapter=adapter,
        target_count=args.target_count,
        resume=(args.resume_from is not None),
        direct_patrol_only=direct_patrol,
    )
    try:
        adapter.preflight(check_localization=live_exec)
        ledger = ctrl.run()
    except PreflightBlockedError as exc:
        ctrl.ledger["status"] = "stopped"
        ctrl.ledger["phase"] = "STOPPED"
        ctrl.ledger["phase_label"] = "预检阻断"
        ctrl.ledger["phase_note"] = str(exc)[:200]
        ctrl.ledger["stop_reason"] = "PREFLIGHT_BLOCKED"
        ctrl.ledger["abort_detail"] = str(exc)[:400]
        try:
            ctrl._save_ledger()
        except Exception:
            pass
        print(f"[开放世界任务预检阻断] {exc}", file=sys.stderr, flush=True)
        return 2
    except BaseException as exc:
        if live_exec and adapter.motion_backend == "rl":
            try:
                adapter._run_ros_bash(
                    f'/usr/bin/python3 "{INTEGRATION_DIR / "rl_locomotion_bridge.py"}" --cli stop',
                    timeout=6.0,
                    check=False,
                )
            except Exception:
                pass
        if not ctrl.ledger.get("stop_reason"):
            ctrl.ledger["stop_reason"] = f"ABORTED_{type(exc).__name__}"
            ctrl.ledger["abort_detail"] = str(exc)[:400]
            try:
                ctrl._save_ledger()
            except Exception:
                pass
        raise
    finally:
        adapter.close()
    print(f"[OPEN-TRASH-MISSION DONE] stop_reason={ledger['stop_reason']} collected={ledger['collected_count']}", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
