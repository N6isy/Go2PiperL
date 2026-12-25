"""Gate 3 单元测试（总编排器）：原子计件、满额跳过 back-off、不可抓跳过、清场早停、断点续跑。"""
from __future__ import annotations

import json
from pathlib import Path
import sys
import tempfile
import unittest

REPO_ROOT = Path(__file__).resolve().parents[3]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from integration.open_trash.open_trash_mission import (  # noqa: E402
    OpenTrashMissionController,
    PickOutcome,
)
from integration.open_trash.spatial_trash_memory import (  # noqa: E402
    DEFAULT_MAP_YAML,
    OccupancyMapClearance,
    PreObservationPose,
    SpatialTrashMemory,
    TrashMemoryEntry,
    load_site_geometry,
)


class _StubMap:
    def clearance_at(self, _wx: float, _wy: float) -> float:
        return 1.0


class _MockRobotAdapter:
    def __init__(
        self,
        *,
        pick_outcomes: list[PickOutcome] | None = None,
        drop_outcomes: list[bool] | None = None,
    ) -> None:
        self.pick_outcomes = list(pick_outcomes or [])
        self.drop_outcomes = list(drop_outcomes or [])
        self.events: list[str] = []
        self.backoff_count = 0
        self.lock_seen_active = False

    def get_robot_pose_xyyaw(self) -> tuple[float, float, float]:
        return (1.60, 0.90, 0.0)

    def stand_up(self) -> None:
        self.events.append("stand_up")

    def lie_down(self) -> None:
        self.events.append("lie_down")

    def back_off_from_basket(self, distance_m: float) -> None:
        self.backoff_count += 1
        self.events.append(f"back_off:{distance_m:.2f}")

    def navigate_to_pre_observation(
        self,
        entry: TrashMemoryEntry,
        pose: PreObservationPose,
    ) -> tuple[bool, tuple[float, float, float] | None]:
        self.events.append(f"nav:{entry.id}")
        return True, None

    def verify_target_stationary(
        self,
        entry: TrashMemoryEntry,
        *,
        allow_small_fan_scan: bool,
    ) -> tuple[bool, tuple[float, float, float] | None]:
        self.events.append(f"verify:{entry.id}")
        return True, (1.0, 0.0, 0.05)

    def run_patrol_sweep(self, memory: SpatialTrashMemory) -> bool:
        self.events.append("patrol_sweep")
        return False

    def approach_locked_target(
        self,
        entry: TrashMemoryEntry,
        anchor_body_xyz: tuple[float, float, float],
        lock_file: Path,
    ) -> bool:
        doc = json.loads(lock_file.read_text(encoding="utf-8"))
        if doc.get("active") and doc.get("expose_as_class") == "open_target":
            self.lock_seen_active = True
        self.events.append(f"approach:{entry.id}")
        return True

    def execute_grasp(self, entry: TrashMemoryEntry) -> PickOutcome:
        self.events.append(f"grasp:{entry.id}")
        if self.pick_outcomes:
            return self.pick_outcomes.pop(0)
        return PickOutcome(success=True, grasp_mode_used="solid_antipodal", duration_s=40.5)

    def return_and_drop(self, memory: SpatialTrashMemory) -> bool:
        # 校验调用投放时，当前在途条目必须处于 PICKED_IN_TRANSIT 而非提前 COLLECTED
        in_transit = [e for e in memory.entries if e.status == "PICKED_IN_TRANSIT"]
        assert len(in_transit) == 1, f"返篮投放期间应有且仅有 1 个 PICKED_IN_TRANSIT，实际: {in_transit}"
        self.events.append(f"drop:{in_transit[0].id}")
        if self.drop_outcomes:
            return self.drop_outcomes.pop(0)
        return True


class TestOpenTrashMission(unittest.TestCase):
    def _make_memory(self, run_dir: Path, entries: list[TrashMemoryEntry]) -> SpatialTrashMemory:
        basket_xy, ignore_r, poly = load_site_geometry()
        mem = SpatialTrashMemory(
            persist_path=run_dir / "trash_memory.json",
            basket_center_xy=basket_xy,
            ignore_basket_radius_m=ignore_r,
            boundary_polygon=poly,
        )
        mem.entries = list(entries)
        mem._next_seq = len(entries) + 1
        mem.save()
        return mem

    def test_quota_mode_atomic_counting_and_skip_backoff_on_final_item(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            run_dir = Path(td)
            mem = self._make_memory(
                run_dir,
                [
                    TrashMemoryEntry(id="T01", label="plastic bottle", map_x=1.20, map_y=1.10, status="CONFIRMED", static_obs_count=3),
                    TrashMemoryEntry(id="T02", label="paper cup", map_x=2.60, map_y=1.10, status="CONFIRMED", static_obs_count=3),
                    TrashMemoryEntry(id="T03", label="beverage can", map_x=3.10, map_y=1.10, status="CONFIRMED", static_obs_count=3),
                ],
            )
            occ = OccupancyMapClearance(DEFAULT_MAP_YAML) if DEFAULT_MAP_YAML.is_file() else _StubMap()
            adapter = _MockRobotAdapter()
            ctrl = OpenTrashMissionController(
                run_dir=run_dir,
                memory=mem,
                occ_map=occ,  # type: ignore[arg-type]
                adapter=adapter,
                target_count=2,
            )
            ledger = ctrl.run()
            self.assertEqual(ledger["stop_reason"], "TARGET_COUNT_REACHED")
            self.assertEqual(ledger["collected_count"], 2)
            self.assertEqual(ledger["remaining_quota"], 0)
            self.assertTrue(adapter.lock_seen_active)
            # 第 1 件投完后退离 1 次；第 2 件满额直接篮前收工，跳过第 2 次 back-off！
            self.assertEqual(adapter.backoff_count, 1)
            self.assertEqual(adapter.events[-1], "drop:T02")
            # 锁文件结束后必须释放
            self.assertFalse(json.loads((run_dir / "approach_lock.json").read_text(encoding="utf-8"))["active"])

    def test_drop_failure_rolls_back_in_transit_without_counting_and_too_wide_skips(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            run_dir = Path(td)
            mem = self._make_memory(
                run_dir,
                [
                    TrashMemoryEntry(id="T01", label="large box", map_x=1.20, map_y=1.10, status="CONFIRMED", static_obs_count=3),
                    TrashMemoryEntry(id="T02", label="plastic bottle", map_x=2.40, map_y=1.10, status="CONFIRMED", static_obs_count=3),
                    TrashMemoryEntry(id="T03", label="paper cup", map_x=3.00, map_y=1.10, status="HINT", hint_obs_count=2),
                ],
            )
            adapter = _MockRobotAdapter(
                pick_outcomes=[
                    PickOutcome(success=False, error_code="OBJECT_TOO_WIDE"),
                    PickOutcome(success=True, grasp_mode_used="solid_antipodal", duration_s=39.0),
                    PickOutcome(success=True, grasp_mode_used="rim_wall", duration_s=41.0),
                ],
                drop_outcomes=[False, True],  # T02 投放失败不计件，T03 成功计件
            )
            ctrl = OpenTrashMissionController(
                run_dir=run_dir,
                memory=mem,
                occ_map=_StubMap(),  # type: ignore[arg-type]
                adapter=adapter,
                target_count=0,  # 清场模式
            )
            ledger = ctrl.run()
            self.assertEqual(ledger["stop_reason"], "RETURN_OR_DROP_FAILED")
            self.assertEqual(ledger["collected_count"], 0)
            self.assertEqual(mem.get_entry("T01").status, "SKIP_TEMP")
            self.assertEqual(mem.get_entry("T02").status, "GONE")
            self.assertEqual(mem.get_entry("T03").status, "HINT")

    def test_resume_from_existing_run_dir(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            run_dir = Path(td)
            # 构造上次已捡 1/2 且有 1 个异常中断残留 PICKED_IN_TRANSIT 的现场
            mem = self._make_memory(
                run_dir,
                [
                    TrashMemoryEntry(id="T01", label="plastic bottle", map_x=1.20, map_y=1.10, status="COLLECTED", static_obs_count=3),
                    TrashMemoryEntry(id="T02", label="snack bag", map_x=2.00, map_y=1.10, status="PICKED_IN_TRANSIT", static_obs_count=3),
                    TrashMemoryEntry(id="T03", label="paper cup", map_x=2.70, map_y=1.10, status="CONFIRMED", static_obs_count=3),
                ],
            )
            (run_dir / "mission_ledger.json").write_text(
                json.dumps(
                    {
                        "run_id": "resume_test",
                        "mode": "quota",
                        "target_count": 2,
                        "collected_count": 1,
                        "remaining_quota": 1,
                        "total_attempts": 2,
                        "stop_reason": None,
                        "collected_items": [{"index": 1, "memory_id": "T01", "label": "plastic bottle"}],
                    }
                ),
                encoding="utf-8",
            )
            adapter = _MockRobotAdapter()
            ctrl = OpenTrashMissionController(
                run_dir=run_dir,
                memory=mem,
                occ_map=_StubMap(),  # type: ignore[arg-type]
                adapter=adapter,
                target_count=2,
                resume=True,
            )
            # 续跑初始化时，残留 PICKED_IN_TRANSIT 必须已被安全复位为 GONE
            self.assertEqual(mem.get_entry("T02").status, "GONE")
            ledger = ctrl.run()
            self.assertEqual(ledger["stop_reason"], "TARGET_COUNT_REACHED")
            self.assertEqual(ledger["collected_count"], 2)
            self.assertEqual(mem.get_entry("T03").status, "COLLECTED")

    def test_tf_memory_collector_ingest_snapshot(self) -> None:
        """后台采集快照函数应过滤重复 seq、过期帧，并将行进帧以 HINT 融入记忆。"""
        from integration.open_trash.spatial_trash_memory import RobotMotionState
        from integration.open_trash.tf_memory_collector import ingest_state_snapshot

        with tempfile.TemporaryDirectory() as td:
            mem = self._make_memory(Path(td), [])
            st_fresh = {
                "seq": 5,
                "camera_ok": True,
                "wall_s": 100.0,
                "capture_ts_wall": 99.95,
                "open_detections": [{"label": "plastic bottle", "body_xyz": [1.0, 0.0, 0.06]}],
            }
            dyn = RobotMotionState(mode=1, vx=0.22, vy=0.0, wz=0.05)
            tf_ok = lambda ts: (0.6, 1.0, 0.0, ts + 0.01)

            # 过期帧应忽略
            seq_old, stats_old = ingest_state_snapshot(mem, st_fresh, dyn, tf_ok, last_seq=0, now_wall_s=105.0)
            self.assertEqual(seq_old, 5)
            self.assertIsNone(stats_old)
            self.assertEqual(len(mem.entries), 0)

            # 新鲜行进帧应写入 HINT
            seq_new, stats_new = ingest_state_snapshot(mem, st_fresh, dyn, tf_ok, last_seq=4, now_wall_s=100.2)
            self.assertEqual(seq_new, 5)
            self.assertIsNotNone(stats_new)
            self.assertEqual(stats_new["accepted_hint"], 1)
            self.assertEqual(mem.entries[0].status, "HINT")

            # 重复 seq 应忽略
            seq_dup, stats_dup = ingest_state_snapshot(mem, st_fresh, dyn, tf_ok, last_seq=5, now_wall_s=100.3)
            self.assertEqual(seq_dup, 5)
            self.assertIsNone(stats_dup)

    def test_rl_early_stop_calls_adapter_lie_down_and_logs_failure(self) -> None:
        """RL 后端在 AREA_CLEAN_EARLY_STOP 时必须调用 adapter.lie_down()，且失败时显式记录账本不静默吞掉。"""
        with tempfile.TemporaryDirectory() as td:
            run_dir = Path(td)
            mem = self._make_memory(run_dir, [])
            adapter = _MockRobotAdapter()
            adapter.motion_backend = "rl"  # type: ignore[attr-defined]
            ctrl = OpenTrashMissionController(
                run_dir=run_dir,
                memory=mem,
                occ_map=_StubMap(),  # type: ignore[arg-type]
                adapter=adapter,
                target_count=1,
            )
            ledger = ctrl.run()
            self.assertEqual(ledger["stop_reason"], "AREA_CLEAN_EARLY_STOP")
            self.assertIn("lie_down", adapter.events)
            self.assertEqual(ledger.get("finish_posture"), "LIE_DOWN_OK")

        # 模拟 lie_down() 抛异常：必须落盘 LIE_DOWN_FAILED 与具体错误信息
        with tempfile.TemporaryDirectory() as td2:
            run_dir2 = Path(td2)
            mem2 = self._make_memory(run_dir2, [])
            adapter2 = _MockRobotAdapter()
            adapter2.motion_backend = "rl"  # type: ignore[attr-defined]

            def _boom() -> None:
                raise RuntimeError("bridge service timeout")

            adapter2.lie_down = _boom  # type: ignore[method-assign]
            ctrl2 = OpenTrashMissionController(
                run_dir=run_dir2,
                memory=mem2,
                occ_map=_StubMap(),  # type: ignore[arg-type]
                adapter=adapter2,
                target_count=1,
            )
            ledger2 = ctrl2.run()
            self.assertEqual(ledger2["stop_reason"], "AREA_CLEAN_EARLY_STOP")
            self.assertEqual(ledger2.get("finish_posture"), "LIE_DOWN_FAILED")
            self.assertIn("bridge service timeout", ledger2.get("finish_posture_error", ""))

    def test_rl_preflight_blocks_when_bridge_stale_or_estop(self) -> None:
        """实机 RL 模式下 preflight() 必须在桥接遥测缺失/过期或 ESTOP 时 Fail-Closed 拦截。"""
        import os
        import time
        from integration.open_trash.open_trash_mission import LiveGo2RobotAdapter

        with tempfile.TemporaryDirectory() as td:
            run_dir = Path(td)
            fake_state = run_dir / "rl_state.json"
            old_env = os.environ.get("GO2_RL_BRIDGE_STATE_FILE")
            os.environ["GO2_RL_BRIDGE_STATE_FILE"] = str(fake_state)
            try:
                adapter = LiveGo2RobotAdapter(
                    run_dir=run_dir,
                    detector_state_file=run_dir / "det.json",
                    go2_setup=Path("/tmp/unused.sh"),
                    mission_yaml=REPO_ROOT / "integration" / "config" / "real_mission.local.yaml",
                    dev_yoloe_wrist_url="http://127.0.0.1:18875/infer_wrist",
                    prompts_list=["plastic bottle"],
                    motion_backend="rl",
                    execute=True,
                )
                # 1) 状态文件缺失 -> 拦截
                with self.assertRaises(RuntimeError):
                    adapter.preflight(check_localization=False)

                # 2) ESTOP (fsm=4) -> 拦截
                fake_state.write_text(
                    json.dumps({"wall_ts": time.time(), "tel_fresh": True, "fsm": 4, "fsm_name": "ESTOP"}),
                    encoding="utf-8",
                )
                with self.assertRaises(RuntimeError):
                    adapter.preflight(check_localization=False)
            finally:
                if old_env is None:
                    os.environ.pop("GO2_RL_BRIDGE_STATE_FILE", None)
                else:
                    os.environ["GO2_RL_BRIDGE_STATE_FILE"] = old_env

    def test_multi_target_patrol_retry_preemption_and_lock_contract(self) -> None:
        """定额 3 目标：覆盖 RETRY_PATROL 防误早停、沿途新目标抢占、单次导航失败延后重试、以及锁字段 fallback_label。"""
        with tempfile.TemporaryDirectory() as td:
            run_dir = Path(td)
            mem = self._make_memory(run_dir, [])
            adapter = _MockRobotAdapter()
            observed_locks: list[dict] = []

            orig_approach = adapter.approach_locked_target

            def _spy_approach(entry: TrashMemoryEntry, anchor_xyz, lock_file: Path) -> bool:
                observed_locks.append(json.loads(lock_file.read_text(encoding="utf-8")))
                return orig_approach(entry, anchor_xyz, lock_file)

            adapter.approach_locked_target = _spy_approach  # type: ignore[method-assign]

            patrol_calls = {"n": 0}

            def _staged_patrol(memory: SpatialTrashMemory):
                patrol_calls["n"] += 1
                if patrol_calls["n"] == 1:
                    # 模拟首趟 Nav2 瞬时 TF 抖动中止 -> 必须触发 RETRY_PATROL 而不是早停！
                    return "RETRY_PATROL"
                if patrol_calls["n"] == 2:
                    # 第 2 趟巡检直接命中 T01，同时沿途把 T02(远) 和 T03 入队
                    t1 = TrashMemoryEntry(id=memory._new_id(), label="crumpled paper ball", map_x=0.80, map_y=0.60, status="CONFIRMED", static_obs_count=3)
                    t2 = TrashMemoryEntry(id=memory._new_id(), label="yellow cube", map_x=2.90, map_y=0.85, status="CONFIRMED", static_obs_count=3)
                    memory.entries.extend([t1, t2])
                    memory.save()
                    return t1, (0.68, -0.05, 0.04)
                return False

            adapter.run_patrol_sweep = _staged_patrol  # type: ignore[method-assign]

            nav_calls = {"t2": 0}

            def _staged_nav(entry: TrashMemoryEntry, pose: PreObservationPose):
                adapter.events.append(f"nav:{entry.id}")
                if entry.id == "T02":
                    nav_calls["t2"] += 1
                    if nav_calls["t2"] == 1:
                        # 前往远端 T02 途中撞见更近的新目标 T03 -> 立即抢占接管 T03，T02 保留在队列中！
                        t3 = TrashMemoryEntry(id=mem._new_id(), label="banana", map_x=1.65, map_y=0.92, status="CONFIRMED", static_obs_count=3)
                        mem.entries.append(t3)
                        mem.save()
                        return True, (t3, (0.72, 0.06, 0.04))
                    if nav_calls["t2"] == 2:
                        # 模拟第 1 次去 T02 偶发导航失败 -> 不得一次就判死刑 UNREACHABLE
                        return False, None
                    return True, (0.75, 0.12, 0.05)
                return True, (0.70, 0.0, 0.05)

            adapter.navigate_to_pre_observation = _staged_nav  # type: ignore[method-assign]

            ctrl = OpenTrashMissionController(
                run_dir=run_dir,
                memory=mem,
                occ_map=OccupancyMapClearance(DEFAULT_MAP_YAML) if DEFAULT_MAP_YAML.is_file() else _StubMap(),  # type: ignore[arg-type]
                adapter=adapter,
                target_count=3,
            )
            ledger = ctrl.run()
            self.assertEqual(ledger["stop_reason"], "TARGET_COUNT_REACHED")
            self.assertEqual(ledger["collected_count"], 3)
            self.assertEqual([x["label"] for x in ledger["collected_items"]], ["crumpled paper ball", "banana", "yellow cube"])
            for lk in observed_locks:
                self.assertEqual(lk.get("expose_as_class"), "open_target")
                self.assertEqual(lk.get("fallback_label"), lk.get("target_label"))
                self.assertGreaterEqual(float(lk.get("lock_radius_m", 0.0)), 0.35)

    def test_extract_object_measurements_fallback_and_return_script_cyclone_env(self) -> None:
        """核验 rl_chassis_actions 的 fallback_classes 回退，以及 run_commissioning_return_only.sh 子壳 CYCLONEDDS_URI 透传。"""
        import subprocess
        from integration.rl_chassis_actions import extract_object_measurements

        st = {
            "camera_ok": True,
            "targets": [],  # 模拟锁瞬时未命中导致 targets 为空
            "open_detections": [
                {"label": "yellow cube", "confidence": 0.61, "body_xyz": [0.92, 0.28, 0.04]},
                {"label": "paper cup", "confidence": 0.85, "body_xyz": [0.80, -0.10, 0.07]},
            ],
        }
        self.assertEqual(extract_object_measurements(st, {"open_target"}), [])
        fb_meas = extract_object_measurements(st, {"open_target"}, fallback_classes={"yellow cube"})
        self.assertEqual(len(fb_meas), 1)
        self.assertEqual(fb_meas[0].class_name, "yellow cube")
        self.assertAlmostEqual(fb_meas[0].body_x_m, 0.92)

        # 验证 run_commissioning_return_only.sh 全部子壳在 source "$GO2_SETUP" 后均含 CYCLONEDDS_URI 重导出，并在真 bash 中验证覆盖效果
        script_path = REPO_ROOT / "integration" / "run_commissioning_return_only.sh"
        txt = script_path.read_text(encoding="utf-8")
        lines = txt.splitlines()
        for idx, line in enumerate(lines):
            if "source " in line and "GO2_SETUP" in line:
                window = "\n".join(lines[idx : min(len(lines), idx + 5)])
                self.assertIn(
                    'export CYCLONEDDS_URI="$ROS_CYCLONE_URI"',
                    window,
                    f"第 {idx+1} 行 source GO2_SETUP 后缺少 CYCLONEDDS_URI 透传恢复！",
                )

        go2_setup = Path("/home/liuzeqi/EAI/go2/go2_ros2_nav/setup_go2_nav.sh")
        if go2_setup.is_file():
            local_xml = REPO_ROOT / "integration" / "config" / "cyclonedds_local_lo.xml"
            probe = subprocess.run(
                [
                    "/bin/bash",
                    "--noprofile",
                    "--norc",
                    "-c",
                    f'export ROS_NET_IFACE=lo ROS_DOMAIN_VAL=10 ROS_CYCLONE_URI="file://{local_xml}"; '
                    f'export UNITREE_NET_IFACE="$ROS_NET_IFACE" ROS_DOMAIN_ID="$ROS_DOMAIN_VAL"; '
                    f'set +u; source "{go2_setup}" >/dev/null; set -u; '
                    'export UNITREE_NET_IFACE="${ROS_NET_IFACE:-wlp4s0}" ROS_DOMAIN_ID="${ROS_DOMAIN_VAL:-0}"; '
                    '[[ -z "${ROS_CYCLONE_URI:-}" ]] || export CYCLONEDDS_URI="$ROS_CYCLONE_URI"; '
                    'printf "%s|%s|%s" "$UNITREE_NET_IFACE" "$ROS_DOMAIN_ID" "$CYCLONEDDS_URI"',
                ],
                check=True,
                text=True,
                capture_output=True,
            )
            self.assertEqual(probe.stdout.strip(), f"lo|10|file://{local_xml}")

    def test_arm_not_stowed_blocks_stand_up_and_drop_failsafe_contract(self) -> None:
        """核验机械臂未贴背时严禁起立直接安全停机，以及投篮脚本原子收臂与返篮退出码隔离。"""
        with tempfile.TemporaryDirectory() as td:
            run_dir = Path(td)
            mem = self._make_memory(
                run_dir,
                [
                    TrashMemoryEntry(id="T01", label="bowl", map_x=1.50, map_y=1.10, status="CONFIRMED", static_obs_count=3),
                    TrashMemoryEntry(id="T02", label="paper cup", map_x=2.40, map_y=1.10, status="CONFIRMED", static_obs_count=3),
                ],
            )
            adapter = _MockRobotAdapter(
                pick_outcomes=[PickOutcome(success=False, error_code="ARM_NOT_STOWED")],
            )
            adapter.motion_backend = "rl"  # type: ignore[attr-defined]
            ctrl = OpenTrashMissionController(
                run_dir=run_dir,
                memory=mem,
                occ_map=_StubMap(),  # type: ignore[arg-type]
                adapter=adapter,
                target_count=2,
            )
            ledger = ctrl.run()
            self.assertEqual(ledger["stop_reason"], "ARM_NOT_STOWED_SAFE_STOP")
            self.assertEqual(ledger["collected_count"], 0)
            self.assertNotIn("stand_up", adapter.events)
            self.assertEqual(mem.get_entry("T01").status, "SKIP_TEMP")
            self.assertEqual(mem.get_entry("T02").status, "CONFIRMED")

        from integration.piper_basket_drop import BasketDropPlan, build_board_drop_script
        drop_src = build_board_drop_script(BasketDropPlan())
        self.assertIn("auto_retreat_ok", drop_src)
        self.assertIn("arm_moved and not arm_stowed", drop_src)

        sh_txt = (REPO_ROOT / "integration" / "run_commissioning_return_only.sh").read_text(encoding="utf-8")
        self.assertIn("exit 12", sh_txt)
        self.assertIn("exit 13", sh_txt)


if __name__ == "__main__":
    unittest.main()
