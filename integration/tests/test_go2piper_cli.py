"""离线验证单终端总控 CLI (go2piper.sh) 及全链路 RL 隔离域/监看台透传一致性。"""

from __future__ import annotations

import json
import os
from pathlib import Path
import subprocess
import time


REPO_ROOT = Path(__file__).resolve().parents[2]
CLI_SCRIPT = REPO_ROOT / "go2piper.sh"


def test_go2piper_cli_syntax_and_help():
    assert CLI_SCRIPT.is_file()
    assert os.access(CLI_SCRIPT, os.X_OK), "go2piper.sh 必须具备可执行权限"
    subprocess.run(["bash", "-n", str(CLI_SCRIPT)], check=True)

    res = subprocess.run(
        [str(CLI_SCRIPT), "help"],
        capture_output=True,
        text=True,
        check=True,
    )
    out = res.stdout
    for sub in ("prepare", "recover", "up", "stand", "run", "park", "down", "status", "logs", "rviz", "grasp", "stock"):
        assert f"./go2piper.sh {sub}" in out


def test_go2piper_cli_blocks_run_and_park_when_rl_fsm_not_ready(tmp_path):
    """验证未进 RL_ACTIVE 时禁止 run，以及未进 PASSIVE 时禁止 park（纯离线，不动任何硬件）。"""
    state_file = tmp_path / "bridge_state.json"

    # 1) PASSIVE 状态下调用 run 1 必须给出明确中文提示并拒绝启动
    state_file.write_text(
        json.dumps({"tel_fresh": True, "wall_ts": time.time(), "fsm_name": "PASSIVE"}),
        encoding="utf-8",
    )
    env = {**os.environ, "GO2_RL_BRIDGE_STATE_FILE": str(state_file)}
    res_run = subprocess.run(
        [str(CLI_SCRIPT), "run", "1"],
        env=env,
        capture_output=True,
        text=True,
    )
    assert res_run.returncode == 2
    assert "PASSIVE" in res_run.stderr and "./go2piper.sh stand" in res_run.stderr

    # 2) RL_ACTIVE 站立状态下调用 park 必须阻断并提示先 lie
    state_file.write_text(
        json.dumps({"tel_fresh": True, "wall_ts": time.time(), "fsm_name": "RL_ACTIVE"}),
        encoding="utf-8",
    )
    res_park = subprocess.run(
        [str(CLI_SCRIPT), "park"],
        env=env,
        capture_output=True,
        text=True,
    )
    assert res_park.returncode == 2
    assert "RL_ACTIVE" in res_park.stderr and "./go2piper.sh lie" in res_park.stderr


def test_rl_dashboard_isolation_propagated_across_all_mission_scripts():
    """验证 3 处现役脚本在 RL 模式下均显式传递 --rl，不再误把监看台拉回 Domain 0。"""
    sh_mission = (REPO_ROOT / "integration" / "open_trash" / "run_open_trash_mission.sh").read_text(encoding="utf-8")
    assert 'DASH_NET_FLAG="--rl"' in sh_mission
    assert 'cyclonedds_local_lo.xml' in sh_mission
    subprocess.run(["bash", "-n", str(REPO_ROOT / "integration" / "open_trash" / "run_open_trash_mission.sh")], check=True)

    py_mission = (REPO_ROOT / "integration" / "open_trash" / "open_trash_mission.py").read_text(encoding="utf-8")
    assert 'dash_net_flag = "--rl" if self.motion_backend == "rl" else "--wireless"' in py_mission

    sh_return = (REPO_ROOT / "integration" / "run_commissioning_return_only.sh").read_text(encoding="utf-8")
    assert '[[ "$RL_MODE" != true ]] || DASH_NET_FLAG="--rl"' in sh_return
    subprocess.run(["bash", "-n", str(REPO_ROOT / "integration" / "run_commissioning_return_only.sh")], check=True)


def test_operator_manual_synced_with_m0_m4_and_cli():
    manual = (REPO_ROOT / "docs" / "GO2_PIPER_FULL_PATROL_OPERATOR_MANUAL_CN.md").read_text(encoding="utf-8")
    for token in (
        "./go2piper.sh prepare",
        "./go2piper.sh recover",
        "./go2piper.sh up",
        "./go2piper.sh stand",
        "./go2piper.sh run 1",
        "./go2piper.sh park",
        "./go2piper.sh down",
        "ARM_NOT_STOWED_SAFE_STOP",
        "direct-return-basket",
        "--rl",
    ):
        assert token in manual, f"操作手册缺少关键最新说明: {token}"


def test_preflight_localization_failure_emits_clear_chinese_without_traceback(tmp_path, monkeypatch):
    """验证定位门禁未通过时原样输出中文指引并抛出 PreflightBlockedError，绝不静默吞掉诊断信息。"""
    from integration.open_trash import open_trash_mission as otm

    state_file = tmp_path / "rl_state.json"
    state_file.write_text(
        json.dumps(
            {
                "tel_fresh": True,
                "wall_ts": time.time(),
                "fsm": 2,
                "fsm_name": "RL_ACTIVE",
                "max_temp": 30.0,
                "soc": 90.0,
                "power_v": 30.2,
                "tilt_deg": 2.0,
            }
        ),
        encoding="utf-8",
    )
    monkeypatch.setenv("GO2_RL_BRIDGE_STATE_FILE", str(state_file))
    adapter = otm.LiveGo2RobotAdapter(
        run_dir=tmp_path,
        detector_state_file=tmp_path / "det.json",
        go2_setup=Path("/bin/true"),
        mission_yaml=REPO_ROOT / "integration" / "config" / "real_mission.local.yaml",
        dev_yoloe_wrist_url="http://127.0.0.1:18875/infer_wrist",
        prompts_list=["yellow cube"],
        motion_backend="rl",
        execute=True,
    )
    monkeypatch.setattr(
        adapter,
        "_run_ros_bash",
        lambda *a, **kw: subprocess.CompletedProcess(
            args=["bash"],
            returncode=2,
            stdout="[定位门禁阻断] 本次定位会话尚未确认初始位姿 (initial_pose_seen=False) —— 请在 RViz 点击 2D Pose Estimate\n",
            stderr="",
        ),
    )
    try:
        adapter.preflight(check_localization=True)
    except otm.PreflightBlockedError as exc:
        assert "2D Pose Estimate" in str(exc)
    else:
        raise AssertionError("定位未就绪时必须抛出 PreflightBlockedError")
