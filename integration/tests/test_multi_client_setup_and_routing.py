"""多同学通用化接入与板端全屋 Wi-Fi 策略路由离线回归测试：
1. board_multi_client_routing.py 最长前缀匹配验证：
   - 狗本体内网核心固定 IP (.161/.15/.20) 与有线救砖低段 (.10) 100% 走 eth0；
   - 全屋任意同学 Wi-Fi IP (.111/.125/.188/.240) 100% 走 wlan0；
   - 源地址策略路由 table 100 与 ARP 隔离命令、systemd 单元及一键回滚命令完整；
2. go2_runtime.load() 环境变量动态覆盖（不破坏默认单测）；
3. scripts/load_local_env.sh 的 .env.local 加载与显式环境变量最高优先级；
4. ./go2piper.sh setup --dry-run 与 ./go2piper.sh board-net-setup --plan 离线自检；
5. vision/open_vocab_yoloe_server.py 支持 GO2_YOLOE_WEIGHTS 覆盖。
"""

from __future__ import annotations

import json
import os
from pathlib import Path
import subprocess
import sys

REPO_ROOT = Path(__file__).resolve().parents[2]
for _p in (REPO_ROOT, REPO_ROOT / "integration", REPO_ROOT / "manipulation" / "piper_l"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from integration.hardware.wifi.board_multi_client_routing import (
    MultiClientRoutingSpec,
    build_apply_and_rollback_commands,
    build_systemd_unit,
    resolve_expected_outbound_interface,
)


def test_board_multi_client_routing_prefix_split_and_policy_table():
    spec = MultiClientRoutingSpec()
    # 狗本体内网核心节点与有线救砖低段必须 100% 走 eth0
    for ip in ("192.168.123.161", "192.168.123.15", "192.168.123.20", "192.168.123.10", "192.168.123.50"):
        assert resolve_expected_outbound_interface(ip, spec) == "eth0", f"{ip} 必须走 eth0"

    # 全屋 Wi-Fi 任意同学 DHCP 高段必须 100% 走 wlan0（自动避开 .161/32）
    for ip in ("192.168.123.65", "192.168.123.111", "192.168.123.125", "192.168.123.160", "192.168.123.162", "192.168.123.233"):
        assert resolve_expected_outbound_interface(ip, spec) == "wlan0", f"{ip} 必须走 wlan0"

    apply_cmds, rollback_cmds = build_apply_and_rollback_commands(spec)
    joined_apply = [" ".join(c) for c in apply_cmds]
    joined_rollback = [" ".join(c) for c in rollback_cmds]

    assert any("192.168.123.161/32 dev eth0" in s for s in joined_apply)
    assert any("192.168.123.64/26 dev wlan0" in s for s in joined_apply)
    assert any("192.168.123.128/25 dev wlan0" in s for s in joined_apply)
    assert any("ip rule add from 192.168.123.117/32 table 100 priority 100" == s for s in joined_apply)
    assert any("ip rule del from 192.168.123.117/32 table 100 priority 100" == s for s in joined_rollback)
    assert any("arp_ignore=1" in s for s in joined_apply)

    unit = build_systemd_unit()
    assert "ENABLE_BOARD_MULTI_CLIENT_WIFI" in unit
    assert "ExecStop=" in unit and "--rollback" in unit


def test_go2_runtime_load_respects_multi_client_env_overrides(monkeypatch):
    from piper_l_task.go2_runtime import endpoint, load

    monkeypatch.setenv("GO2_BOARD_IP", "192.168.123.119")
    monkeypatch.setenv("GO2_DEV_IP", "192.168.123.188")
    monkeypatch.setenv("GO2_WIFI_IFACE", "wlp0s20f3")
    monkeypatch.setenv("GO2_SETUP", "/tmp/custom_setup_go2_nav.sh")

    cfg = load()
    assert cfg["routing"]["board_wifi_ip"] == "192.168.123.119"
    assert cfg["routing"]["laptop_ip"] == "192.168.123.188"
    assert cfg["routing"]["laptop_interface"] == "wlp0s20f3"
    assert cfg["nav_setup"] == "/tmp/custom_setup_go2_nav.sh"
    assert endpoint(cfg, "wireless") == "lzq@192.168.123.119"


def test_load_local_env_precedence_and_cli_dry_runs(tmp_path):
    # 1) 验证 scripts/load_local_env.sh 语法与显式环境变量优先于 .env.local
    fake_repo = tmp_path / "repo"
    (fake_repo / "scripts").mkdir(parents=True)
    (fake_repo / "scripts" / "load_local_env.sh").write_text(
        (REPO_ROOT / "scripts" / "load_local_env.sh").read_text(encoding="utf-8"),
        encoding="utf-8",
    )
    (fake_repo / ".env.local").write_text(
        "GO2_DEV_IP=192.168.123.145\nGO2_WIFI_IFACE=wlan9\nGO2_SETUP=/tmp/from_env_local.sh\n",
        encoding="utf-8",
    )
    out = subprocess.check_output(
        [
            "bash",
            "-c",
            f'export REPO_ROOT="{fake_repo}" GO2_DEV_IP="192.168.123.200"; '
            f'source "{fake_repo}/scripts/load_local_env.sh" && '
            'printf "%s|%s|%s" "$GO2_DEV_IP" "$GO2_WIFI_IFACE" "$GO2_SETUP"',
        ],
        text=True,
    )
    assert out == "192.168.123.200|wlan9|/tmp/from_env_local.sh"

    # 2) 验证 ./go2piper.sh setup --dry-run 与 board-net-setup --plan
    res_setup = subprocess.run(
        ["bash", str(REPO_ROOT / "go2piper.sh"), "setup", "--dry-run"],
        text=True,
        capture_output=True,
        check=True,
    )
    assert "[DRY-RUN]" in res_setup.stdout

    res_net = subprocess.run(
        ["bash", str(REPO_ROOT / "go2piper.sh"), "board-net-setup", "--plan"],
        text=True,
        capture_output=True,
        check=True,
    )
    assert "plan_only" in res_net.stdout
    assert "192.168.123.161" in res_net.stdout


def test_open_vocab_config_allows_weights_env_override(monkeypatch):
    from vision.open_vocab_yoloe_server import load_open_trash_config

    monkeypatch.setenv("GO2_YOLOE_WEIGHTS", "/custom/models/yoloe-11m-seg.pt")
    monkeypatch.setenv("GO2_YOLOE_CACHE_DIR", "/custom/models/cache")
    cfg = load_open_trash_config()
    assert cfg["model"]["weights_path"] == "/custom/models/yoloe-11m-seg.pt"
    assert cfg["model"]["cache_dir"] == "/custom/models/cache"
