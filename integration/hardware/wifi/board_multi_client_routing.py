#!/usr/bin/env python3
"""板端多客户端 Wi-Fi 通用接口优先级与策略路由配置器（零运动指令、可一键回滚）。

背景与设计原则：
- Go2 板端 Orin 同时连接两张网卡且共用 192.168.123.0/24 子网：
    1) eth0 (192.168.123.18/24): 狗本体有线内网（主控 MCU 192.168.123.161 等，500Hz RL 核心链路）；
    2) wlan0 (192.168.123.117/24): 局域网 5GHz Wi-Fi（metric=600，低于 eth0）。
- 旧版只给单台开发机 (.111/32) 加主机路由，导致同一局域网下的其他开发机（任意 DHCP IP）SSH 连板端时，
  回包按主路由表被扔进 eth0 黑洞而超时，且板端无法主动连回其他开发机的 YOLOE (:18875) 与 RL UDP (:19001)。

本工具通过“两层隔离”彻底根治该问题，同时 100% 保护 eth0 狗本体内网与有线救砖：
1. 入站源地址策略路由（Policy Routing, table 100）：
   - `ip route replace 192.168.123.0/24 dev wlan0 src 192.168.123.117 table 100`
   - `ip rule add from 192.168.123.117/32 table 100 priority 100`
   -> 局域网内任意 IP 客户端访问 192.168.123.117（SSH/相机/监视），回包 100% 原路走 wlan0，绝不掉进 eth0！
2. 出站精确分流（最长前缀匹配，不改 eth0 默认 metric）：
   - 狗本体固定内网节点（默认 192.168.123.161/32 及可扩展列表）显式以 /32 钉死在 eth0（最高优先级）；
   - 路由器 Wi-Fi 客户端高段地址池（默认 192.168.123.64/26 即 .64~.127，以及 192.168.123.128/25 即 .128~.254）
     指向 wlan0（注意 /32 严格优先于 /25，因此 .161/32 仍 100% 走 eth0，且 .1~.63 保留给 eth0 与有线救砖）；
   - 同步加固 eth0/wlan0 的 arp_ignore=1、arp_announce=2，防止同网段双网卡 ARP 串扰。

默认仅输出执行计划（--plan）；需显式传入 --apply --confirm ENABLE_BOARD_MULTI_CLIENT_WIFI 才会下发内核规则。
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import ipaddress
import json
import os
from pathlib import Path
import re
import subprocess
import sys
from typing import Any

SERVICE_NAME = "go2-multi-client-wifi-routing.service"
SERVICE_PATH = Path("/etc/systemd/system") / SERVICE_NAME
INSTALL_DIR = Path("/opt/go2-wireless")
INSTALLED_SCRIPT = INSTALL_DIR / "board_multi_client_routing.py"
INSTALLED_CONFIG = INSTALL_DIR / "multi_client_routing.json"


@dataclass(frozen=True, slots=True)
class MultiClientRoutingSpec:
    wifi_iface: str = "wlan0"
    wifi_ip: str = "192.168.123.117"
    wifi_subnet: str = "192.168.123.0/24"
    internal_iface: str = "eth0"
    # 狗本体内网核心固定节点（以 /32 最高优先级钉死在 eth0，确保 500Hz RL 与雷达零风险）
    internal_pinned_hosts: tuple[str, ...] = ("192.168.123.161", "192.168.123.15", "192.168.123.20")
    # 屋子 Wi-Fi 客户端网段块（覆盖 .64~.254，其中 .161/32 由更长前缀钉死在 eth0）
    wifi_client_cidrs: tuple[str, ...] = ("192.168.123.64/26", "192.168.123.128/25")
    policy_table: int = 100
    policy_priority: int = 100
    wifi_cidr_metric: int = 50


def validate_spec(spec: MultiClientRoutingSpec) -> MultiClientRoutingSpec:
    if not re.fullmatch(r"[a-zA-Z0-9_.:-]{1,15}", spec.wifi_iface):
        raise ValueError(f"非法无线网卡名: {spec.wifi_iface}")
    if not re.fullmatch(r"[a-zA-Z0-9_.:-]{1,15}", spec.internal_iface):
        raise ValueError(f"非法内网网卡名: {spec.internal_iface}")
    if spec.wifi_iface == spec.internal_iface:
        raise ValueError("wifi_iface 与 internal_iface 必须不同")

    wifi_ip = ipaddress.IPv4Address(spec.wifi_ip)
    subnet = ipaddress.IPv4Network(spec.wifi_subnet, strict=False)
    if wifi_ip not in subnet:
        raise ValueError(f"wifi_ip ({wifi_ip}) 不在 wifi_subnet ({subnet}) 内")
    if not (10 <= int(spec.policy_table) <= 250):
        raise ValueError("policy_table 必须在 10..250 之间")
    if not (10 <= int(spec.policy_priority) <= 30000):
        raise ValueError("policy_priority 必须在 10..30000 之间")

    pinned: list[str] = []
    for h in spec.internal_pinned_hosts:
        addr = ipaddress.IPv4Address(h)
        if addr == wifi_ip:
            raise ValueError(f"内网钉死 IP 不能与 wifi_ip ({wifi_ip}) 相同")
        pinned.append(str(addr))
    if "192.168.123.161" not in pinned:
        pinned.insert(0, "192.168.123.161")

    cidrs: list[str] = []
    for c in spec.wifi_client_cidrs:
        net = ipaddress.IPv4Network(c, strict=True)
        if not net.subnet_of(subnet):
            raise ValueError(f"Wi-Fi 客户端分流段 {net} 必须属于 {subnet}")
        cidrs.append(str(net))

    return MultiClientRoutingSpec(
        wifi_iface=spec.wifi_iface,
        wifi_ip=str(wifi_ip),
        wifi_subnet=str(subnet),
        internal_iface=spec.internal_iface,
        internal_pinned_hosts=tuple(dict.fromkeys(pinned)),
        wifi_client_cidrs=tuple(dict.fromkeys(cidrs)),
        policy_table=int(spec.policy_table),
        policy_priority=int(spec.policy_priority),
        wifi_cidr_metric=int(spec.wifi_cidr_metric),
    )


def resolve_expected_outbound_interface(target_ip: str, spec: MultiClientRoutingSpec) -> str:
    """按 Linux 最长前缀匹配规则纯数学验证任意目标 IP 在应用后的出接口（供单测核验）。"""
    s = validate_spec(spec)
    addr = ipaddress.IPv4Address(target_ip)
    candidates: list[tuple[int, int, str]] = []  # (prefixlen, -metric, iface)

    # 1) /32 钉死 eth0 的狗本体内网节点
    for h in s.internal_pinned_hosts:
        if addr == ipaddress.IPv4Address(h):
            candidates.append((32, -10, s.internal_iface))

    # 2) Wi-Fi 客户端分流 CIDR（/26, /25）
    for c in s.wifi_client_cidrs:
        net = ipaddress.IPv4Network(c, strict=True)
        if addr in net:
            candidates.append((net.prefixlen, -s.wifi_cidr_metric, s.wifi_iface))

    # 3) 默认 eth0 /24 直连路由（metric 100）与 wlan0 /24 直连路由（metric 600）
    sub = ipaddress.IPv4Network(s.wifi_subnet, strict=False)
    if addr in sub:
        candidates.append((sub.prefixlen, -100, s.internal_iface))
        candidates.append((sub.prefixlen, -600, s.wifi_iface))

    if not candidates:
        return "default"
    candidates.sort(key=lambda item: (item[0], item[1]), reverse=True)
    return candidates[0][2]


def build_apply_and_rollback_commands(spec: MultiClientRoutingSpec) -> tuple[list[list[str]], list[list[str]]]:
    """生成幂等的应用命令序列与精确回滚命令序列。"""
    s = validate_spec(spec)
    apply_cmds: list[list[str]] = []
    rollback_cmds: list[list[str]] = []

    # 1) ARP 隔离：防止同网段 eth0/wlan0 互相乱回 ARP
    for iface in (s.internal_iface, s.wifi_iface):
        apply_cmds.append(["sysctl", "-w", f"net.ipv4.conf.{iface}.arp_ignore=1"])
        apply_cmds.append(["sysctl", "-w", f"net.ipv4.conf.{iface}.arp_announce=2"])

    # 2) 最优先：把狗本体内网固定节点以 /32 钉死在 eth0（绝不断狗本体控制与雷达）
    for host in s.internal_pinned_hosts:
        apply_cmds.append(["ip", "route", "replace", f"{host}/32", "dev", s.internal_iface, "metric", "10"])
        rollback_cmds.append(["ip", "route", "del", f"{host}/32", "dev", s.internal_iface])

    # 3) 出站分流：局域网 Wi-Fi 高段 DHCP 池走 wlan0，使板端能主动连回任意开发机的 YOLOE(:18875) 和 RL UDP(:19001)
    for cidr in s.wifi_client_cidrs:
        apply_cmds.append(
            ["ip", "route", "replace", cidr, "dev", s.wifi_iface, "src", s.wifi_ip, "metric", str(s.wifi_cidr_metric)]
        )
        rollback_cmds.append(["ip", "route", "del", cidr, "dev", s.wifi_iface])

    # 4) 入站源地址策略路由（table 100）：任意局域网客户端访问 wifi_ip，回包 100% 原路走 wlan0
    apply_cmds.append(
        ["ip", "route", "replace", s.wifi_subnet, "dev", s.wifi_iface, "src", s.wifi_ip, "table", str(s.policy_table)]
    )
    apply_cmds.append(
        ["ip", "rule", "add", "from", f"{s.wifi_ip}/32", "table", str(s.policy_table), "priority", str(s.policy_priority)]
    )

    rollback_cmds.append(
        ["ip", "rule", "del", "from", f"{s.wifi_ip}/32", "table", str(s.policy_table), "priority", str(s.policy_priority)]
    )
    rollback_cmds.append(["ip", "route", "del", s.wifi_subnet, "dev", s.wifi_iface, "table", str(s.policy_table)])

    return apply_cmds, rollback_cmds


def build_systemd_unit(config_path: Path = INSTALLED_CONFIG, script_path: Path = INSTALLED_SCRIPT) -> str:
    return (
        "[Unit]\n"
        "Description=Go2 board multi-client Wi-Fi policy & split routing (no motion)\n"
        "After=network-online.target go2-wireless-link.service\n"
        "Wants=network-online.target go2-wireless-link.service\n"
        "PartOf=go2-wireless.target\n"
        "\n"
        "[Service]\n"
        "Type=oneshot\n"
        "RemainAfterExit=yes\n"
        f"ExecStart=/usr/bin/python3 {script_path} --config {config_path} --apply --confirm ENABLE_BOARD_MULTI_CLIENT_WIFI\n"
        f"ExecStop=/usr/bin/python3 {script_path} --config {config_path} --rollback --confirm ENABLE_BOARD_MULTI_CLIENT_WIFI\n"
        "\n"
        "[Install]\n"
        "WantedBy=multi-user.target go2-wireless.target\n"
    )


def _run(argv: list[str], *, check: bool = True) -> subprocess.CompletedProcess[str]:
    return subprocess.run(argv, text=True, capture_output=True, check=check, timeout=10)


def _rule_exists(spec: MultiClientRoutingSpec) -> bool:
    res = _run(["ip", "-j", "rule", "show"], check=False)
    if res.returncode != 0:
        return False
    try:
        rules = json.loads(res.stdout or "[]")
    except Exception:
        return False
    for r in rules:
        if (
            str(r.get("src") or "") == spec.wifi_ip
            and int(r.get("priority", -1)) == int(spec.policy_priority)
            and str(r.get("table") or "") == str(spec.policy_table)
        ):
            return True
    return False


def spec_to_dict(spec: MultiClientRoutingSpec) -> dict[str, Any]:
    return {
        "wifi_iface": spec.wifi_iface,
        "wifi_ip": spec.wifi_ip,
        "wifi_subnet": spec.wifi_subnet,
        "internal_iface": spec.internal_iface,
        "internal_pinned_hosts": list(spec.internal_pinned_hosts),
        "wifi_client_cidrs": list(spec.wifi_client_cidrs),
        "policy_table": spec.policy_table,
        "policy_priority": spec.policy_priority,
        "wifi_cidr_metric": spec.wifi_cidr_metric,
    }


def spec_from_dict(doc: dict[str, Any]) -> MultiClientRoutingSpec:
    return validate_spec(
        MultiClientRoutingSpec(
            wifi_iface=str(doc.get("wifi_iface", "wlan0")),
            wifi_ip=str(doc.get("wifi_ip", "192.168.123.117")),
            wifi_subnet=str(doc.get("wifi_subnet", "192.168.123.0/24")),
            internal_iface=str(doc.get("internal_iface", "eth0")),
            internal_pinned_hosts=tuple(doc.get("internal_pinned_hosts") or ("192.168.123.161", "192.168.123.15", "192.168.123.20")),
            wifi_client_cidrs=tuple(doc.get("wifi_client_cidrs") or ("192.168.123.64/26", "192.168.123.128/25")),
            policy_table=int(doc.get("policy_table", 100)),
            policy_priority=int(doc.get("policy_priority", 100)),
            wifi_cidr_metric=int(doc.get("wifi_cidr_metric", 50)),
        )
    )


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--config", type=Path, default=None, help="可选 JSON 配置文件路径")
    ap.add_argument("--wifi-iface", default="wlan0")
    ap.add_argument("--wifi-ip", default="192.168.123.117")
    ap.add_argument("--internal-iface", default="eth0")
    ap.add_argument(
        "--eth0-peers",
        default="192.168.123.161,192.168.123.15,192.168.123.20",
        help="必须以 /32 钉死在 eth0 的狗本体内网固定 IP（逗号分隔）",
    )
    ap.add_argument(
        "--wifi-cidrs",
        default="192.168.123.64/26,192.168.123.128/25",
        help="分流走 wlan0 的屋子 Wi-Fi 客户端网段（逗号分隔）",
    )
    ap.add_argument("--apply", action="store_true", help="立即应用内核策略路由与分流规则（需 sudo）")
    ap.add_argument("--rollback", action="store_true", help="一键回滚所有由本工具添加的规则（需 sudo）")
    ap.add_argument("--install-systemd", action="store_true", help="安装开机自启 systemd 服务并立即生效（需 sudo）")
    ap.add_argument("--confirm", default="", help="执行写操作必填: ENABLE_BOARD_MULTI_CLIENT_WIFI")
    return ap.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    if args.config is not None and args.config.is_file():
        spec = spec_from_dict(json.loads(args.config.read_text(encoding="utf-8")))
    else:
        spec = validate_spec(
            MultiClientRoutingSpec(
                wifi_iface=args.wifi_iface,
                wifi_ip=args.wifi_ip,
                internal_iface=args.internal_iface,
                internal_pinned_hosts=tuple(x.strip() for x in args.eth0_peers.split(",") if x.strip()),
                wifi_client_cidrs=tuple(x.strip() for x in args.wifi_cidrs.split(",") if x.strip()),
            )
        )

    apply_cmds, rollback_cmds = build_apply_and_rollback_commands(spec)
    if not (args.apply or args.rollback or args.install_systemd):
        print(
            json.dumps(
                {
                    "mode": "plan_only",
                    "spec": spec_to_dict(spec),
                    "apply_commands": [" ".join(c) for c in apply_cmds],
                    "rollback_commands": [" ".join(c) for c in rollback_cmds],
                    "sample_routes": {
                        "192.168.123.161 (Go2 MCU)": resolve_expected_outbound_interface("192.168.123.161", spec),
                        "192.168.123.15 (内网设备)": resolve_expected_outbound_interface("192.168.123.15", spec),
                        "192.168.123.10 (有线救砖)": resolve_expected_outbound_interface("192.168.123.10", spec),
                        "192.168.123.111 (开发机A)": resolve_expected_outbound_interface("192.168.123.111", spec),
                        "192.168.123.125 (开发机B)": resolve_expected_outbound_interface("192.168.123.125", spec),
                        "192.168.123.210 (开发机C)": resolve_expected_outbound_interface("192.168.123.210", spec),
                    },
                    "motion_commands_sent": False,
                },
                ensure_ascii=False,
                indent=2,
            ),
            flush=True,
        )
        return 0

    if os.geteuid() != 0 or args.confirm != "ENABLE_BOARD_MULTI_CLIENT_WIFI":
        print("ERROR: 需要 sudo 权限并传入 --confirm ENABLE_BOARD_MULTI_CLIENT_WIFI", file=sys.stderr)
        return 2

    if args.rollback:
        for cmd in rollback_cmds:
            _run(cmd, check=False)
        print("MULTI_CLIENT_ROUTING_ROLLED_BACK", flush=True)
        return 0

    if args.install_systemd:
        import shutil

        INSTALL_DIR.mkdir(parents=True, exist_ok=True)
        if Path(__file__).resolve() != INSTALLED_SCRIPT.resolve():
            shutil.copyfile(Path(__file__).resolve(), INSTALLED_SCRIPT)
            INSTALLED_SCRIPT.chmod(0o755)
        INSTALLED_CONFIG.write_text(json.dumps(spec_to_dict(spec), indent=2) + "\n", encoding="utf-8")
        SERVICE_PATH.write_text(build_systemd_unit(INSTALLED_CONFIG, INSTALLED_SCRIPT), encoding="utf-8")
        _run(["systemctl", "daemon-reload"])
        _run(["systemctl", "enable", SERVICE_NAME])

    # 应用幂等策略路由与分流规则
    for cmd in apply_cmds:
        if cmd[:3] == ["ip", "rule", "add"] and _rule_exists(spec):
            continue
        _run(cmd, check=True)

    if args.install_systemd:
        _run(["systemctl", "restart", SERVICE_NAME], check=False)
    print(f"MULTI_CLIENT_ROUTING_APPLIED wifi={spec.wifi_iface}({spec.wifi_ip}) internal={spec.internal_iface}", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
