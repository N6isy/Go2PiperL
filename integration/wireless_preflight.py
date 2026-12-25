#!/usr/bin/env python3
"""Read-only wireless transport check. NEVER starts services or motion.

Transport readiness is not localization, DDS, obstacle, or motion readiness.
"""
import argparse
import ipaddress
import json
import shlex
import subprocess

REMOTE = r'''
import json, subprocess
from pathlib import Path
def run(args):
    p=subprocess.run(args,text=True,capture_output=True,timeout=5)
    return p.stdout.strip() if p.returncode==0 else ''
ccm=[]
for block in Path('/proc/crypto').read_text().split('\n\n'):
    fields=dict((k.strip(),v.strip()) for k,v in (s.split(':',1) for s in block.splitlines() if ':' in s))
    if fields.get('name')=='ccm(aes)':ccm.append(fields)
addresses=json.loads(run(['ip','-j','address','show','dev','wlan0']) or '[]')
ips=[a['local'] for i in addresses for a in i.get('addr_info',[]) if a.get('family')=='inet' and a.get('scope')=='global']
source=ips[0] if len(ips)==1 else None
peer=__PEER__
route=json.loads(run(['ip','-j','route','get',peer,'from',source]) or '[]') if source else []
print(json.dumps(dict(boot_id=Path('/proc/sys/kernel/random/boot_id').read_text().strip(),
    wireless_ips=ips,wireless_mac=Path('/sys/class/net/wlan0/address').read_text().strip(),
    link=run(['iw','dev','wlan0','link']),reply_route=route,ccm=ccm,
    internal_route=run(['ip','route','get','192.168.123.161']),motion_commands_sent=False)))
'''


def assess(record, expected_ip):
    ccm=record.get('ccm',[])
    highest=max((int(e.get('priority',-1)) for e in ccm),default=-1)
    winners=[e for e in ccm if int(e.get('priority',-1))==highest]
    return {
        'wireless_address_matches':record.get('wireless_ips')==[expected_ip],
        'associated_5ghz':('Connected to ' in record.get('link','') and
                          any('freq: '+str(n) in record.get('link','') for n in range(5000,6001,5))),
        'reply_uses_wlan0':any(r.get('dev')=='wlan0' for r in record.get('reply_route',[])),
        'cpu_ccm_selected':len(winners)==1 and winners[0].get('driver')=='ccm-aes-ce',
    }


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--board-host',required=True)
    p.add_argument('--host-key-alias',required=True)
    p.add_argument('--laptop-interface',required=True)
    args=p.parse_args()
    target=str(ipaddress.IPv4Address(args.board_host.rsplit('@',1)[-1]))
    local=json.loads(subprocess.check_output(['ip','-j','address','show','dev',args.laptop_interface],text=True))
    ips=[a['local'] for i in local for a in i.get('addr_info',[]) if a.get('family')=='inet' and a.get('scope')=='global']
    if len(ips)!=1:raise RuntimeError('开发机接口没有唯一 IPv4，先检查网络')
    remote=REMOTE.replace('__PEER__',repr(str(ipaddress.IPv4Address(ips[0]))))
    result=subprocess.run(['ssh','-S','none','-o','BatchMode=yes','-o','ConnectTimeout=5',
        '-o','ServerAliveInterval=3','-o','ServerAliveCountMax=2',
        '-o','HostKeyAlias='+args.host_key_alias,args.board_host,'python3 -c '+shlex.quote(remote)],
        capture_output=True,text=True,timeout=25)
    if result.returncode:
        print('无线自检未通过：板端不可访问。保持任务停止，检查供电/地址；必要时插回上行网线。')
        print(result.stderr.strip())
        return 2
    record=json.loads(result.stdout)
    checks=assess(record,target)
    print(json.dumps(dict(checks=checks,evidence=record),ensure_ascii=False,indent=2))
    passed=all(checks.values())
    print('无线传输基础自检通过；未验证 DDS/定位/运动，不会启动机器人。' if passed else
          '无线传输基础自检未通过；不会启动机器人。')
    return 0 if passed else 2


if __name__=='__main__':
    try:raise SystemExit(main())
    except (RuntimeError,ValueError,OSError,subprocess.SubprocessError) as exc:
        print('无线自检失败：'+str(exc))
        raise SystemExit(2)
