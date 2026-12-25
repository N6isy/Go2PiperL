#!/usr/bin/env python3
"""Update only an already managed wireless routing.json, with backup/rollback.

No installation, Wi-Fi profile edits, module loads, default route changes or
robot commands. Existing routing_lease owns precise route/firewall undo.
Apply from the retained wired recovery path; default is read-only plan.
"""
import argparse
from datetime import datetime
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import uuid

PREFIX=Path('/opt/go2-wireless')


def plan(current,candidate,role,addresses,validate):
    current=validate(current);candidate=validate(candidate)
    # Address migration does not authorize interface/peer/security changes.
    allowed={'laptop_ip','board_wifi_ip'}
    if set(current)!=set(candidate) or any(current[k]!=candidate[k]for k in current if k not in allowed):
        raise ValueError('only verified laptop/board IPv4 changes permitted; no interface or internal-peer changes')
    if role not in ('board','laptop'):raise ValueError('installed role required')
    key='board_wifi_ip'if role=='board'else 'laptop_ip'
    if candidate[key]not in addresses:raise ValueError('candidate does not match live interface IPv4')
    return {k:dict(before=current[k],after=candidate[k])for k in current if current[k]!=candidate[k]}


def apply_profile(candidate,*,expected_sha,confirm,prefix=PREFIX,run=subprocess.run,euid=os.geteuid):
    if euid()!=0 or confirm!='WIRED_RECOVERY_PRESENT':raise RuntimeError('sudo and WIRED_RECOVERY_PRESENT required')
    config=prefix/'routing.json';old=config.read_bytes()
    if hashlib.sha256(old).hexdigest()!=expected_sha:raise RuntimeError('installed routing changed since read-only review')
    manifest=json.loads((prefix/'managed-install.json').read_text());role=manifest['role']
    if role not in ('board','laptop'):raise ValueError('unrecognized installed role')
    names=['go2-wireless-discovery.service','go2-wireless-board-routing.service']if role=='board'else ['go2-wireless-laptop-routing.service']
    if not set(names)<=set(manifest['units']):raise ValueError('communication units are not owned by this runtime')
    def command(args,check=True):return run(args,check=check,capture_output=True,text=True,timeout=100)
    active=[name for name in names if command(['systemctl','is-active','--quiet',name],False).returncode==0]
    backup=prefix.parent/'go2-wireless-backups'/('routing_'+datetime.now().strftime('%Y%m%d_%H%M%S')+'_'+uuid.uuid4().hex[:8])
    backup.mkdir(parents=True);(backup/'routing.json').write_bytes(old)
    (backup/'change.json').write_text(json.dumps(dict(role=role,previous_active=active,
        candidate=candidate,motion_commands_sent=False),indent=2)+'\n')
    def write(data):
        temp=config.with_name('.routing.json.new');temp.write_bytes(data);temp.chmod(0o644);os.replace(temp,config)
    try:
        for name in active:command(['systemctl','stop',name])
        write((json.dumps(candidate,indent=2)+'\n').encode())
        # Association/crypto were checked separately. This reuses installed
        # communication-only units; no D1/PiPER/navigation service involved.
        if role=='board':
            command(['systemctl','start','go2-wireless-board-routing.service'])
            command(['systemctl','start','go2-wireless-discovery.service'])
        else:command(['systemctl','start','go2-wireless-laptop-routing.service'])
    except BaseException:
        for name in names:command(['systemctl','stop',name],False)
        write(old)
        for name in reversed(active):command(['systemctl','start',name],False)
        print('更新失败，旧配置已恢复；备份：'+str(backup),flush=True);raise
    print('通信配置已更新，备份：'+str(backup),flush=True)
    return backup


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--candidate',type=Path,required=True)
    p.add_argument('--expected-sha256');p.add_argument('--apply',action='store_true');p.add_argument('--confirm')
    a=p.parse_args()
    sys.path.insert(0,str(PREFIX));from routing_lease import validate
    candidate=validate(json.loads(a.candidate.read_text()));current=json.loads((PREFIX/'routing.json').read_text())
    role=json.loads((PREFIX/'managed-install.json').read_text())['role']
    iface=candidate['board_wifi_interface']if role=='board'else candidate['laptop_interface']
    r=subprocess.run(['ip','-j','address','show','dev',iface],capture_output=True,text=True,check=True,timeout=5)
    ips=[a['local']for i in json.loads(r.stdout)for a in i.get('addr_info',[])if a.get('family')=='inet']
    change=plan(current,candidate,role,ips,validate)
    digest=hashlib.sha256((PREFIX/'routing.json').read_bytes()).hexdigest()
    print(json.dumps(dict(role=role,changes=change,installed_sha256=digest,motion_commands_sent=False),ensure_ascii=False,indent=2),flush=True)
    if a.apply:
        apply_profile(candidate,expected_sha=a.expected_sha256,confirm=a.confirm)


if __name__=='__main__':main()
