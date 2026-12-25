#!/usr/bin/env python3
"""Stop exactly the recorded attended Wi-Fi test; leave eth0 and CPU CCM alone."""
import argparse
import ipaddress
import json
import os
import pwd
from pathlib import Path
import subprocess
import sys


def run(argv, check=True):
    return subprocess.run(argv, text=True, capture_output=True, check=check)


def main():
    # /tmp protected_regular intentionally prevents root from creating/truncating
    # another user's file. Update the user-owned metadata as its owner instead.
    if sys.argv[1:]==['--finalize-state']:
        ready=Path('/tmp/go2_wifi_attended_latest.json')
        if ready.is_symlink() or ready.stat().st_uid!=os.geteuid():
            raise RuntimeError('state owner mismatch or symlink')
        if run(['iw','dev','wlan0','link']).stdout.strip()!='Not connected.':
            raise RuntimeError('wireless still connected')
        if any(r.get('priority')==32122 for r in json.loads(run(['ip','-j','rule','show']).stdout)):
            raise RuntimeError('test rule remains')
        record=json.loads(ready.read_text())
        record.update(ready=False,temporary_route_cleanup_requested=True,test_stopped=True)
        ready.write_text(json.dumps(record,indent=2)+'\n')
        print('WIFI_TEST_STOPPED metadata finalized.',flush=True)
        return
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--boot-id',required=True)
    p.add_argument('--profile-uuid',required=True)
    p.add_argument('--wireless-ip',required=True)
    p.add_argument('--laptop',required=True)
    args=p.parse_args()
    if os.geteuid()!=0:raise RuntimeError('attended sudo required')
    if Path('/proc/sys/kernel/random/boot_id').read_text().strip()!=args.boot_id:
        raise RuntimeError('boot changed: inspect again')
    source=str(ipaddress.IPv4Address(args.wireless_ip))
    laptop=str(ipaddress.IPv4Address(args.laptop))
    ready=Path('/tmp/go2_wifi_attended_latest.json')
    record=json.loads(ready.read_text())
    if (record.get('wireless_ip'),record.get('laptop'),record.get('test_rule_priority'))!=(source,laptop,'32122'):
        raise RuntimeError('test metadata mismatch')
    uuid=run(['nmcli','-g','connection.uuid','connection','show',record['profile']]).stdout.strip()
    if uuid!=args.profile_uuid:raise RuntimeError('profile UUID mismatch')
    wired_before=json.loads(run(['ip','-j','route','show','dev','eth0']).stdout)
    rules=json.loads(run(['ip','-j','rule','show']).stdout)
    matches=[r for r in rules if r.get('priority')==32122]
    for r in matches:
        if (r.get('src','').split('/')[0],r.get('dst','').split('/')[0],str(r.get('table'))) != (source,laptop,'32122'):
            raise RuntimeError('unexpected rule: refusing cleanup')
    if len(matches)>1:raise RuntimeError('duplicate rules: inspect first')
    if matches:
        run(['ip','rule','del','priority','32122','from',source+'/32','to',laptop+'/32','lookup','32122'])
    route=run(['ip','-j','route','show','table','32122'],check=False)
    if route.returncode==0:
        for r in json.loads(route.stdout or '[]'):
            if (r.get('dst','').split('/')[0],r.get('dev'),r.get('prefsrc')) != (laptop,'wlan0',source):
                raise RuntimeError('unexpected test-table route: refusing cleanup')
            run(['ip','route','del','table','32122',laptop+'/32','dev','wlan0','src',source])
    active=run(['nmcli','-t','-f','UUID','connection','show','--active']).stdout.splitlines()
    if uuid in active:
        print(run(['nmcli','--wait','15','connection','down','uuid',uuid]).stdout,flush=True)
    if run(['iw','dev','wlan0','link']).stdout.strip()!='Not connected.':
        raise RuntimeError('wlan0 still connected; do not unplug yet')
    if wired_before!=json.loads(run(['ip','-j','route','show','dev','eth0']).stdout):
        raise RuntimeError('wired route changed unexpectedly; inspect before proceeding')
    owner=pwd.getpwuid(ready.stat().st_uid).pw_name
    print(run(['runuser','-u',owner,'--','python3',str(Path(__file__).resolve()),'--finalize-state']).stdout,flush=True)
    print('WIFI_TEST_STOPPED: test route removed; Wi-Fi disconnected; eth0 unchanged; CPU CCM retained.',flush=True)


if __name__=='__main__':main()
