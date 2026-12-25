#!/usr/bin/env python3
"""Interactive board-side 5GHz test setup; keep wired recovery unchanged.

Passwords are handled by sudo/nmcli on a TTY, never Python/chat/log arguments.
A temporary source+destination rule directs ONLY the wireless IP's packets to
the specified laptop through wlan0. Remove it on completion/timeout/interrupt.
"""
import argparse
import ipaddress
import json
from pathlib import Path
import subprocess
import tempfile
import time
import sys


def run(argv, *, capture=True, check=True):
    return subprocess.run(argv, text=True, capture_output=capture, check=check)


def select_ipv4(addresses):
    candidates=[a['local'] for interface in addresses for a in interface.get('addr_info',[])
                if a.get('family')=='inet' and a.get('scope')=='global']
    if len(candidates)!=1:raise ValueError('one unambiguous WLAN IPv4 required')
    return str(ipaddress.IPv4Address(candidates[0]))


def require_cpu_ccm():
    implementations=[]
    for block in Path('/proc/crypto').read_text().strip().split('\n\n'):
        fields=dict((k.strip(),v.strip()) for k,v in
                    (line.split(':',1) for line in block.splitlines() if ':' in line))
        if fields.get('name')=='ccm(aes)':implementations.append(fields)
    if not implementations:raise RuntimeError('no CCM implementations')
    best=max(int(a['priority']) for a in implementations)
    winners=[a for a in implementations if int(a['priority'])==best]
    if len(winners)!=1 or winners[0].get('driver')!='ccm-aes-ce' or best!=2000:
        raise RuntimeError('temporary CPU CCM priority is not active; refusing association')


def finish_kernel_reader(process):
    """sudo may exec a root-owned reader: its timeout is the fallback, not a cleanup failure."""
    if process is None or process.poll() is not None:return
    try:
        process.terminate()
        process.wait(timeout=5)
    except (PermissionError,ProcessLookupError,subprocess.TimeoutExpired):
        print('Kernel reader could not be stopped by this user; its bounded timeout remains active.',flush=True)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--ssid',required=True)
    p.add_argument('--bssid',required=True)
    p.add_argument('--laptop',required=True)
    p.add_argument('--profile',default='go2-wifi-test-20261022')
    p.add_argument('--kernel-evidence',action='store_true',
                   help='stream kernel events to the attended terminal before association')
    p.add_argument('--require-cpu-ccm',action='store_true',
                   help='refuse association unless the reviewed temporary CPU CCM is active')
    p.add_argument('--hold-seconds',type=int,default=900,
                   help='attended test route duration, 60..3600 seconds (default 900)')
    args=p.parse_args()
    if not 60<=args.hold_seconds<=3600:raise ValueError('hold duration must be 60..3600 seconds')
    laptop=str(ipaddress.IPv4Address(args.laptop))
    iface='wlan0';table='32122';priority='32122'
    state=Path(tempfile.mkdtemp(prefix='go2_wifi_attended_'))
    ready=Path('/tmp/go2_wifi_attended_latest.json')
    route_added=False;rule_added=False;source=None
    kernel_log=None
    print('Keep the original Ethernet cable plugged in. NO robot/arm control will start.',flush=True)
    print('State directory:',state,flush=True)
    try:
        if args.require_cpu_ccm:require_cpu_ccm()
        # Local TTY credential entry only; never sudo -S or command-line PSK.
        run(['sudo','-v'],capture=False)
        print('BOOT_ID:',Path('/proc/sys/kernel/random/boot_id').read_text().strip(),flush=True)
        print('UPTIME:',Path('/proc/uptime').read_text().strip(),flush=True)
        if args.kernel_evidence:
            # Root reader is bounded even if the SSH connection disappears.
            # Output is relayed to the laptop terminal log, not only board /tmp.
            kernel_log=subprocess.Popen(['sudo','-n','timeout',str(args.hold_seconds+120),'dmesg',
                                         '--follow'],
                                        stdout=sys.stdout,stderr=sys.stderr)
            time.sleep(0.3)
            if kernel_log.poll() is not None:
                raise RuntimeError('kernel evidence reader failed; refusing unlogged association')
        exists=run(['nmcli','-g','connection.id','connection','show',args.profile],check=False)
        if exists.returncode==0:raise RuntimeError('test profile already exists; inspect rather than overwrite')
        driver=(Path('/sys/class/net')/iface/'device/driver').resolve().name
        if driver!='mt76x2u':raise RuntimeError('expected MT7612U wlan0 driver, got '+driver)
        wired_before=json.loads(run(['ip','-j','route','show','dev','eth0']).stdout)
        if not any(r.get('dst')=='default' for r in wired_before):
            raise RuntimeError('wired default route absent; retain recovery before connecting')
        rules=json.loads(run(['ip','-j','rule','show']).stdout)
        if any(r.get('priority')==int(priority) or str(r.get('table'))==table for r in rules):
            raise RuntimeError('test routing table/priority already in use')
        # Missing numeric routing tables may report nonzero with no content.
        existing=run(['ip','-j','route','show','table',table],check=False)
        if existing.returncode==0 and json.loads(existing.stdout or '[]'):
            raise RuntimeError('test routing table is nonempty')
        run(['sudo','nmcli','connection','add','type','wifi','ifname',iface,
             'con-name',args.profile,'ssid',args.ssid,'802-11-wireless.band','a',
             '802-11-wireless.bssid',args.bssid,'802-11-wireless.powersave','2',
             'wifi-sec.key-mgmt','wpa-psk','wifi-sec.psk-flags','2',
             'ipv4.method','auto','ipv4.never-default','yes','ipv4.ignore-auto-dns','yes',
             'ipv4.route-metric','600','ipv6.method','disabled',
             'connection.autoconnect','no'],capture=False)
        print('\nEnter the room Wi-Fi password at the nmcli prompt (not in chat).',flush=True)
        if args.require_cpu_ccm:require_cpu_ccm()
        run(['sudo','nmcli','--ask','--wait','45','connection','up',args.profile],capture=False)
        source=select_ipv4(json.loads(run(['ip','-j','address','show','dev',iface]).stdout))
        wired_addresses=json.loads(run(['ip','-j','address','show','dev','eth0']).stdout)
        wired_ips=[a['local'] for i in wired_addresses for a in i.get('addr_info',[]) if a.get('family')=='inet']
        if source in wired_ips or source==laptop:raise RuntimeError('wireless address conflicts')
        link=run(['iw','dev',iface,'link']).stdout
        if 'freq: 5180' not in link:raise RuntimeError('expected the selected 5180 MHz test AP')
        wired_after=json.loads(run(['ip','-j','route','show','dev','eth0']).stdout)
        if wired_before!=wired_after:raise RuntimeError('wired route changed unexpectedly')
        run(['sudo','ip','route','add','table',table,laptop+'/32','dev',iface,'src',source])
        route_added=True
        run(['sudo','ip','rule','add','priority',priority,'from',source+'/32','to',laptop+'/32','lookup',table])
        rule_added=True
        route=run(['ip','route','get',laptop,'from',source]).stdout
        if 'dev '+iface not in route:raise RuntimeError('test source route is not wlan0')
        record={'ready':True,'state_dir':str(state),'profile':args.profile,'wireless_ip':source,
                'wireless_mac':Path('/sys/class/net/wlan0/address').read_text().strip(),
                'frequency_mhz':5180,'laptop':laptop,'source_route':route.strip(),
                'wired_default_preserved':True,'test_rule_priority':priority,
                'boot_id':Path('/proc/sys/kernel/random/boot_id').read_text().strip(),
                'expires_monotonic':time.monotonic()+args.hold_seconds}
        ready.write_text(json.dumps(record,indent=2)+'\n')
        print('\nWIFI TEST READY:',source,'5 GHz. Keep this terminal OPEN.',flush=True)
        print('Temporary route cleanup will be attempted on exit or within '+str(args.hold_seconds)+' seconds.',flush=True)
        deadline=time.monotonic()+args.hold_seconds
        refresh=time.monotonic()
        while time.monotonic()<deadline and not (state/'done').exists():
            if time.monotonic()-refresh>=30:
                run(['sudo','-n','-v'])
                refresh=time.monotonic()
            time.sleep(1)
    finally:
        # Delete only the exact rule/route created here; never flush a table or
        # alter the wired interface/default route, even on setup failure.
        if rule_added:
            run(['sudo','-n','ip','rule','del','priority',priority,'from',source+'/32',
                 'to',laptop+'/32','lookup',table],capture=False,check=False)
        if route_added:
            run(['sudo','-n','ip','route','del','table',table,laptop+'/32','dev',iface,'src',source],capture=False,check=False)
        if ready.exists():
            record=json.loads(ready.read_text())
            if record.get('state_dir')==str(state):
                record['ready']=False;record['temporary_route_cleanup_requested']=True
                ready.write_text(json.dumps(record,indent=2)+'\n')
        print('Setup session ended. Verify temporary-route cleanup in the report. Wired settings unchanged.',flush=True)
        finish_kernel_reader(kernel_log)


if __name__=='__main__':
    try:main()
    except KeyboardInterrupt:print('Interrupted; no automatic retry.')
