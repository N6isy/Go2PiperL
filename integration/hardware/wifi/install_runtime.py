#!/usr/bin/env python3
"""Install explicit Go2 wireless services. Default: inspect/plan only.

Board installation must use the original wired recovery link. No motion services
are installed or started. Does not replace system kernel modules or defaults.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import platform
import shutil
import subprocess
from routing_lease import validate
from boot_ccm import CPU_SHA,TEST_SHA

PREFIX=Path('/opt/go2-wireless')
PROFILE='go2-trash-5g'
SSID='Xiaomi_2E15'
BSSID='A4:A9:30:B7:4F:49'

def units(role):
    route_name='go2-wireless-'+role+'-routing.service'
    route='''[Unit]
Description=Go2 explicit wireless host routes (no motion)
After=network-online.target
Wants=network-online.target
'''
    if role=='board':route+='Requires=go2-wireless-link.service\nAfter=go2-wireless-link.service\nPartOf=go2-wireless.target\n'
    route+='''[Service]
Type=notify
NotifyAccess=main
TimeoutStartSec=20
TimeoutStopSec=75
ExecStart=/usr/bin/python3 /opt/go2-wireless/routing_lease.py --config /opt/go2-wireless/routing.json --role ROLE --service --apply --confirm STATIC_NETWORK_ONLY
'''.replace('ROLE',role)
    result={route_name:route}
    if role=='board':
        result['go2-wireless-ccm.service']='''[Unit]
Description=Go2 reviewed CPU CCM preparation (no motion)
After=systemd-modules-load.service NetworkManager.service
Wants=NetworkManager.service
[Service]
Type=oneshot
RemainAfterExit=yes
TimeoutStartSec=150
ExecStart=/usr/bin/python3 /opt/go2-wireless/boot_ccm.py
'''
        result['go2-wireless-link.service']='''[Unit]
Description=Go2 managed 5GHz association (no motion)
PartOf=go2-wireless.target
Requires=go2-wireless-ccm.service
After=go2-wireless-ccm.service NetworkManager.service
Wants=NetworkManager.service
[Service]
Type=oneshot
RemainAfterExit=yes
TimeoutStartSec=60
ExecStart=/usr/bin/nmcli --wait 45 connection up go2-trash-5g
'''
        result['go2-wireless-discovery.service']='''[Unit]
Description=Go2 SPDP discovery compatibility (no control DATA)
PartOf=go2-wireless.target
Requires=go2-wireless-board-routing.service
After=go2-wireless-board-routing.service
[Service]
Type=simple
User=lzq
ExecStart=/usr/bin/python3 /opt/go2-wireless/spdp_discovery_relay.py --config /opt/go2-wireless/routing.json --service
Restart=on-failure
RestartSec=5
MemoryMax=96M
'''
        result['go2-wireless.target']='''[Unit]
Description=Go2 wireless communication only (never motion)
Requires=go2-wireless-discovery.service
After=go2-wireless-discovery.service
[Install]
WantedBy=multi-user.target
'''
    return result

def run(args,**kw):return subprocess.run(args,check=True,**kw)

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--role',choices=['board','laptop'],required=True)
    p.add_argument('--config',type=Path,required=True)
    p.add_argument('--modules',type=Path)
    p.add_argument('--apply',action='store_true')
    p.add_argument('--confirm')
    args=p.parse_args()
    c=validate(json.loads(args.config.read_text()))
    planned=units(args.role)
    print(json.dumps({'role':args.role,'units':list(planned),'prefix':str(PREFIX),
                      'motion_commands_sent':False,'apply':args.apply},indent=2),flush=True)
    if not args.apply:return
    if os.geteuid()!=0 or args.confirm!='INSTALL_WIFI_COMPAT':raise RuntimeError('sudo and INSTALL_WIFI_COMPAT required')
    if args.role=='board':
        # Bounded diagnostic evidence before installation; never includes Wi-Fi secrets.
        kernel=subprocess.check_output(['dmesg'],text=True,timeout=10)
        relevant=[line for line in kernel.splitlines() if any(word in line.lower() for word in ('out of memory','oom-kill','killed process','watchdog','soft lockup'))]
        print('KERNEL_MEMORY_WATCHDOG_EVIDENCE:\n'+'\n'.join(relevant[-35:]),flush=True)
    if PREFIX.exists():raise RuntimeError('existing installation: inspect before updating')
    for name in planned:
        if (Path('/etc/systemd/system')/name).exists():raise RuntimeError('unit already exists: '+name)
    modules=[]
    if args.role=='board':
        if platform.release()!='5.10.104-tegra' or args.modules is None:raise RuntimeError('reviewed Tegra build directory required')
        for name,expected in [('aes-ce-ccm.ko',CPU_SHA),('go2_ccm_selftest.ko',TEST_SHA)]:
            path=args.modules/name
            if hashlib.sha256(path.read_bytes()).hexdigest()!=expected:raise RuntimeError('module hash mismatch: '+name)
            modules.append(path)
        existing=subprocess.run(['nmcli','connection','show',PROFILE],stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)
        if existing.returncode==0:raise RuntimeError('managed profile already exists; inspect instead of overwriting')
    PREFIX.mkdir(mode=0o755)
    manifest={'role':args.role,'units':list(planned)}
    (PREFIX/'managed-install.json').write_text(json.dumps(manifest))
    source=Path(__file__).resolve().parent
    for name in ['routing_lease.py','spdp_discovery_relay.py','boot_ccm.py','install_runtime.py','uninstall_runtime.py','update_runtime.py']:
        shutil.copyfile(source/name,PREFIX/name);(PREFIX/name).chmod(0o644)
    (PREFIX/'routing.json').write_text(json.dumps(c,indent=2)+'\n')
    for path in modules:shutil.copyfile(path,PREFIX/path.name)
    if args.role=='board':
        run(['python3',str(PREFIX/'boot_ccm.py')])
        run(['nmcli','connection','add','type','wifi','ifname',c['board_wifi_interface'],'con-name',PROFILE,
             'ssid',SSID,'802-11-wireless.band','a','802-11-wireless.bssid',BSSID,
             '802-11-wireless.powersave','2','wifi-sec.key-mgmt','wpa-psk','wifi-sec.psk-flags','0',
             'ipv4.method','auto','ipv4.never-default','yes','ipv4.ignore-auto-dns','yes',
             'ipv4.route-metric','600','ipv6.method','disabled','connection.autoconnect','no'])
        manifest['profile_uuid']=subprocess.check_output(['nmcli','-g','connection.uuid','connection','show',PROFILE],text=True).strip()
        (PREFIX/'managed-install.json').write_text(json.dumps(manifest))
        print('Enter Wi-Fi password only at the following nmcli prompt.',flush=True)
        run(['nmcli','--ask','--wait','45','connection','up',PROFILE])
        # Capture only to verify persistence; never echo secrets or include them in logs.
        secret=subprocess.check_output(['nmcli','--show-secrets','-g','802-11-wireless-security.psk','connection','show',PROFILE],text=True).strip()
        if not secret or secret=='--':raise RuntimeError('Wi-Fi credential was not saved; boot setup is incomplete')
        del secret
        addresses=json.loads(subprocess.check_output(['ip','-j','address','show','dev',c['board_wifi_interface']]))
        if not any(a.get('local')==c['board_wifi_ip'] for i in addresses for a in i.get('addr_info',[])):
            raise RuntimeError('DHCP address differs from routing.json; update both configurations before startup')
    for name,body in planned.items():(Path('/etc/systemd/system')/name).write_text(body)
    run(['systemctl','daemon-reload'])
    if args.role=='board':run(['systemctl','enable','go2-wireless.target'])
    print('INSTALLED. No movement. Current temporary routing sessions must end before starting managed routing.',flush=True)

if __name__=='__main__':main()
