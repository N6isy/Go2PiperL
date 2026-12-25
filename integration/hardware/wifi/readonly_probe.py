#!/usr/bin/env python3
"""Run on the Go2 EXPANSION board: collect only, never apply network settings.

No sudo, modprobe load, nmcli connect/modify, interface changes or robot APIs.
Output may include network addresses; no Wi-Fi passwords or connection secrets.
"""
import argparse
import json
from pathlib import Path
import platform
import shutil
import subprocess
import sys
from datetime import datetime, timezone


def command(argv):
    if shutil.which(argv[0]) is None:
        return {'available':False,'argv':argv}
    try:
        result=subprocess.run(argv,capture_output=True,text=True,timeout=8)
        return {'available':True,'argv':argv,'returncode':result.returncode,
                'stdout':result.stdout[:24000],'stderr':result.stderr[:4000]}
    except subprocess.TimeoutExpired:
        return {'available':True,'argv':argv,'timed_out':True}


def read(path):
    try:return Path(path).read_text().strip()
    except (OSError,UnicodeError):return None


def usb_devices(root=Path('/sys/bus/usb/devices')):
    devices=[]
    for entry in sorted(root.glob('*')):
        vendor, product=read(entry/'idVendor'), read(entry/'idProduct')
        if vendor and product:
            devices.append({'bus_path':entry.name,'id':vendor+':'+product,
                            'product':read(entry/'product'),'speed_mbps':read(entry/'speed')})
    return devices


def collect():
    probes={
        'module': ['modinfo','mt76x2u'],
        'module_dependencies_DRY_RUN': ['modprobe','-n','-v','mt76x2u'],
        'usb_topology': ['lsusb','-t'],
        'interfaces': ['ip','-brief','address'],
        'routes': ['ip','route','show'],
        'internal_board_route': ['ip','route','get','192.168.123.161'],
        'network_manager': ['nmcli','-t','-f','DEVICE,TYPE,STATE','device','status'],
        'wireless_interfaces': ['iw','dev'],
        'radio_block': ['rfkill','list'],
    }
    commands={name:command(argv) for name,argv in probes.items()}
    firmware=command(['modinfo','-F','firmware','mt76x2u'])
    firmware_files={name:any((Path(root)/name).exists() for root in ('/lib/firmware','/usr/lib/firmware'))
                    for name in firmware.get('stdout','').splitlines() if name}
    wifi=[p.name for p in Path('/sys/class/net').glob('*')
          if (p/'wireless').exists() or (p/'phy80211').exists()]
    devices=usb_devices()
    return {'schema_version':1,'created_utc':datetime.now(timezone.utc).isoformat(),
            'read_only':True,'settings_applied':False,'hardware_motion_sent':False,
            'host':platform.node(),'kernel':platform.release(),'architecture':platform.machine(),
            'os_release':read('/etc/os-release'),'usb_devices':devices,
            'common_mt7612u_id_0e8d_7612_present':any(d['id']=='0e8d:7612' for d in devices),
            'wifi_interfaces':wifi,'firmware_declared':firmware,'firmware_files':firmware_files,
            'commands':commands,'wireless_migration_accepted':False,
            'next_step':'Retain wired recovery. Confirm actual USB alias/driver, AP, distinct IP, internal route, DDS and RGB-D under simultaneous load. Do not unplug based on this report alone.'}


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output',type=Path,help='new JSON path; refuses overwrite')
    args=p.parse_args(argv)
    if args.output and args.output.exists():
        print('Refusing to overwrite existing report',file=sys.stderr);return 1
    report=collect()
    data=json.dumps(report,ensure_ascii=False,indent=2)
    if args.output:
        args.output.parent.mkdir(parents=True,exist_ok=True)
        with args.output.open('x') as stream:stream.write(data+'\n')
    print(data)
    # Absent adapter is an expected pre-plug state, not a repaired/tested card.
    return 0 if report['wifi_interfaces'] else 2


if __name__=='__main__':raise SystemExit(main())
