#!/usr/bin/env python3
"""Update the owned communication runtime using a wired recovery connection."""
import argparse
from datetime import datetime
import json
import os
from pathlib import Path
import shutil
import subprocess
from install_runtime import PREFIX,units

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--apply',action='store_true')
    parser.add_argument('--confirm')
    args=parser.parse_args()
    manifest=json.loads((PREFIX/'managed-install.json').read_text())
    planned=units(manifest['role'])
    if set(manifest['units'])!=set(planned):raise RuntimeError('unexpected installed units; inspect instead of overwriting')
    print(json.dumps({'role':manifest['role'],'update_units':list(planned),'motion_commands_sent':False}),flush=True)
    if not args.apply:return
    if os.geteuid()!=0 or args.confirm!='WIRED_RECOVERY_PRESENT':raise RuntimeError('sudo and wired recovery required')
    backup=Path('/opt/go2-wireless-backups')/datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    backup.mkdir(parents=True)
    source=Path(__file__).resolve().parent
    names=['routing_lease.py','spdp_discovery_relay.py','boot_ccm.py','install_runtime.py','uninstall_runtime.py','update_runtime.py']
    for name in names:
        if not (source/name).is_file():raise RuntimeError('missing staged update: '+name)
    def run(argv):subprocess.run(argv,check=True,timeout=260 if argv[:2]==['systemctl','start'] else 100)
    if manifest['role']=='board':run(['systemctl','stop','go2-wireless.target'])
    else:run(['systemctl','stop','go2-wireless-laptop-routing.service'])
    try:
        for name in names:
            if (PREFIX/name).exists():shutil.copyfile(PREFIX/name,backup/name)
            shutil.copyfile(source/name,PREFIX/name);(PREFIX/name).chmod(0o644)
        for name,body in planned.items():
            path=Path('/etc/systemd/system')/name
            if path.exists():shutil.copyfile(path,backup/name)
            path.write_text(body)
        run(['systemctl','daemon-reload'])
        target='go2-wireless.target' if manifest['role']=='board' else 'go2-wireless-laptop-routing.service'
        if manifest['role']=='board':
            run(['systemctl','reset-failed','go2-wireless-ccm.service','go2-wireless-link.service','go2-wireless-board-routing.service','go2-wireless-discovery.service'])
        run(['systemctl','start',target])
    except BaseException:
        print('Update failed; original files saved at '+str(backup)+'. Wired recovery remains available.',flush=True)
        raise
    print('WIRELESS_RUNTIME_UPDATED backup='+str(backup),flush=True)

if __name__=='__main__':main()
