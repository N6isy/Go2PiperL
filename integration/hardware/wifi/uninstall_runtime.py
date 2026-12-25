#!/usr/bin/env python3
"""Remove only this install's units/profile; run with wired recovery connected."""
import argparse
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
    expected=units(manifest['role'])
    if set(manifest['units'])!=set(expected):raise RuntimeError('manifest differs; inspect manually')
    for name,body in expected.items():
        path=Path('/etc/systemd/system')/name
        if path.exists() and path.read_text()!=body:raise RuntimeError('modified unit; will not delete '+name)
    print(json.dumps({'remove_units':manifest['units'],'remove_prefix':str(PREFIX),
                      'remove_profile_uuid':manifest.get('profile_uuid'),
                      'motion_commands_sent':False},indent=2))
    if not args.apply:return
    if os.geteuid()!=0 or args.confirm!='WIRED_RECOVERY_PRESENT':raise RuntimeError('sudo and WIRED_RECOVERY_PRESENT required')
    def call(argv):return subprocess.run(argv,check=True)
    # Stop every owned unit explicitly so routing cleanup completes before unlink.
    for name in reversed(manifest['units']):
        subprocess.run(['systemctl','stop',name],check=False)
    if manifest['role']=='board':subprocess.run(['systemctl','disable','go2-wireless.target'],check=False)
    if manifest.get('profile_uuid'):call(['nmcli','connection','delete','uuid',manifest['profile_uuid']])
    for name in expected:
        path=Path('/etc/systemd/system')/name
        if path.exists():path.unlink()
    call(['systemctl','daemon-reload'])
    shutil.rmtree(PREFIX)
    print('Owned runtime removed. CPU module remains loaded until reboot; no forced unload.',flush=True)

if __name__=='__main__':main()
