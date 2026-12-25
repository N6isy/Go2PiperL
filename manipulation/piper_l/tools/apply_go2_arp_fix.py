#!/usr/bin/env python3
"""Update only the existing board routing service; no Wi-Fi reinstall or motion."""
import argparse
from datetime import datetime
import hashlib
import os
from pathlib import Path
import subprocess


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--candidate',type=Path,required=True)
    p.add_argument('--old-sha256',required=True);p.add_argument('--new-sha256',required=True)
    a=p.parse_args()
    if os.geteuid()!=0:raise RuntimeError('run in the operator sudo terminal')
    target=Path('/opt/go2-wireless/routing_lease.py')
    before=target.read_bytes();candidate=a.candidate.read_bytes()
    digest=lambda data:hashlib.sha256(data).hexdigest()
    if digest(before)!=a.old_sha256 or digest(candidate)!=a.new_sha256:
        raise RuntimeError('source changed; no service or file was modified')
    compile(candidate,str(target),'exec')
    processes=subprocess.check_output(['ps','-eo','args'],text=True)
    if any('tools/'+name in processes for name in ('run_bench_home.py','run_desktop_task.py')):
        raise RuntimeError('arm executor is running; no network changes made')
    backup=Path('/opt/go2-wireless-backups')/('arp_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    backup.mkdir(parents=True);(backup/'routing_lease.py').write_bytes(before)
    services=['go2-wireless-discovery.service','go2-wireless-board-routing.service']
    run=lambda argv:subprocess.run(argv,check=True,timeout=30)
    run(['systemctl','stop',*services])
    try:
        target.write_bytes(candidate);target.chmod(0o644)
        run(['systemctl','start',*reversed(services)])
    except BaseException:
        target.write_bytes(before);target.chmod(0o644)
        subprocess.run(['systemctl','start',*reversed(services)],timeout=30,check=False)
        raise
    print('ARP_ROUTING_UPDATED backup='+str(backup)+'; no robot commands sent')
    run(['sysctl','net.ipv4.conf.eth0.arp_ignore','net.ipv4.conf.wlan0.arp_ignore'])


if __name__=='__main__':main()
