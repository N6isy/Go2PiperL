#!/usr/bin/env python3
"""Load the reviewed CPU CCM build before Wi-Fi association; no robot commands."""
import hashlib
from pathlib import Path
import platform
import subprocess
import time

CPU_SHA='cc1b66f183dfcea68fd9470da9b23b9aaf728cd3fd7b19d515fc5b0d3790d9e0'
TEST_SHA='3722dbcfbb91b129c5f613e0ea5a5d6be16be1e62f9eb444c7e96b81d9bba9ac'

def wait_disconnected(interface='wlan0',seconds=120,run=subprocess.run,clock=time.monotonic,sleep=time.sleep):
    deadline=clock()+seconds
    while True:
        result=run(['iw','dev',interface,'link'],text=True,capture_output=True,timeout=5)
        if result.returncode==0:
            if result.stdout.strip()!='Not connected.':
                raise RuntimeError('disconnect Wi-Fi before changing crypto implementation')
            return
        if clock()>=deadline:
            raise RuntimeError('wireless interface did not become ready within the boot deadline: '+result.stderr.strip())
        if result.returncode not in (19,237) and 'No such device' not in result.stderr:
            raise RuntimeError('wireless readiness check failed: '+result.stderr.strip())
        sleep(.5)

def check_cpu():
    entries=[]
    for block in Path('/proc/crypto').read_text().split('\n\n'):
        fields=dict((k.strip(),v.strip()) for k,v in (line.split(':',1) for line in block.splitlines() if ':' in line))
        if fields.get('name')=='ccm(aes)':entries.append(fields)
    winners=sorted(entries,key=lambda e:int(e['priority']),reverse=True)
    if not winners or winners[0].get('driver')!='ccm-aes-ce' or winners[0].get('priority')!='2000':
        raise RuntimeError('reviewed CPU CCM is not selected; Wi-Fi startup refused')

def main():
    if platform.release()!='5.10.104-tegra':raise RuntimeError('kernel changed; rebuild/revalidate before Wi-Fi')
    root=Path(__file__).resolve().parent
    for name,expected in [('aes-ce-ccm.ko',CPU_SHA),('go2_ccm_selftest.ko',TEST_SHA)]:
        if hashlib.sha256((root/name).read_bytes()).hexdigest()!=expected:
            raise RuntimeError('reviewed module hash differs: '+name)
    if not Path('/sys/module/aes_ce_ccm').exists():
        wait_disconnected()
        subprocess.run(['modprobe','aes_ce_cipher'],check=True)
        subprocess.run(['insmod',str(root/'aes-ce-ccm.ko')],check=True)
    check_cpu()
    if Path('/sys/module/go2_ccm_selftest').exists():raise RuntimeError('unexpected self-test module already loaded')
    subprocess.run(['insmod',str(root/'go2_ccm_selftest.ko')],check=True)
    subprocess.run(['rmmod','go2_ccm_selftest'],check=True)
    print('CPU_CCM_READY: reviewed build, RFC3610 encrypt/decrypt/tamper test passed',flush=True)

if __name__=='__main__':main()
