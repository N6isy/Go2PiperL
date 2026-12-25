#!/usr/bin/env python3
"""Temporarily raise only the receive-buffer ceiling; restore owned value."""
import json
import os
from pathlib import Path
import signal
import time

def main():
    if os.geteuid()!=0:raise RuntimeError('attended sudo required')
    path=Path('/proc/sys/net/core/rmem_max')
    before=int(path.read_text());target=max(before,4194304)
    def stop(*_):raise KeyboardInterrupt
    for sig in (signal.SIGINT,signal.SIGTERM,signal.SIGHUP):signal.signal(sig,stop)
    try:
        if target!=before:path.write_text(str(target))
        print('RECEIVE_BUFFER_TEST_READY '+json.dumps({'before':before,'temporary':target,'seconds':300,'motion_commands_sent':False}),flush=True)
        deadline=time.monotonic()+300
        while time.monotonic()<deadline:time.sleep(.5)
    except KeyboardInterrupt:pass
    finally:
        if target!=before and int(path.read_text())==target:path.write_text(str(before))
        print('RECEIVE_BUFFER_TEST_ENDED current='+path.read_text().strip(),flush=True)

if __name__=='__main__':main()
