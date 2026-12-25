"""Standard-library bridge for SDK processes without numpy. No actuator I/O."""
import hashlib
from pathlib import Path
import subprocess


def require_report(report,root):
    if report.get('diagnostic_only'):
        raise ValueError('fixed-table diagnostic reports cannot control hardware')
    reference=report.get('height_calibration_profile')
    if not reference:raise ValueError('qualified sensor profile required for live support geometry')
    root=Path(root).resolve();path=(root/reference['file']).resolve();path.relative_to(root)
    if hashlib.sha256(path.read_bytes()).hexdigest()!=reference['sha256']:
        raise ValueError('scene sensor profile changed')
    result=subprocess.run(['/usr/bin/python3',str(root/'tools/check_sensor_geometry.py'),
        '--profile',str(path)],capture_output=True,text=True,timeout=15)
    if result.returncode:
        raise ValueError('sensor qualification rejected before hardware control: '+(result.stdout+result.stderr)[-2500:])
