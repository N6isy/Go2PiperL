#!/usr/bin/env python3
"""Preserve calibrated depth/extrinsics; independently check a local table."""
import argparse,copy,hashlib,json,sys,time
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from piper_l_task.height_calibration import read_profile
from piper_l_task.local_table_reference import prepare
from piper_l_task.model import PiperLModel

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--reference-observation',type=Path,required=True)
    p.add_argument('--verification-observation',type=Path,required=True)
    p.add_argument('--base-profile',type=Path,required=True)
    p.add_argument('--measured-tcp-table-mm',type=float,required=True)
    p.add_argument('--output',type=Path,required=True)
    a=p.parse_args();out=a.output.resolve();out.relative_to(ROOT)
    base=a.base_profile.resolve();profile=read_profile(base,ROOT)
    digest=hashlib.sha256(base.read_bytes()).hexdigest()
    tcp=ROOT/'config/tcp_nominal_stock.json';model=PiperLModel(flange_from_tcp=json.loads(tcp.read_text())['flange_from_tcp'])
    samples=[];planes=[];poses=[];sources=[base,tcp,model.urdf,Path(__file__).resolve(),ROOT/'piper_l_task/local_table_reference.py']
    for folder in (a.reference_observation.resolve(),a.verification_observation.resolve()):
        s=json.loads((folder/'sample.json').read_text());r=json.loads((folder/'analysis/report.json').read_text())
        if (not 0<=time.time()-s['camera_stamp_s']<=300
                or r.get('height_calibration_profile',{}).get('sha256')!=digest
                or not r.get('reason','').startswith('live table disagrees with registered plane; do not descend')):
            raise ValueError('fresh matching calibrated plane diagnostic required')
        samples.append(s);planes.append(r['observed_depth_table']);poses.append(model.fk(s['joints_rad']))
        sources.extend(folder/name for name in ('sample.json','metadata.json','rgbd.npz','analysis/report.json'))
    local=prepare(planes,poses,samples,a.measured_tcp_table_mm*.001)
    local.update(created_wall_s=time.time(),boot_id=Path('/proc/sys/kernel/random/boot_id').read_text().strip(),
        source_observations=[str(a.reference_observation.resolve()),str(a.verification_observation.resolve())],
        manual_measurement_source='operator reports current fingertip lowest point to table = '+str(a.measured_tcp_table_mm)+'mm')
    result=copy.deepcopy(profile)
    result['session_table_reference']=local
    result['scope']='original verified near-field depth/axial parameters unchanged; separately measured bounded local table'
    result['source_sha256'].update({str(f.relative_to(ROOT)):hashlib.sha256(f.read_bytes()).hexdigest() for f in sources})
    with out.open('x') as f:json.dump(result,f,indent=2)
    print(json.dumps(dict(output=str(out),session_table_reference=local,depth_extrinsics_changed=False,hardware_control_sent=False)),flush=True)

if __name__=='__main__':main()
