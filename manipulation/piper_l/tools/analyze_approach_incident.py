#!/usr/bin/env python3
"""Offline incident audit from recorded CAN frames. No robot transport."""
import argparse,collections,hashlib,json,math,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from piper_l_task.feedback import decode

def main():
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('--log',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
 if a.output.exists():raise FileExistsError(a.output)
 rows=[json.loads(l) for l in a.log.read_text().splitlines()];raw=[x for x in rows if x.get('kind')=='can_rx'];stop=next(x for x in raw if x['id']=='150' and x['data']=='0100000000000000' and not x['received']);end=stop['kernel_wall'];motor=[]
 for r in raw:
  if r['id']=='255' and r['kernel_wall']<=end:motor.append(dict(wall=r['kernel_wall'],position_deg=math.degrees(decode(0x255,bytes.fromhex(r['data']))[0]),speed_deg_s=math.degrees(decode(0x255,bytes.fromhex(r['data']))[1]),current_a=decode(0x255,bytes.fromhex(r['data']))[2],raw=r['data']))
 trigger=next(x for x in motor if abs(x['speed_deg_s'])>25);modes=collections.Counter(r['data'] for r in raw if r['id']=='151');status=[r for r in raw if r['id']=='2A1'];after=[r for r in status if r['kernel_wall']>end];normal=[r for r in status if r['kernel_wall']<=end];window=[r for r in motor if end-.1<=r['wall']<=end];j5supply=[decode(0x265,bytes.fromhex(r['data'])) for r in raw if r['id']=='265']
 result=dict(log=str(a.log.resolve()),log_sha256=hashlib.sha256(a.log.read_bytes()).hexdigest(),trigger=trigger,stop_frame=stop,trigger_to_stop_ms=(end-trigger['wall'])*1000,mode_frames=dict(modes),can_error_frames=sum(bool(r['error']) for r in raw),j5_pre_stop_voltage_range_v=[min(v[0] for v in j5supply),max(v[0] for v in j5supply)],last_normal_controller_frame=normal[-1],first_post_stop_controller_frame=after[0] if after else None,last_100ms_position_range_deg=max(r['position_deg'] for r in window)-min(r['position_deg'] for r in window),maximum_pre_stop_reported_speed_deg_s=max(abs(r['speed_deg_s']) for r in motor),motor_series=motor,hardware_control_sent=False,confirmed_cause='Application reported-speed guard -> generic RuntimeError -> no qualified hold branch -> SDK damped emergency stop. Controller emergency state follows transmitted stop.',unresolved='Root of the terminal velocity oscillation requires further firmware/drive or independently constrained measurement; existing position/velocity traces do not prove it is harmless noise.')
 a.output.write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n');print(json.dumps({k:v for k,v in result.items() if k not in ('motor_series','stop_frame','last_normal_controller_frame','first_post_stop_controller_frame')},ensure_ascii=False))
if __name__=='__main__':main()
