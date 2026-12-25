#!/usr/bin/env python3
"""Plan an upward retreat from live raw target depth into a calibrated interval."""
import argparse,hashlib,json,math,sys
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from piper_l_task.model import PiperLModel
from piper_l_task.height_calibration import read_profile,refine_hand_eye
from piper_l_task.reobserve import upward_path
from piper_l_task.camera_collision import housing

def main():
 p=argparse.ArgumentParser(description=__doc__)
 for name in ('observation','scene-report','calibration-profile','camera-profile','output'):p.add_argument('--'+name,type=Path,required=True)
 a=p.parse_args();out=a.output.resolve()
 if out.exists():raise FileExistsError(out)
 s=json.loads((a.observation/'sample.json').read_text());m=json.loads((a.observation/'metadata.json').read_text());scene=json.loads(a.scene_report.read_text());profile=read_profile(a.calibration_profile,ROOT)
 if a.scene_report.resolve().parents[1]!=a.observation.resolve() or scene.get('actual_start_joints_rad')!=s['joints_rad']:
  raise ValueError('target report must describe this exact synchronized observation')
 if s.get('kind')!='STATIONARY_TABLETOP_RGBD' or s['max_stationary_range_deg']>.15:raise ValueError('new stationary observation required')
 if m['camera']['serial_number']!=profile['camera_serial']:raise ValueError('camera mismatch')
 ds=[d for d in scene['detections'] if d['class_name']=='yellow_cube' and d['confidence']>=.6]
 if len(ds)!=1:raise ValueError('one observed yellow cube bbox required')
 x0,y0,x1,y1=map(int,ds[0]['bbox_xyxy']);padx=(x1-x0)//5;pady=(y1-y0)//5
 raw=np.load(a.observation/'rgbd.npz')['depth_u16'];roi=raw[y0+pady:y1-pady,x0+padx:x1-padx];valid=roi[roi>0]*m['depth_scale_m']
 if len(valid)<100:raise ValueError('insufficient raw target depth')
 # Current bbox must still correspond to the saved fresh frame: no old image is used for range calculation.
 z=float(np.percentile(valid,5));lo,hi=profile['valid_raw_depth_m']
 if not .18<=z<lo:raise ValueError('upward reobserve only for a just-too-close target')
 tcp_path=ROOT/'config/tcp_nominal_stock.json';model=PiperLModel(flange_from_tcp=json.loads(tcp_path.read_text())['flange_from_tcp'])
 hand=refine_hand_eye(json.loads((ROOT/'config/hand_eye_20261024.json').read_text()),profile)
 F=PiperLModel(flange_from_tcp=np.eye(4)).fk(s['joints_rad']);C=F@np.array(hand['flange_from_camera_optical']);n=np.array(profile['registered_table']['normal'])
 sensitivity=float(-C[:3,2]@n)
 if sensitivity<.8:raise ValueError('downward observation required')
 rise=(lo+.003-z)*profile['depth_multiplier']/sensitivity
 path=upward_path(model,s['joints_rad'],n,rise)
 cam=json.loads(a.camera_profile.read_text());box=housing(hand['flange_from_camera_optical']);box['padding_per_face_m']=.015
 cam['boxes']=[box if b['name']=='wrist_d435i_housing' else b for b in cam['boxes']]
 source=out.with_suffix('.source.json');camera=source.with_suffix('.camera.json');camera.write_text(json.dumps(cam,indent=2))
 source.write_text(json.dumps(dict(operation='UPWARD_REOBSERVE',rise_m=rise,raw_target_p05_m=z,source_report=str(a.scene_report.resolve()),hardware_execution=False),indent=2))
 top=scene['object_geometry']['surface_center_m'];clear=min(float((model.fk(q)[:3,3]-top)@n) for q in [s['joints_rad']]+path)
 if clear<.055:raise ValueError('insufficient no-contact hover clearance')
 files=[a.scene_report.resolve(),(a.observation/'sample.json').resolve(),(a.observation/'metadata.json').resolve(),(a.observation/'rgbd.npz').resolve(),a.calibration_profile.resolve(),tcp_path,ROOT/'piper_l_task/reobserve.py',camera,*[ROOT/x for x in profile['source_sha256']]]
 manifest=dict(kind='TABLETOP_NO_CONTACT_HOVER',operation='UPWARD_REOBSERVE',units='m_rad',execution_mode='timed_stream',source_plan=str(source),source_plan_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),source_hashes={str(f.relative_to(ROOT)):hashlib.sha256(f.read_bytes()).hexdigest() for f in files},command_path_collision_check=str(out.with_suffix('.collision.json')),camera_stamp_s=s['camera_stamp_s'],start_joints_rad=s['joints_rad'],goal_joints_rad=path[-1],command_joints_rad=path,gripper_width_m=s['gripper_width_m'],minimum_tcp_above_cube_m=clear,cube_top_base_m=top,table=profile['registered_table'],end_tcp_base_m=model.fk(path[-1])[:3,3].tolist(),speed_percent=1,gripper_operation=False,hardware_execution=False)
 out.write_text(json.dumps(manifest,indent=2));print(json.dumps(dict(rise_mm=rise*1000,commands=len(path),minimum_clearance_mm=clear*1000)))
if __name__=='__main__':main()
