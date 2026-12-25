#!/usr/bin/env python3
"""Own an isolated MoveIt lifetime with the stock TCP profile; no CAN or driver."""
import argparse,os,signal,subprocess,json,sys
from pathlib import Path

ROOT=Path(__file__).resolve().parents[1]


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--proposal',required=True,type=Path);p.add_argument('--output',required=True,type=Path)
    p.add_argument('--camera-profile',type=Path)
    p.add_argument('--top-observation',action='store_true',help='plan D1 camera top view, not grasp phases')
    p.add_argument('--pregrasp-only',action='store_true',help='execute only the immediate no-contact pregrasp path')
    a=p.parse_args()
    if a.output.exists():raise FileExistsError(a.output)
    a.output.parent.mkdir(parents=True,exist_ok=True)
    sys.path.insert(0,str(ROOT))
    from piper_l_task.camera_collision import housing
    from piper_l_task.height_calibration import hand_eye_for_report
    hand_eye,_=hand_eye_for_report(json.loads(a.proposal.read_text()),ROOT)
    camera=a.output.with_suffix('.camera.json')
    mount=ROOT/'vendor/camera_mount_registered/mount_collision_hull.stl'
    registration=json.loads((mount.parent/'registration.json').read_text())
    if registration.get('gripper_bounds_max_error_m',1)>.003:raise RuntimeError('registered camera mount alignment not accepted')
    camera.write_text(json.dumps(dict(boxes=[housing(hand_eye['flange_from_camera_optical'])],
        meshes=[dict(name='wrist_camera_mount',parent_frame='link6',mesh_file=str(mount.resolve()),
            fixed_mount_contacts=['link6','flange_link','gripper_base','wrist_d435i_housing'])],
        mount_registration=registration),indent=2)+'\n')
    # Preserve base-mounted collision obstacles during dynamic view planning.
    # Camera housing and mount are still regenerated from current calibration.
    if a.top_observation and a.camera_profile is None:
        raise ValueError('top observation requires source camera collision profile')

    if a.camera_profile is not None:
        source_camera = json.loads(
            a.camera_profile.resolve(strict=True).read_text()
        )
        if not isinstance(source_camera, dict):
            raise ValueError('camera profile must be a JSON object')

        obstacles = source_camera.get('base_obstacles')
        required = source_camera.get('required_base_obstacles', [])
        if (not isinstance(required, list)
            or any(not isinstance(x, str) or not x for x in required)):
            raise ValueError('invalid required_base_obstacles')
        observed_names = (
            [item.get('name') for item in obstacles if isinstance(item, dict)]
            if isinstance(obstacles, list) else []
        )
        is_go2 = (
            a.camera_profile.resolve()
            == (ROOT/'config/go2_camera.json').resolve()
            or any(isinstance(n,str) and n.startswith('go2_') for n in required)
            or any(isinstance(n,str) and n.startswith('go2_') for n in observed_names)
        )
        if is_go2:
            from piper_l_task.go2_segmented_geometry import bound_candidate
            expected,_=bound_candidate(ROOT)
            names=[box['name'] for box in expected]
            if observed_names!=names:
                raise ValueError('Go2 segmented collision geometry missing or changed')
            required=list(dict.fromkeys([*required,*names]))
        if any(name not in observed_names for name in required):
            raise ValueError('required base collision obstacle missing')

        if obstacles is not None:
            if not isinstance(obstacles, list) or not obstacles:
                raise ValueError('base collision obstacles cannot be empty')

            generated = json.loads(camera.read_text())
            # Preserve conservative source camera housing padding (e.g. 0.015m)
            # and canonical float layout when geometry matches so MoveIt daemon
            # model signature stays stable across stages.
            prior_boxes = {
                b.get('name'): b for b in source_camera.get('boxes', [])
                if isinstance(b, dict) and b.get('name')
            }
            import numpy as np
            for idx, box in enumerate(generated.get('boxes', [])):
                prior = prior_boxes.get(box.get('name'))
                if prior is None:
                    continue
                prior_pad = float(prior.get('padding_per_face_m', 0.))
                if prior_pad > float(box.get('padding_per_face_m', 0.)):
                    box['padding_per_face_m'] = prior_pad
                if (np.allclose(box.get('dimensions_m', []), prior.get('dimensions_m', []), atol=1e-9, rtol=0)
                        and box.get('padding_per_face_m') == prior.get('padding_per_face_m')
                        and np.allclose(box.get('flange_from_box', []), prior.get('flange_from_box', []), atol=0.012, rtol=0)):
                    generated['boxes'][idx] = prior
            generated['base_obstacles'] = obstacles
            if required:
                generated['required_base_obstacles'] = required
            camera.write_text(json.dumps(generated, indent=2) + '\n')

    with a.output.with_suffix('.planner.log').open('x') as log:
        proc=subprocess.Popen(['bash',str(ROOT/'run_moveit_offline.sh'),
            'tcp_profile:='+str(ROOT/'config/tcp_nominal_stock.json'),'camera_profile:='+str(camera.resolve())],
            stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        try:
            result=subprocess.run(['/bin/bash','-c',
                'source /opt/ros/humble/setup.bash; export ROS_DOMAIN_ID=51 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp; unset CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE; exec /usr/bin/python3 "$@"',
                'tabletop-plan',str(ROOT/'tools'/('plan_top_observation.py' if a.top_observation else 'plan_tabletop.py')),
                '--proposal',str(a.proposal.resolve()),'--output',str(a.output.resolve()),
                *(['--pregrasp-only'] if a.pregrasp_only and not a.top_observation else [])],
                cwd=ROOT,capture_output=True,text=True,timeout=150)
            a.output.with_suffix('.client.log').write_text(result.stdout+result.stderr)
            print(result.stdout.strip().splitlines()[-1] if result.stdout.strip() else result.stderr[-1500:],flush=True)
            return result.returncode
        finally:
            if proc.poll() is None:
                os.killpg(proc.pid,signal.SIGINT)
                try:proc.wait(timeout=5)
                except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGTERM);proc.wait(timeout=3)


if __name__=='__main__':raise SystemExit(main())
