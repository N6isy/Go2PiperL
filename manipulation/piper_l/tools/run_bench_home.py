#!/usr/bin/env python3
"""Restricted, supervised PiPER-L tabletop preparation or zero-and-hold.

Default is read-only. Does not recalibrate, change controller limits, operate
the gripper, or start any Go2/task process. Success leaves the arm enabled.
"""
import argparse
from collections import deque
from dataclasses import asdict
import fcntl
import hashlib
import json
import math
from pathlib import Path
import signal
import sys
import threading
import time

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from piper_l_task.bench_home import BenchHome, near_home
from piper_l_task.bench_j1_turn import BenchJ1Turn
from piper_l_task.bench_calibration_wrist import BenchCalibrationWrist,CalibrationObservationUnavailable
from piper_l_task.calibration_sweep import calibration_start,POSES
from piper_l_task.bench_teach_recovery import BenchTeachRecovery,observe_recovery_start
from piper_l_task.bench_restart import BenchRestart,restart_start
from piper_l_task.bench_failure import retain_stationary_timeout
from piper_l_task.bench_tabletop_observe import BenchTabletopObserve,observe_start
from piper_l_task.bench_tabletop_hover import BenchTabletopHover
from piper_l_task.bench_tabletop_descent import BenchTabletopDescent
from piper_l_task.bench_cube_approach import BenchCubeApproach
from piper_l_task.bench_protected_grasp import BenchProtectedGrasp,continuous_descent_plan
from piper_l_task.bench_carry_return import BenchCarryReturn,retention_check_required
from tools.prepare_tabletop_descent_manifest import verify as verify_descent_source
from piper_l_task.feedback import FeedbackStore, SOURCE_IDS, GRIPPER_ID
from piper_l_task.feedback_capture import open_feedback_capture
from piper_l_task.watchdog import DeadlineWatchdog
from tools.monitor_feedback import receive_loop
from piper_l_task.bench_failure import stop_tracking_with_position_hold
from piper_l_task.motion_latch import require_motion_latch_clear


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--channel', required=True)
    p.add_argument('--motion-session',type=Path,help='bounded operator CLI session; default incident latch remains unchanged')
    p.add_argument('--require-existing-hold',action='store_true',help='recovery only: forbid reset/enable/standby and fail if holding state is lost')
    p.add_argument('--allow-normal-boot',action='store_true',help='restart-prepare: healthy folded boot or clean electronic stop; one desktop initialization')
    p.add_argument('--restart-resync-evidence',type=Path,help='internal: immediate recognized first-target log; one desktop synchronization')
    p.add_argument('--stage', choices=('prepare','home','incremental','j1-left','cal-pose','cal-view-return','teach-observe','restart-prepare','restart-zero','restart-observe','tabletop-observe','tabletop-hover','tabletop-descent','cube-approach','position-hold-test','speed-hold-injection-test','protected-first-grasp','protected-carry-return'), default='prepare')
    p.add_argument('--hover-plan',type=Path)
    p.add_argument('--descent-plan',type=Path)
    p.add_argument('--cube-plan',type=Path)
    p.add_argument('--grasp-proposal',type=Path)
    p.add_argument('--grasp-collision',type=Path)
    p.add_argument('--grasp-camera',type=Path)
    p.add_argument('--protected-hold-log',type=Path)
    p.add_argument('--payload-vision-reference',type=Path)
    p.add_argument('--payload-vision-python',type=Path)
    p.add_argument('--hover-return',action='store_true')
    p.add_argument('--observe-j5-deg',type=int,choices=(0,15),default=15)
    p.add_argument('--observe-plan',type=Path)
    p.add_argument('--visibility-stop-log',type=Path)
    p.add_argument('--restart-plan',type=Path)
    p.add_argument('--continuous-segments',action='store_true')
    p.add_argument('--commission-manual-first-target',action='store_true',
                   help='folded-start first target then MOVE_J frame, hold and exit; no full recovery')
    p.add_argument('--commission-recovery-stream',action='store_true',
                   help='one checked recovery polyline at20Hz, target then mode, final hold')
    p.add_argument('--commission-timed-stream',action='store_true')
    p.add_argument('--sdk-checked-waypoints',action='store_true',
                   help='EXPERIMENTAL: SDK MOVE_J path-preserving adapter; physical acceptance required')
    p.add_argument('--commission-sdk-native-short',action='store_true')
    p.add_argument('--commission-sdk-native-linear-short',action='store_true')
    p.add_argument('--commission-controlled-stop',action='store_true')
    p.add_argument('--commission-speed-fault-stop',action='store_true')
    p.add_argument('--stream-record',type=Path)
    p.add_argument('--calibration-target-deg',type=int,nargs=2)
    p.add_argument('--expected-calibration-start-deg',type=int,nargs=2)
    p.add_argument('--speed-percent', type=int, choices=(1,2,3,4,5),default=1)
    p.add_argument('--max-steps', type=int, default=1)
    p.add_argument('--execute', action='store_true')
    p.add_argument('--confirm', default='')
    p.add_argument('--output', required=True, type=Path)
    a = p.parse_args()
    if a.restart_resync_evidence and (a.stage!='restart-prepare' or a.allow_normal_boot or a.require_existing_hold):
        p.error('first-target synchronization only applies to restart-prepare, separate from other recovery modes')
    resync_rows=None
    if a.restart_resync_evidence:
        from piper_l_task.restart_signature import first_target_resync_candidate
        resync_rows=[json.loads(line)for line in a.restart_resync_evidence.read_text().splitlines()]
        if not first_target_resync_candidate(resync_rows):p.error('unrecognized first-target failure; no synchronization allowed')
    if a.allow_normal_boot and (a.stage!='restart-prepare' or a.require_existing_hold):
        p.error('--allow-normal-boot only applies to restart-prepare without --require-existing-hold')
    if a.require_existing_hold and not a.stage.startswith('restart-'):
        p.error('--require-existing-hold is restricted to recovery stages')
    latch_path=(a.motion_session.resolve() if a.motion_session else Path(__file__).resolve().parents[1]/'config/cube_approach_incident_hold.json')
    if a.motion_session:
        from piper_l_task.desktop_session import check_file
        check_file(latch_path,Path(__file__).resolve().parents[1],a.stage)
    if a.commission_recovery_stream and (a.stage!='restart-observe' or not a.continuous_segments
                                        or a.commission_manual_first_target):
        p.error('recovery stream requires restart-observe/continuous-segments, separate from first-target test')
    if a.commission_manual_first_target and (a.stage!='restart-observe' or not a.continuous_segments):
        p.error('manual first-target comparison requires restart-observe and continuous-segments')
    if a.commission_sdk_native_short or a.commission_sdk_native_linear_short:
        if (a.commission_sdk_native_short and a.commission_sdk_native_linear_short) or a.stage!='tabletop-hover' or a.hover_return or a.commission_controlled_stop or a.commission_timed_stream or a.commission_speed_fault_stop:
            p.error('native short commissioning requires its own forward hover entry')
        a.commission_timed_stream=True  # Reuse exact existing short-path and collision gates.
    if a.execute and a.commission_sdk_native_linear_short:
        from piper_l_task.sdk_native_linear_short import require_hardware_ready
        require_hardware_ready()  # Fail before any SDK connection/control.
    if a.commission_speed_fault_stop:
        if a.commission_controlled_stop:p.error('one stop commissioning mode at a time')
        a.commission_controlled_stop=True  # Reuse identical bounded-path validation.
    if a.commission_controlled_stop and (a.stage!='tabletop-hover' or a.commission_timed_stream or a.hover_return):p.error('controlled stop test requires its own forward no-contact hover path')
    if a.commission_timed_stream and a.stage!='tabletop-hover':p.error('short stream commissioning uses the no-contact hover entry only')
    if a.sdk_checked_waypoints and a.stage not in ('tabletop-hover','protected-first-grasp','protected-carry-return'):
        p.error('SDK checked-waypoints only permitted for hover, checked first-grasp descent and carry-held lift/carry')
    if a.sdk_checked_waypoints and (a.commission_sdk_native_short or a.commission_sdk_native_linear_short
                                    or a.commission_controlled_stop or a.commission_speed_fault_stop):
        p.error('SDK waypoint pilot and unrelated commissioning modes cannot be combined')
    if a.continuous_segments and a.stage not in ('restart-zero','restart-observe','tabletop-observe'):
        p.error('continuous segments require the reviewed recovery stages')
    if a.channel != 'can0':
        p.error('this commissioned bench entry is restricted to verified can0')
    token = ('SUPERVISED_PIPER_L_NATIVE_LINEAR_SHORT_TEST' if a.commission_sdk_native_linear_short else
             'SUPERVISED_PIPER_L_NATIVE_SHORT_TEST' if a.commission_sdk_native_short else
             'SUPERVISED_PIPER_L_CONTINUOUS_RECOVERY' if a.commission_recovery_stream else
             'SUPERVISED_PIPER_L_MANUAL_FIRST_TARGET_ONLY' if a.commission_manual_first_target else
             'SUPERVISED_PIPER_L_MOVING_J5_HOLD_INJECTION' if a.commission_speed_fault_stop else
             'SUPERVISED_PIPER_L_J5_SPEED_HOLD_INJECTION' if a.stage=='speed-hold-injection-test' else
             'SUPERVISED_PIPER_L_CONTROLLED_STREAM_STOP_TEST' if a.commission_controlled_stop else
             'SUPERVISED_PIPER_L_STREAM_SHORT_TEST' if a.commission_timed_stream else
             'SUPERVISED_PIPER_L_HELD_CUBE_CARRY_RETURN' if a.stage=='protected-carry-return' else
             'SUPERVISED_PROTECTED_PIPER_L_FIRST_GRASP_NO_LIFT' if a.stage=='protected-first-grasp' else
             'SUPERVISED_PIPER_L_POSITION_HOLD_STOP' if a.stage=='position-hold-test' else
             'SUPERVISED_PIPER_L_CUBE_APPROACH_NO_CONTACT' if a.stage=='cube-approach' else
             'SUPERVISED_PIPER_L_TABLETOP_DESCENT_10MM_NO_CONTACT' if a.stage=='tabletop-descent' else
             'SUPERVISED_PIPER_L_TABLETOP_NO_CONTACT' if a.stage=='tabletop-hover' else
             'SUPERVISED_PIPER_L_TABLETOP_OBSERVE' if a.stage=='tabletop-observe' else
             'SUPERVISED_PIPER_L_TEACH_RECOVERY' if a.stage=='teach-observe' else
             'SUPERVISED_PIPER_L_CALIBRATION_VIEW_RETURN' if a.stage=='cal-view-return' else
             'SUPERVISED_PIPER_L_CALIBRATION_WRIST' if a.stage=='cal-pose' else
             'SUPERVISED_PIPER_L_LEFT_90' if a.stage=='j1-left' else 'SUPERVISED_PIPER_L_ZERO_HOLD')
    if a.stage=='cal-pose' and (a.calibration_target_deg is None or tuple(a.calibration_target_deg) not in {(p[0],p[1]) for p in POSES}):
        p.error('fixed calibration waypoint required')
    if a.stage=='cal-view-return' and a.visibility_stop_log is None:
        p.error('reviewed visibility-stop evidence required')
    if a.execute and a.confirm != token:
        p.error('current supervised tabletop authorization required')
    if a.execute and a.stage in ('restart-zero','restart-observe') and a.restart_plan is None:
        p.error('restart-zero requires the matching offline self-collision report')
    if a.execute and a.stage=='tabletop-observe' and a.observe_plan is None:
        p.error('tabletop-observe requires the matching model/table collision report')
    hover=None
    if a.stage=='tabletop-hover':
        if a.hover_plan is None:p.error('reviewed no-contact hover manifest required')
        hover=json.loads(a.hover_plan.read_text())
        if a.commission_sdk_native_linear_short:
            from piper_l_task.sdk_native_linear_short import validate
            validate(hover)
        elif a.commission_sdk_native_short:
            from piper_l_task.sdk_native_short import validate
            validate(hover)
        elif hover.get('commissioning_backend') in ('sdk_native_short','sdk_native_linear_short'):
            p.error('native test manifest requires explicit native short commissioning')
        if a.execute and hover.get('diagnostic_only'):
            p.error('fixed-table diagnostic manifests cannot control hardware')
        if a.motion_session and json.loads(latch_path.read_text())['desktop_operator_session']['purpose']=='return-ready':
            from piper_l_task.return_ready import OPERATION,READY_DEG
            if (hover.get('operation')!=OPERATION or hover.get('recorded_replay') is not False
                    or max(abs(math.degrees(v)-d) for v,d in zip(hover['goal_joints_rad'],READY_DEG))>1e-8):
                p.error('return-ready session only permits the checked empty return to the initial ready pose')
        if a.execute and hover.get('execution_mode')=='timed_stream':
            if a.commission_controlled_stop:
                from piper_l_task.stop_commissioning import validate
                validate(hover)
            if not a.commission_controlled_stop and not a.commission_timed_stream and not a.sdk_checked_waypoints and a.stream_record is None:
                p.error('time-interpolated trajectory backend requires separate short-path hardware commissioning; no motion sent')
            if a.commission_timed_stream:
                from piper_l_task.trajectory_stream import validate_short_commissioning
                if hover.get('operation')=='D1_FRONT_FOLD_STREAM_QUALIFICATION':
                    from piper_l_task.side_observation import validate_front_short
                    validate_front_short(hover)
                else:validate_short_commissioning(hover)
            elif not a.commission_controlled_stop and a.stream_record is not None:
                from piper_l_task.stream_record import verify_for_session
                verify_for_session(a.stream_record,Path(__file__).resolve().parents[1],time.time(),Path('/proc/sys/kernel/random/boot_id').read_text().strip(),a.motion_session)
        elif a.commission_timed_stream:p.error('short test requires a timed-stream manifest')
        root=Path(__file__).resolve().parents[1]
        if (hover.get('kind')!='TABLETOP_NO_CONTACT_HOVER' or hover.get('minimum_tcp_above_cube_m',0)<.055
            or hover.get('gripper_operation') is not False):
            p.error('only a checked no-contact hover manifest accepted')
        for name,digest in hover['source_hashes'].items():
            if hashlib.sha256((root/name).read_bytes()).hexdigest()!=digest:
                p.error('calibration or mount registration changed since planning')
        if hashlib.sha256(Path(hover['source_plan']).read_bytes()).hexdigest()!=hover['source_plan_sha256']:
            p.error('source collision plan changed')
        if a.execute and not a.hover_return and not 0<=time.time()-hover['camera_stamp_s']<=300:
            p.error('target observation older than5min; capture and replan before approach')
        if a.execute:
            checked=json.loads(Path(hover['command_path_collision_check']).read_text())
            if (checked.get('valid') is not True or checked.get('purpose')!='TABLETOP_HOVER_COMMANDS'
                or checked.get('manifest_sha256')!=hashlib.sha256(a.hover_plan.read_bytes()).hexdigest()):
                p.error('actual hover command path lacks its matching collision check')
    if a.execute and a.stage=='tabletop-hover' and hover.get('normal_task_sensor_profile'):
        from piper_l_task.sensor_gate import require_report
        require_report(dict(height_calibration_profile=hover['normal_task_sensor_profile']),
                       Path(__file__).resolve().parents[1])
    grasp=None
    if a.stage in ('protected-first-grasp','protected-carry-return'):
        if any(x is None for x in (a.grasp_proposal,a.grasp_collision,a.grasp_camera,a.protected_hold_log)):p.error('protected grasp requires all current evidence files')
        if a.stage=='protected-carry-return':
            from piper_l_task.carry_session import verify as verify_protected_grasp
        else:
            from piper_l_task.protected_grasp import verify as verify_protected_grasp
        grasp=verify_protected_grasp(a.grasp_proposal,a.grasp_collision,a.grasp_camera,a.protected_hold_log,Path(__file__).resolve().parents[1],time.time(),**({'latch_path':latch_path} if a.motion_session else {}))
        if a.stage=='protected-carry-return':
            if a.sdk_checked_waypoints and grasp.get('task_mode')!='carry-held':
                p.error('loaded SDK route requires current carry-held-only MoveIt proof')
            grant=json.loads(latch_path.read_text()).get('supervised_carry_return_session',{})
            if grant.get('automatic_contact') is True:
                expected=Path(__file__).resolve().parents[1]/grant['visual_reference']
                if (not a.payload_vision_reference or a.payload_vision_reference.resolve()!=expected.resolve()
                        or not a.payload_vision_python or not a.payload_vision_python.is_file()):
                    p.error('automatic carry requires its exact RGB reference and existing vision interpreter')
    cube=None
    if a.stage=='cube-approach':
        if a.cube_plan is None:p.error('checked cube approach manifest required')
        from piper_l_task.cube_approach import verify_manifest
        cube=verify_manifest(a.cube_plan,Path(__file__).resolve().parents[1],time.time())
    descent=None
    if a.stage=='tabletop-descent':
        if a.descent_plan is None:
            p.error('separately reviewed first-descent manifest required')
        descent=json.loads(a.descent_plan.read_text(encoding='utf-8'))
        if (descent.get('kind')!='TABLETOP_FIRST_DESCENT_10MM_SUPERVISED'
            or descent.get('operation')!='FIRST_10MM_NO_CONTACT_DESCENT'
            or descent.get('units')!='m_rad' or descent.get('gripper_operation') is not False
            or descent.get('hardware_execution_permitted') is not False
            or descent.get('authorization')!='SUPERVISED ONLY; RUNNER MUST RECHECK FRESH STATE; NO AUTOMATIC EXECUTION'):
            p.error('only first10mm no-contact descent plan is supported')
        root=Path(__file__).resolve().parents[1]
        src_candidate=Path(descent['source_candidate']).resolve(strict=True)
        src_collision=Path(descent['collision_report']).resolve(strict=True)
        src_camera=Path(descent['camera_profile']).resolve(strict=True)
        if (hashlib.sha256(src_candidate.read_bytes()).hexdigest()!=descent['source_candidate_sha256']
            or hashlib.sha256(src_collision.read_bytes()).hexdigest()!=descent['collision_report_sha256']
            or hashlib.sha256(src_camera.read_bytes()).hexdigest()!=descent['camera_profile_sha256']):
            p.error('descent source/collision/camera hash changed')
        candidate=json.loads(src_candidate.read_text(encoding='utf-8'))
        check=json.loads(src_collision.read_text(encoding='utf-8'))
        candidate['_file']=src_candidate
        verify_descent_source(candidate,check,src_camera)
        candidate.pop('_file')
        for k in ('start_joints_rad','goal_joints_rad','command_joints_rad',
                  'gripper_width_m','camera_stamp_s','actual_descent_m',
                  'min_clearance_tcp_only_m','max_lateral_drift_m',
                  'max_orientation_change_deg'):
            if descent.get(k)!=candidate.get(k):
                p.error('descent reviewed candidate differs from execution manifest: '+k)
        if descent['source_sha256']!=candidate['source_sha256']:
            p.error('descent source hashes changed')
        for name,digest in descent['source_sha256'].items():
            path=(root/name).resolve()
            if not path.is_relative_to(root) or hashlib.sha256(path.read_bytes()).hexdigest()!=digest:
                p.error('descent calibration/geometry input changed: '+name)
        if (not math.isclose(descent['actual_descent_m'],.01,abs_tol=.0008)
            or descent['min_clearance_tcp_only_m'] < .075):
            p.error('descent corridor mismatch')
        # The operator has explicitly confirmed the static scene is unchanged.
        # A fresh CAN/joint/gripper start state and live camera are still mandatory.
    if a.execute and (a.stage=='home' or (a.speed_percent!=1 and (a.speed_percent!=5 or a.stage not in ('tabletop-hover','protected-first-grasp','protected-carry-return')))):
        p.error('only 1% prepare/incremental paths commissioned; direct whole-home execution suspended')
    if a.execute and a.speed_percent==5 and not a.commission_timed_stream and not a.sdk_checked_waypoints:
        from piper_l_task.stream_record import verify_record
        if a.stream_record is None:p.error('5% execution requires a current 5% short-test record')
        verify_record(a.stream_record,Path(__file__).resolve().parents[1],time.time(),Path('/proc/sys/kernel/random/boot_id').read_text().strip(),qualification_only=True,speed_percent=5)
    if a.execute:
        require_motion_latch_clear(latch_path,
                                  stage=a.stage,manual_first_target=a.commission_manual_first_target,
                                  recovery_stream=a.commission_recovery_stream)
    if not 1 <= a.max_steps <= 40 or (a.stage == 'incremental' and a.speed_percent != 1):
        p.error('incremental stage requires speed1; max-steps must be 1..40')
    from importlib.metadata import version
    if version('pyAgxArm') != '1.0.0':
        raise RuntimeError('SDK version changed; review before hardware writes')
    import can
    from pyAgxArm import create_agx_arm_config, AgxArmFactory, ArmModel
    lock = open('/tmp/piper_l_bench_home_can0.lock', 'a')
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    stopped = threading.Event()
    records, record_lock = deque(maxlen=20000), threading.Lock()
    log_lock = threading.Lock()
    arm = bus = reader = watcher = raw_writer = controller = gripper = effector = None
    from piper_l_task.bench_failure import SPEED_STOP_STAGES
    recent_feedback=deque(maxlen=100)
    last_print = 0.
    sent_stop = False
    def interrupted(*_): raise KeyboardInterrupt('operator interrupted bench run')
    signal.signal(signal.SIGTERM, interrupted)

    with a.output.open('x', encoding='utf-8') as log:
        def drain_raw_records():
            # Independent of motion/vision emit cadence. Never drop raw CAN evidence.
            with record_lock:
                batch = list(records)
                records.clear()
            if batch:
                with log_lock:
                    for raw in batch:
                        log.write(json.dumps(raw)+'\n')
                    log.flush()

        def raw_evidence_writer():
            try:
                while not stopped.wait(.05):
                    drain_raw_records()
            except Exception as exc:
                # A real log writer failure remains a latched feedback fault.
                store.fail('raw evidence writer failed: '+repr(exc))

        def emit(phase, data):
            nonlocal last_print
            row = dict(monotonic=time.monotonic(), phase=phase,
                       data=asdict(data) if hasattr(data,'source_times') else data)
            with log_lock:
                log.write(json.dumps(row)+'\n')
                log.flush()
            drain_raw_records()
            streamed_command=(phase=='command' and controller is not None
                and controller.phase in ('trajectory_stream','sdk_checked_waypoints'))
            if not streamed_command and (time.monotonic()-last_print >= 1. or not hasattr(data,'source_times') or phase.isupper()):
                if hasattr(data,'source_times'):
                    row['data'] = dict(q_deg=[round(math.degrees(v),3) for v in data.joints],
                                       enabled=data.enabled, status=data.arm_status,
                                       ctrl=data.ctrl_mode, mode=data.motion_mode,
                                       velocity_deg_s=[round(math.degrees(v),3) for v in data.velocities])
                print(json.dumps(row,ensure_ascii=False), flush=True)
                last_print = time.monotonic()
        try:
            # Complete slow, read-only contact/carry evidence BEFORE opening the
            # SocketCAN feedback socket. Otherwise CPU/file hashing here may
            # accumulate kernel frames while the live receiver is attached.
            # After this boundary the unchanged fresh CAN preflight remains
            # mandatory. This neither relaxes stale-frame limits nor retries
            # movement or a consumed carry authorization.
            prepared_sdk_paths = {}
            bowl_closure_model = None
            if a.execute and a.sdk_checked_waypoints and a.stage in ('protected-first-grasp','protected-carry-return'):
                from piper_l_task.sdk_checked_waypoints import prepare_waypoints
                started = time.monotonic()
                if a.stage == 'protected-first-grasp':
                    descent = continuous_descent_plan(grasp)
                    paths = [('descent',descent['start_joints_rad'],descent['command_joints_rad'])]
                    if grasp.get('target_class')=='bowl':
                        from piper_l_task.model import PiperLModel
                        from piper_l_task.finger_contact_geometry import finger_support_clearance
                        tcp_profile=json.loads((ROOT/'config/tcp_nominal_stock.json').read_text())
                        bowl_closure_model=PiperLModel(flange_from_tcp=tcp_profile['flange_from_tcp'])
                        cube=grasp['cube']
                        finger_support_clearance(bowl_closure_model.fk(descent['goal_joints_rad']),
                                                 0.,cube['normal'],cube['table_offset_m'])
                else:
                    paths = [(s['phase'],s['from_joints_rad'],s['command_joints_rad']) for s in grasp['stages']]
                for phase,start,goals in paths:
                    prepared_sdk_paths[phase] = prepare_waypoints(start,goals,a.speed_percent,phase)
                emit('SDK_PROTECTED_SCHEDULES_PREPARED_NO_CAN', dict(duration_s=time.monotonic()-started,
                    targets={phase:len(path.schedule) for phase,path in prepared_sdk_paths.items()}))
            from piper_l_task.execution_handoff import prepare as prepare_handoff
            carry_grant = prepare_handoff(a.stage,latch_path,emit=emit) if a.execute else None
            bus,store = open_feedback_capture(can.Bus,interface='socketcan', channel=a.channel,
                          receive_own_messages=True,
                          can_filters=[dict(can_id=i,can_mask=0x7FF,extended=False)
                                       for i in SOURCE_IDS+(GRIPPER_ID,0x150,0x151,0x155,0x156,0x157)+
                                       ((0x152,0x153,0x154,0x2A2,0x2A3,0x2A4)
                                        if a.commission_sdk_native_short or a.commission_sdk_native_linear_short else ())])
            wall,mono=store.wall_anchor,store.started
            reader = threading.Thread(target=receive_loop,
                                      args=(bus,store,stopped,records,record_lock), daemon=True)
            reader.start()
            raw_writer = threading.Thread(target=raw_evidence_writer, name='piper-raw-evidence-writer', daemon=True)
            raw_writer.start()
            cfg = create_agx_arm_config(robot=ArmModel.PIPER_L,firmeware_version='v189',
                                       interface='socketcan',channel=a.channel,local_loopback=True)
            arm = AgxArmFactory.create_arm(cfg)
            from piper_l_task.sdk_geometry import configure_tcp
            tcp_offset=configure_tcp(arm,json.loads((ROOT/'config/tcp_nominal_stock.json').read_text())['flange_from_tcp'])
            # Every commissioned policy explicitly sets its motion mode.
            # Keep streaming targets from resending0x151 at every move_j.
            arm.set_auto_set_motion_mode_enabled(False)
            emit('SDK_LOCAL_AUTO_MODE_DISABLED',dict(explicit_mode_required=True,hardware_control_sent=False))
            if a.stage in ('protected-first-grasp','protected-carry-return'):effector=arm.init_effector('agx_gripper')
            arm.connect()
            arm.set_joint_limits_enabled(True)  # Local SDK target validation only.
            time.sleep(.5)
            firmware = arm.get_firmware(timeout=2.)
            emit('FIRMWARE_QUERY', firmware)
            if not firmware:
                emit('CAN_FIRMWARE_QUERY_NO_REPLY',dict(channel=a.channel,feedback_health=store.view()[1],
                    control_sent=False))
                raise RuntimeError('CAN固件查询无回复，不能据此认定固件变化；检查机械臂供电、USB-CAN到机械臂的线束和CAN接口，再运行status。未复位、未使能、未发送运动目标。')
            if firmware.get('software_version') != 'S-V1.9-1' or firmware.get('node_type') != 'Piper_':
                raise RuntimeError('firmware identity differs from verified S-V1.9-1 Piper_: '+repr(firmware))
            while time.monotonic()-mono < 3.:
                health = store.view()[1]
                if health['fault']: raise RuntimeError(health['fault'])
                if not health['missing']: break
                time.sleep(.02)
            s = store.snapshot()
            normal_boot_reset_sent=False
            if resync_rows is not None:
                from piper_l_task.restart_signature import require_resync_start
                require_resync_start(asdict(s),resync_rows,time.monotonic())
                emit('FIRST_TARGET_RESYNC_FRESH_START',s)
            if a.require_existing_hold:
                from tools.recover_home import require_existing_hold
                emit('AUTOMATIC_RETURN_PREFLIGHT',s)
                require_existing_hold(asdict(s))
            gripper=store.view()[0][GRIPPER_ID].values
            if a.allow_normal_boot:
                from piper_l_task.automatic_recovery import normal_boot,stopped_recovery
                width=gripper[1]if gripper[0]=='width'else None
                if s.arm_status==1:stopped_recovery(asdict(s),width)
                elif not any(s.enabled):normal_boot(asdict(s),width)
                else:
                    from tools.recover_home import require_existing_hold
                    require_existing_hold(asdict(s))
                emit('AUTOMATIC_BOOT_OR_HOLD_PREFLIGHT',s)
            start_tol = math.radians(1.0) if a.sdk_checked_waypoints else math.radians(.15)
            if a.stage=='protected-first-grasp':
                if max(abs(x-y) for x,y in zip(s.joints,grasp['start_joints_rad']))>start_tol or gripper is None:raise ValueError('protected grasp actual start changed')
                if abs(store.view()[0][GRIPPER_ID].values[1]-grasp['initial_gripper_width_m'])>.002:raise ValueError('jaw start changed')
            if a.stage in ('tabletop-hover','tabletop-descent','cube-approach'):
                active_plan=cube if a.stage=='cube-approach' else hover if a.stage=='tabletop-hover' else descent
                expected=(hover['goal_joints_rad'] if a.hover_return else hover['start_joints_rad']) if a.stage=='tabletop-hover' else active_plan['start_joints_rad']
                if (len(expected)!=6 or max(abs(x-y) for x,y in zip(s.joints,expected))>start_tol
                    or gripper[0]!='width' or abs(gripper[1]-active_plan['gripper_width_m'])>.002):
                    raise ValueError('actual arm/gripper differs from reviewed no-contact path start')
            if a.execute and a.stage=='tabletop-observe':
                report=json.loads(a.observe_plan.read_text())
                if report.get('execution_mode','incremental_1deg')!=('continuous_segments' if a.continuous_segments else 'incremental_1deg'):
                    raise ValueError('observation execution mode differs from collision report')
                if (report.get('valid') is not True or report.get('purpose')!='TABLETOP_OBSERVE'
                    or report.get('goal_j5_deg')!=a.observe_j5_deg
                    or len(report.get('start_q_deg',[]))!=6
                    or max(abs(math.degrees(v)-d) for v,d in zip(s.joints,report['start_q_deg']))>.15
                    or gripper[0]!='width' or abs(gripper[1]-report.get('gripper_width_m',-1))>.001):
                    raise ValueError('current observation pose/gripper differs from checked path')
            if a.stage.startswith('restart-'):
                if gripper[0]!='width':raise ValueError('width-mode gripper feedback required')
                emit('RESTART_GRIPPER_GEOMETRY',dict(width_m=gripper[1]))
            if a.execute and a.stage in ('restart-zero','restart-observe'):
                report=json.loads(a.restart_plan.read_text())
                expected_mode='continuous_segments' if a.continuous_segments else 'incremental_1deg'
                if report.get('execution_mode','incremental_1deg')!=expected_mode:
                    raise ValueError('recovery execution mode differs from collision proof')
                if (report.get('valid') is not True or report.get('goal_q_deg')!=([90,0,0,0,0,0] if a.stage=='restart-observe' else [0]*6)
                    or len(report.get('start_q_deg',[]))!=6
                    or max(abs(math.degrees(v)-a) for v,a in zip(s.joints,report['start_q_deg']))>.15
                    or abs(gripper[1]-report.get('gripper_width_m',-1))>.001):
                    raise ValueError('current pose/gripper differs from checked restart path; replan before motion')
            if a.stage in ('tabletop-hover','tabletop-descent','cube-approach','position-hold-test','speed-hold-injection-test','protected-first-grasp','protected-carry-return'): pass
            elif a.stage=='tabletop-observe': observe_start(s.joints)
            elif a.stage.startswith('restart-'):
                try:restart_start(s.joints)
                except ValueError as exc:
                    emit('RECOVERY_START_REJECTED_NO_CONTROL_SENT',dict(
                        q_deg=[math.degrees(v) for v in s.joints],reason=str(exc),
                        scope='folded reboot recovery only; not arbitrary-pose return',control_sent=False))
                    raise
            elif a.stage=='teach-observe': observe_recovery_start(s.joints)
            elif a.stage in ('cal-pose','cal-view-return'):
                calibration_start(s.joints)
                if a.stage=='cal-view-return':
                    proof=[json.loads(line) for line in a.visibility_stop_log.read_text().splitlines()]
                    if not any(r.get('phase')=='CALIBRATION_VIEW_PAUSED_LAST_STATIONARY_TARGET_HELD' for r in proof) or any(r.get('phase')=='FAULT_STOP_CALL_RETURNED_PHYSICAL_STOP_UNVERIFIED' for r in proof):
                        raise ValueError('visibility-only stop required, not a controller fault')
                    previous=next(r['data'] for r in reversed(proof) if isinstance(r.get('data'),dict) and 'joints' in r['data'])
                    if max(abs(a-b) for a,b in zip(s.joints+s.motors,tuple(previous['joints'])+tuple(previous['motors'])))>math.radians(.15):
                        raise ValueError('current pose differs from recorded stationary visibility stop')
                if a.expected_calibration_start_deg is not None and max(abs(math.degrees(s.joints[i])-v)
                    for i,v in zip((3,4),a.expected_calibration_start_deg))>.25:
                    raise ValueError('actual calibration start does not match reviewed previous waypoint')
            else: near_home(s.joints)
            emit('INITIAL_FRESH_STATE', s)
            # Public SDK geometry, no movement/enable/parameter frame.
            sdk_flange=arm.fk(list(s.joints))
            sdk_tcp=arm.get_flange2tcp_pose(sdk_flange)
            sdk_flange_roundtrip=arm.get_tcp2flange_pose(sdk_tcp)
            emit('SDK_KINEMATICS_AND_TCP',dict(flange_pose=sdk_flange,tcp_pose=sdk_tcp,
                flange_roundtrip=sdk_flange_roundtrip,tcp_offset=tcp_offset,control_sent=False))
            if not a.execute:
                emit('READONLY_NO_CONTROL_SENT', {})
                return 0
            camera_health = None
            if a.stage in ('tabletop-hover','tabletop-descent','cube-approach','protected-first-grasp','protected-carry-return'):
                from piper_l_task.async_camera_health import AsyncCameraHealth
                camera_health = AsyncCameraHealth()
                camera_health.start()
                if a.stage == 'tabletop-hover' and a.commission_timed_stream:
                    # Initial camera readiness must be established before
                    # entering the real short-stream motion phase.
                    if not camera_health.wait_ready(2.0):
                        raise RuntimeError(
                            '短轨迹执行前相机状态未就绪：'
                            + repr(camera_health.ready()[1])
                        )
                # Nonblocking startup. The trajectory loop checks camera
                # freshness before issuing each new movement target.
                # A missing or stale camera state remains a hard stop.
            watchdog = DeadlineWatchdog(started=time.monotonic(),heartbeat_timeout=1.5,call_timeout=.5)

            class Port:
                def __getattr__(self, name):
                    if name=='native_motion_done':
                        def native_done():
                            watchdog.heartbeat()
                            state=arm.get_arm_status()
                            if state is None or not -.01<=time.time()-state.timestamp<=.3:
                                raise RuntimeError('native SDK completion feedback missing/stale')
                            return state.msg.motion_status==0
                        return native_done
                    if name=='tabletop_view_ready' and a.stage in ('tabletop-hover','tabletop-descent','cube-approach','protected-first-grasp','protected-carry-return'):
                        def tabletop_ready():
                            watchdog.heartbeat()
                            ready, evidence = camera_health.ready()
                            if not ready:
                                emit('CAMERA_HEALTH_UNREADY', evidence)
                            return ready
                        return tabletop_ready
                    if name=='calibration_view_ready' and a.stage=='cal-pose':
                        def view_ready():
                            import urllib.request
                            watchdog.heartbeat()
                            try:
                                with urllib.request.urlopen('http://127.0.0.1:8766/api/status',timeout=.15) as response:
                                    status=json.load(response)
                                return (status['error'] is None and status['frame_age_s'] is not None
                                    and status['frame_age_s']<.2 and status['board']['found'] is True)
                            except Exception:
                                return False
                        return view_ready
                    if name in ('move_l','move_p'):
                        if controller is None or not controller.phase.startswith('sdk_native_'):
                            raise RuntimeError('Cartesian SDK write requires authorized native execution')
                    elif (name not in ('reset','enable','set_speed_percent','set_motion_mode','move_j','set_standby')
                        and not (name=='move_gripper_m' and a.stage in ('protected-first-grasp','protected-carry-return'))):
                        raise AttributeError(name)
                    def call(*args,**kwargs):
                        nonlocal normal_boot_reset_sent
                        if resync_rows is not None and name=='reset':
                            require_resync_start(asdict(store.snapshot()),resync_rows,time.monotonic())
                            if normal_boot_reset_sent:raise RuntimeError('首次目标同步只允许一次复位')
                            normal_boot_reset_sent=True
                        if a.allow_normal_boot and name=='reset':
                            from piper_l_task.automatic_recovery import normal_boot,stopped_recovery
                            current=store.snapshot()
                            validate=stopped_recovery if current.arm_status==1 else normal_boot
                            validate(asdict(current),store.view()[0][GRIPPER_ID].values[1])
                            if normal_boot_reset_sent:raise RuntimeError('上电初始化只允许一次复位，不自动重试')
                            normal_boot_reset_sent=True
                        if a.require_existing_hold and name in ('reset','enable','set_standby'):
                            raise RuntimeError('automatic healthy return forbids reset/enable/standby')
                        watchdog.heartbeat()
                        watchdog.begin(name)
                        try:
                            if name == 'set_standby':
                                # No public standby helper in installed SDK.
                                # Use its pinned official v188/v189 message
                                # codec over the owned CAN socket, bounded send.
                                # No mutation of SDK private mode cache.
                                from pyAgxArm.protocols.can_protocol.drivers.piper.versions.v188.parser import Codec
                                from pyAgxArm.protocols.can_protocol.msgs.piper.versions.v188.arm_mode_ctrl import ArmMsgModeCtrlV188
                                msg = ArmMsgModeCtrlV188(ctrl_mode=0,move_mode=1,
                                                        move_spd_rate_ctrl=a.speed_percent,mit_mode=0,
                                                        residence_time=0,installation_pos=0)
                                data = Codec().encode_151_mode_ctrl(msg)
                                bus.send(can.Message(arbitration_id=0x151,
                                                     data=data,is_extended_id=False),timeout=.1)
                                return
                            if name=='move_gripper_m' and a.stage in ('protected-first-grasp','protected-carry-return'):return effector.move_gripper_m(*args,**kwargs)
                            return getattr(arm,name)(*args,**kwargs)
                        finally: watchdog.end()
                    return call

            def read(phase):
                watchdog.heartbeat()
                if watchdog.fault: raise RuntimeError(watchdog.fault)
                if store.fault: raise RuntimeError(store.fault)
                if arm.has_comm_error(): raise RuntimeError('SDK communication error')
                if a.stage=='protected-carry-return' and controller is not None and retention_check_required(phase):
                    controller.check_payload(store.view()[0].get(GRIPPER_ID))
                if a.stage=='protected-first-grasp' and controller is not None and getattr(controller,'expected_jaw_width',None) is not None:
                    g=store.view()[0].get(GRIPPER_ID)
                    if g is None or g.values[0]!='width' or abs(g.values[1]-controller.expected_jaw_width)>.002:raise RuntimeError('jaw geometry changed during protected descent')
                if a.stage in ('tabletop-hover','tabletop-descent','cube-approach'):
                    grip=store.view()[0].get(GRIPPER_ID)
                    expected_width=(cube if a.stage=='cube-approach' else hover if a.stage=='tabletop-hover' else descent)['gripper_width_m']
                    if grip is None or grip.values[0]!='width' or abs(grip.values[1]-expected_width)>.002:
                        raise RuntimeError('gripper geometry changed during no-contact hover')
                result=store.snapshot();recent_feedback.append(result)
                if resync_rows is not None and phase=='preflight':
                    require_resync_start(asdict(result),resync_rows,time.monotonic())
                elif (a.allow_normal_boot and not normal_boot_reset_sent and result.arm_status==1
                      and phase in ('preflight','normal_boot_stationary_preflight')):
                    from piper_l_task.automatic_recovery import stopped_recovery
                    stopped_recovery(asdict(result),store.view()[0][GRIPPER_ID].values[1])
                elif a.allow_normal_boot or resync_rows is not None:
                    from piper_l_task.automatic_recovery import preparation_healthy
                    preparation_healthy(result,reset_wait=(a.stage=='restart-prepare'
                        and phase=='reset' and controller is not None
                        and controller.reset_wait_active))
                if a.require_existing_hold:
                    # During motion nonzero speed is expected; holding enable,
                    # mode and error state must remain continuously healthy.
                    require_existing_hold(asdict(result))
                return result

            def watch():
                while not stopped.wait(.02):
                    fault = watchdog.poll()
                    if fault: store.fail(fault)
                    # Reset reinitialization has a bounded wait in BenchHome;
                    # normal phases fail fast if even one required source stops.
                    if controller is not None and controller.phase != 'reset':
                        h = store.view()[1]
                        if h['missing'] or h['stale']:
                            store.fail('per-source feedback timeout: '+str(h))
                        elif a.commission_speed_fault_stop or a.stage in SPEED_STOP_STAGES:
                            # Stream execution reads at20Hz. Fault review needs
                            # an independent50Hz window, not waypoint-call cadence.
                            try:recent_feedback.append(store.snapshot())
                            except ValueError:pass  # Existing source watchdog owns stale-data handling.

            policy = (BenchCarryReturn if a.stage=='protected-carry-return' else BenchProtectedGrasp if a.stage=='protected-first-grasp' else BenchTabletopHover if a.stage in ('position-hold-test','speed-hold-injection-test') else BenchCubeApproach if a.stage=='cube-approach' else BenchTabletopDescent if a.stage=='tabletop-descent' else BenchTabletopHover if a.stage=='tabletop-hover' else BenchTabletopObserve if a.stage=='tabletop-observe' else BenchRestart if a.stage.startswith('restart-') else BenchTeachRecovery if a.stage=='teach-observe' else
                      BenchCalibrationWrist if a.stage in ('cal-pose','cal-view-return') else BenchJ1Turn if a.stage == 'j1-left' else BenchHome)
            controller = policy(Port(),read,clock=time.monotonic,sleep=time.sleep,emit=emit,
                                   speed_percent=a.speed_percent)
            controller.commission_controlled_stop=a.commission_controlled_stop
            controller.use_sdk_checked_waypoints=a.sdk_checked_waypoints
            controller.prepared_sdk_paths=prepared_sdk_paths
            controller.bowl_closure_model=bowl_closure_model
            # Pause sending NEW joint targets for at most 250ms of camera
            # unavailability; CAN, path, encoder, payload checks still run.
            # Apply to both contact and subsequent held-object carry streams.
            # Persistent loss still aborts using the original stop policy.
            controller.allow_transient_view_pause = (
                a.stage in ('tabletop-hover', 'protected-first-grasp', 'protected-carry-return')
            )
            controller.commission_speed_fault_stop=a.commission_speed_fault_stop
            watcher = threading.Thread(target=watch,daemon=True)
            watcher.start()
            if a.commission_sdk_native_linear_short:
                from piper_l_task.sdk_native_linear_short import run as native_linear_short
                native_linear_short(controller,hover)
            elif a.commission_sdk_native_short:
                from piper_l_task.sdk_native_short import run as native_short
                native_short(controller,hover)
            elif a.stage=='speed-hold-injection-test':
                from piper_l_task.speed_hold_commissioning import run as commission_speed_hold
                controller.call('set_speed_percent',1)
                controller.call('set_motion_mode','j')
                commission_speed_hold(controller,.533)
            elif a.stage=='protected-carry-return':
                grant=carry_grant
                controller.bowl_mechanical_retention=grant.get('bowl_mechanical_retention') is True
                if grant.get('automatic_contact') is True:
                    controller.automatic_follow_required=True
                    controller.payload_vision=dict(reference=a.payload_vision_reference.resolve(),
                        python=a.payload_vision_python.resolve(),output=a.output.with_suffix('.payload_follow.json'))
                controller.run_cycle(grasp,lambda:store.view()[0][GRIPPER_ID])
            elif a.stage=='protected-first-grasp':
                controller.first_contact(grasp,lambda:store.view()[0][GRIPPER_ID])
            elif a.stage=='position-hold-test':
                from piper_l_task.bench_failure import TrackingDeviation
                initial=read('position_hold_test_preflight')
                if not all(initial.enabled) or (initial.ctrl_mode,initial.arm_status,initial.motion_mode)!=(1,0,1):raise ValueError('healthy enabled CAN/J required')
                if max(abs(v) for v in initial.velocities)>math.radians(25):raise ValueError('quiet position-hold test only')
                controller.wrote=True
                if not stop_tracking_with_position_hold(TrackingDeviation('protected stationary hold test'),read,Port(),clock=time.monotonic,sleep=time.sleep,emit=emit):raise RuntimeError('position hold test did not verify')
                emit('POSITION_HOLD_TRANSPORT_VERIFIED_NOT_SPEED_FAULT_CERTIFIED',read('position_hold_test_end'))
            elif a.stage=='tabletop-hover': controller.hover(hover,reverse=a.hover_return)
            elif a.stage=='tabletop-descent': controller.descend(descent)
            elif a.stage=='cube-approach': controller.approach(cube)
            elif a.stage=='tabletop-observe': controller.observe(a.observe_j5_deg,continuous=a.continuous_segments)
            elif a.stage in ('prepare','restart-prepare'):
                if resync_rows is not None:controller.prepare(resync=True)
                elif a.allow_normal_boot:controller.prepare_normal_boot(gripper[1])
                else:controller.prepare()
            elif a.stage=='restart-zero':
                if a.continuous_segments:controller.recover_segments()
                else:controller.incremental_zero(max_steps=controller.step_limit)
            elif a.stage=='restart-observe':
                if a.commission_recovery_stream:controller.recover_stream()
                elif a.continuous_segments:controller.recover_segments(observation=True,
                    manual_first_target_only=a.commission_manual_first_target)
                else:controller.recover_observation()
            elif a.stage == 'home': controller.home_and_hold()
            elif a.stage == 'j1-left': controller.turn_left()
            elif a.stage == 'cal-pose': controller.move_to(*a.calibration_target_deg)
            elif a.stage == 'cal-view-return': controller.return_from_occlusion()
            elif a.stage == 'teach-observe': controller.recover_observe()
            else: controller.incremental_zero(max_steps=a.max_steps)
            if a.commission_controlled_stop:
                emit('COMMISSION_STOP_NOT_TRIGGERED_ENDPOINT_HELD',dict(test_passed=False))
                return 2
            emit('FINISHED_LEFT_ENABLED_NO_DISABLE_OR_RESET', dict(stage=a.stage))
            return 0
        except BaseException as exc:
            held=False
            injection_verified=False
            # Preserve the actual protection code and position BEFORE fallback
            # stop mutates controller state. Evidence only; no control or hold
            # claim. Enable flags alone never establish holding torque.
            if controller is not None and controller.wrote:
                try:
                    emit('ABORT_FEEDBACK_BEFORE_STOP',dict(failed_phase=controller.phase,
                        reason=repr(exc),snapshot=asdict(store.snapshot()),holding_verified=False))
                except Exception as evidence_error:
                    emit('ABORT_FEEDBACK_UNAVAILABLE',repr(evidence_error))
            # Ordinary stationary deadlines retain position if fresh feedback
            # verifies it. Faults/unknown motion still require a bounded stop;
            # damping removes holding torque and requires physical support.
            if controller is not None and controller.wrote and not sent_stop and not isinstance(exc,CalibrationObservationUnavailable):
                sent_stop = True
                try:
                    held=False
                    from piper_l_task.bench_failure import InjectedJ5SpeedFault
                    if a.stage in SPEED_STOP_STAGES or a.commission_speed_fault_stop:
                        from piper_l_task.bench_failure import protected_speed_position_hold
                        history=list(recent_feedback)
                        if isinstance(exc,InjectedJ5SpeedFault):
                            from dataclasses import replace
                            actual=history[-1]
                            history[-1]=replace(actual,velocities=actual.velocities[:4]+(.533,)+actual.velocities[5:])
                            emit('SOFTWARE_ONLY_J5_SPEED_FAULT_INJECTED',dict(actual_velocities=actual.velocities,injected_j5_rad_s=.533,hardware_overspeed_induced=False,raw_feedback_modified=False))
                        if isinstance(exc,InjectedJ5SpeedFault):
                            from piper_l_task.bench_failure import stop_injected_speed_fault
                            held,injection_verified=stop_injected_speed_fault(exc,history,read,Port(),clock=time.monotonic,sleep=time.sleep,emit=emit,target_from_snapshot=getattr(controller,'holding_target',None))
                        else:
                            held=protected_speed_position_hold(exc,history,read,Port(),clock=time.monotonic,sleep=time.sleep,emit=emit,target_from_snapshot=getattr(controller,'holding_target',None))
                    if not held and a.stage in SPEED_STOP_STAGES and not isinstance(exc,InjectedJ5SpeedFault):
                        from piper_l_task.bench_failure import stop_moving_speed_event
                        held=stop_moving_speed_event(exc,list(recent_feedback),read,Port(),clock=time.monotonic,
                            sleep=time.sleep,emit=emit,target_from_snapshot=getattr(controller,'holding_target',None))
                    if not held:held=stop_tracking_with_position_hold(exc,read,Port(),clock=time.monotonic,
                        sleep=time.sleep,emit=emit,target_from_snapshot=getattr(controller,'holding_target',None))
                    if not held:
                        held=retain_stationary_timeout(exc,read,Port(),clock=time.monotonic,
                            sleep=time.sleep,emit=emit,target_from_snapshot=getattr(controller,'holding_target',None),
                            quantized_sdk_endpoint=(a.stage=='tabletop-hover' and a.sdk_checked_waypoints))
                    if not held:
                        print('故障停止：即将发送阻尼停止，可能下垂，需要防坠支撑。',flush=True)
                        arm.electronic_emergency_stop()
                        emit('FAULT_STOP_CALL_RETURNED_PHYSICAL_STOP_UNVERIFIED', {})
                except Exception as stop_error:
                    emit('FAULT_STOP_DELIVERY_UNCONFIRMED', repr(stop_error))
            from piper_l_task.bench_failure import RequestedTrajectoryStop
            from piper_l_task.bench_failure import InjectedJ5SpeedFault
            if a.commission_speed_fault_stop and isinstance(exc,InjectedJ5SpeedFault) and held:
                if not injection_verified:
                    emit('J5_INJECTION_INCONCLUSIVE_NORMAL_POSITION_HOLD_VERIFIED',dict(test_passed=False))
                    return 2
                emit('MOVING_J5_INJECTION_STOP_HELD_NOT_REAL_OVERSPEED_CERTIFIED',dict(arm_enabled=True,gripper_operation=False,grasp_authorized=False))
                return 0
            if a.commission_controlled_stop and isinstance(exc,RequestedTrajectoryStop) and held:
                emit('CONTROLLED_STREAM_STOP_HELD_NOT_SPEED_FAULT_CERTIFIED',dict(
                    arm_enabled=True,gripper_operation=False,grasp_authorized=False,
                    scope='requested stop during a bounded no-contact descent only'))
                return 0
            if isinstance(exc,CalibrationObservationUnavailable):
                emit('TABLETOP_DESCENT_VIEW_PAUSED_LAST_STATIONARY_TARGET_HELD' if a.stage=='tabletop-descent'
                    else 'TABLETOP_VIEW_PAUSED_LAST_STATIONARY_TARGET_HELD' if a.stage=='tabletop-hover'
                    else 'CALIBRATION_VIEW_PAUSED_LAST_STATIONARY_TARGET_HELD',{})
            emit('FAILED_NO_AUTOMATIC_RETRY', repr(exc))
            return 2
        finally:
            stopped.set()
            for thread in (reader,watcher,raw_writer):
                if thread is not None: thread.join(.5)
            if arm is not None: arm.disconnect()
            if bus is not None and (reader is None or not reader.is_alive()): bus.shutdown()
            drain_raw_records()
            with log_lock:
                log.flush()
            lock.close()


if __name__ == '__main__':
    raise SystemExit(main())
