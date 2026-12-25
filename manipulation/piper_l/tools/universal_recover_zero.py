#!/usr/bin/env python3
"""Universal safe return-to-zero and empty-jaw preparation from any legal/drooped pose.

Handles:
1. Healthy enabled hold anywhere in workspace (preserves torque, NEVER resets a held arm).
2. Electronic emergency stop (arm_status=1), trajectory/IK/limit controller stops (2/3/4),
   disabled power-on state, or leftover motion_mode=255 (resets cleanly, then enables).
3. Slight gravity droop past soft joint limits (within 5 deg, e.g. J2<0 or J3>0) via gentle
   soft-limit legalization before MoveIt planning.
4. Low-height closed-jaw escape (opens jaws first when near ground/table so objects aren't dragged).
5. Full MoveIt collision-checked path (Go2 body + wrist D435i/mount + registered ground) folding
   arm joints before rotating base J1 back to [0,0,0,0,0,0], executed smoothly via pyAgxArm SDK.
6. Final empty-jaw opening to 95.5 mm at forward zero while keeping all 6 axes enabled.

True hardware faults (driver_fault, joint_fault, active teaching drag, collision fault 7) still
fail closed without blind reset.
"""
import argparse
from collections import deque
from dataclasses import asdict
import fcntl
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from piper_l_task.feedback import SOURCE_IDS, GRIPPER_ID
from piper_l_task.feedback_capture import open_feedback_capture
from piper_l_task.lifecycle import LIMITS, bounded
from piper_l_task.model import PiperLModel
from piper_l_task.near_zero_feedback import NearZeroReference
from piper_l_task.sdk_checked_waypoints import follow as sdk_follow
from piper_l_task.fixed_carry import goal as ready_pose_goal
from piper_l_task.side_observation import registered_support
from piper_l_task.hover_commands import sampled_path
from piper_l_task.cube_gripper import CubeGripper
from tools.monitor_feedback import receive_loop

RECOVERABLE_ARM_STATUS = (0, 1, 2, 3, 4)
DROOP_MARGIN_RAD = math.radians(5.0)
READY_GOAL = tuple(ready_pose_goal(ROOT))


def _check_hardware_recoverable(s):
    if s.driver_fault or s.joint_fault or s.teach_status == 1 or s.arm_status not in RECOVERABLE_ARM_STATUS:
        raise RuntimeError(
            f'硬件或驱动保护状态不可自动清除：arm_status={s.arm_status}, '
            f'ctrl_mode={s.ctrl_mode}, teach_status={s.teach_status}, '
            f'driver_fault={s.driver_fault}, joint_fault={s.joint_fault}'
        )
    for idx, (val, (lo, hi)) in enumerate(zip(s.joints, LIMITS)):
        if not math.isfinite(val) or not (lo - DROOP_MARGIN_RAD <= val <= hi + DROOP_MARGIN_RAD):
            raise ValueError(
                f'J{idx+1} 当前角度 {math.degrees(val):.2f}° 超出安全软限位容差 '
                f'[{math.degrees(lo)-5:.1f}°, {math.degrees(hi)+5:.1f}°]'
            )


def _plan_offline_return_subprocess(start_joints_rad, gripper_width_m, camera_profile, out_dir):
    """Run MoveIt in isolated ROS_DOMAIN_ID=51 to plan a collision-free return to zero."""
    support, _ = registered_support(ROOT)
    gap = min(0.1, max(0.0, float(gripper_width_m)))
    start = [float(v) for v in bounded(start_joints_rad)]
    plan_in = out_dir / 'recover_plan_input.json'
    plan_out = out_dir / 'recover_plan_output.json'
    plan_in.write_text(json.dumps(dict(
        start_joints_rad=start,
        goal_joints_rad=list(READY_GOAL),
        gripper_opening_m=gap,
        support_table=support,
    ), indent=2) + '\n')

    helper_code = """
import json, math, sys
from pathlib import Path
import numpy as np
ROOT = Path(sys.argv[1]).resolve()
sys.path.insert(0, str(ROOT))
from piper_l_task.ros_plan_only import plan_request
from piper_l_task.hover_commands import sampled_path
from piper_l_task.model import PiperLModel
from piper_l_task.carry_return import vertical_path

cfg = json.loads(Path(sys.argv[2]).read_text())
start = cfg['start_joints_rad']
target = cfg['goal_joints_rad']
gap = cfg['gripper_opening_m']
table = cfg['support_table']

candidates = []
if abs(start[0] - target[0]) > math.radians(5.0):
    candidates.append([
        dict(phase='align_arm_at_current_base', joint_target=[start[0], target[1], target[2], target[3], target[4], target[5]]),
        dict(phase='rotate_base_to_ready', joint_target=target),
    ])
candidates.append([dict(phase='direct_to_ready', joint_target=target)])

errors = []
for waypoints in candidates:
    req = dict(
        frame='base_link', tcp_link='tcp_link', synthetic=False,
        start_joints_rad=list(start), gripper_opening_m=gap,
        require_camera_housing=True, require_camera_mount=True,
        table_plane=table, include_trajectories=True, return_to_start=False,
        waypoints=waypoints,
    )
    try:
        res = plan_request(req)
        pts = []
        prev = start
        for st in res['plans']:
            pts += sampled_path(prev, st['positions_rad'])
            prev = pts[-1]
        pts += sampled_path(prev, [target])
        Path(sys.argv[3]).write_text(json.dumps(dict(
            status='OK', waypoints=pts, result=res
        )) + '\\n')
        sys.exit(0)
    except Exception as exc:
        errors.append(repr(exc))

# Fallback if start pose is right next to ground slab: lift 5cm vertically first, then plan
try:
    tcp_cfg = json.loads((ROOT / 'config/tcp_nominal_stock.json').read_text())
    model = PiperLModel(flange_from_tcp=tcp_cfg['flange_from_tcp'])
    lifted = vertical_path(model, start, table['normal'], 0.05)
    if lifted:
        lifted_end = list(lifted[-1])
        req = dict(
            frame='base_link', tcp_link='tcp_link', synthetic=False,
            start_joints_rad=lifted_end, gripper_opening_m=gap,
            require_camera_housing=True, require_camera_mount=True,
            table_plane=table, include_trajectories=True, return_to_start=False,
            waypoints=([
                dict(phase='align_arm_at_current_base', joint_target=[lifted_end[0], target[1], target[2], target[3], target[4], target[5]]),
                dict(phase='rotate_base_to_ready', joint_target=target),
            ] if abs(lifted_end[0] - target[0]) > math.radians(5.0) else [
                dict(phase='direct_to_ready', joint_target=target)
            ]),
        )
        res = plan_request(req)
        pts = sampled_path(start, lifted)
        prev = pts[-1]
        for st in res['plans']:
            pts += sampled_path(prev, st['positions_rad'])
            prev = pts[-1]
        pts += sampled_path(prev, [target])
        Path(sys.argv[3]).write_text(json.dumps(dict(
            status='OK_WITH_VERTICAL_ESCAPE', waypoints=pts, result=res
        )) + '\\n')
        sys.exit(0)
except Exception as exc:
    errors.append('vertical_escape: ' + repr(exc))

raise RuntimeError('MoveIt 通用恢复准备位路径规划未通过：' + ' | '.join(errors))
"""
    with (out_dir / 'moveit_server.log').open('w') as mlog:
        proc = subprocess.Popen(
            ['bash', str(ROOT / 'run_moveit_offline.sh'),
             'tcp_profile:=' + str(ROOT / 'config/tcp_nominal_stock.json'),
             'camera_profile:=' + str(camera_profile.resolve())],
            cwd=ROOT, stdout=mlog, stderr=subprocess.STDOUT, start_new_session=True
        )
        try:
            r = subprocess.run(
                ['/bin/bash', '-c',
                 'source /opt/ros/humble/setup.bash; '
                 'export ROS_DOMAIN_ID=51 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp; '
                 'unset CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE; '
                 'exec /usr/bin/python3 -c "$1" "$2" "$3" "$4"',
                 'universal-recover-plan', helper_code, str(ROOT), str(plan_in), str(plan_out)],
                cwd=ROOT, capture_output=True, text=True, timeout=90
            )
            (out_dir / 'moveit_client.log').write_text(r.stdout + r.stderr)
            if r.returncode != 0:
                raise RuntimeError('通用回零离线防碰撞规划失败：' + (r.stderr or r.stdout)[-1500:])
            data = json.loads(plan_out.read_text())
            return [tuple(p) for p in data['waypoints']]
        finally:
            if proc.poll() is None:
                os.killpg(proc.pid, signal.SIGINT)
                try:
                    proc.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGTERM)
                    proc.wait(timeout=3)


class _RecoverSession:
    """Context manager owning CAN passive capture + pyAgxArm SDK connection."""
    def __init__(self, log_path):
        self.log_path = Path(log_path)
        self.lock = None
        self.stopped = threading.Event()
        self.records = deque(maxlen=20000)
        self.record_lock = threading.Lock()
        self.bus = None
        self.store = None
        self.reader = None
        self.arm = None
        self.effector = None
        self.log_file = None
        self.wrote = False
        self.phase = 'recover_init'
        self.speed_percent = 5
        self.stream_phase = 'return_to_lift'
        self.prepared_sdk_paths = {}
        self.reference = None
        self._last_gripper_ts = -math.inf

    def __enter__(self):
        import can
        from pyAgxArm import create_agx_arm_config, AgxArmFactory, ArmModel
        from piper_l_task.sdk_geometry import configure_tcp

        self.lock = open('/tmp/piper_l_bench_home_can0.lock', 'a')
        fcntl.flock(self.lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        self.log_file = self.log_path.open('a', encoding='utf-8')
        self.bus, self.store = open_feedback_capture(
            can.Bus, interface='socketcan', channel='can0', receive_own_messages=True,
            can_filters=[dict(can_id=i, can_mask=0x7FF, extended=False)
                         for i in SOURCE_IDS + (GRIPPER_ID, 0x150, 0x151, 0x155, 0x156, 0x157, 0x159)]
        )
        self.reader = threading.Thread(
            target=receive_loop, args=(self.bus, self.store, self.stopped, self.records, self.record_lock),
            daemon=True
        )
        self.reader.start()
        cfg = create_agx_arm_config(
            robot=ArmModel.PIPER_L, firmeware_version='v189',
            interface='socketcan', channel='can0', local_loopback=True
        )
        self.arm = AgxArmFactory.create_arm(cfg)
        configure_tcp(self.arm, json.loads((ROOT / 'config/tcp_nominal_stock.json').read_text())['flange_from_tcp'])
        self.arm.set_auto_set_motion_mode_enabled(False)
        self.effector = self.arm.init_effector('agx_gripper')
        self.arm.connect()
        self.arm.set_joint_limits_enabled(True)
        time.sleep(0.4)
        fw = self.arm.get_firmware(timeout=2.0)
        if not fw or fw.get('software_version') != 'S-V1.9-1':
            raise RuntimeError('CAN 固件查询无回复或版本不匹配：' + repr(fw))
        t0 = time.monotonic()
        while time.monotonic() - t0 < 3.0:
            h = self.store.view()[1]
            if h['fault']:
                raise RuntimeError(h['fault'])
            if not h['missing']:
                break
            time.sleep(0.02)
        else:
            raise RuntimeError('CAN 反馈源不完整：' + repr(self.store.view()[1]))
        return self

    def __exit__(self, exc_type, exc, tb):
        if exc is not None and self.wrote and self.arm is not None:
            held = False
            try:
                s = self.store.snapshot()
                if all(s.enabled) and s.arm_status == 0 and (s.ctrl_mode, s.motion_mode) == (1, 1):
                    q_hold = [min(hi, max(lo, v)) for v, (lo, hi) in zip(s.joints, LIMITS)]
                    self.arm.set_speed_percent(1)
                    self.arm.set_motion_mode('j')
                    self.arm.move_j(q_hold)
                    held = True
                    self.emit('UNIVERSAL_RECOVER_ABORT_POSITION_HOLD_SENT', dict(q_deg=[math.degrees(v) for v in q_hold]))
            except Exception:
                pass
            if not held:
                try:
                    self.arm.electronic_emergency_stop()
                    self.emit('FAULT_STOP_CALL_RETURNED_PHYSICAL_STOP_UNVERIFIED', {})
                except Exception:
                    pass
        self.stopped.set()
        if self.reader is not None:
            self.reader.join(0.3)
        if self.arm is not None:
            try:
                self.arm.disconnect()
            except Exception:
                pass
        if self.bus is not None and (self.reader is None or not self.reader.is_alive()):
            self.bus.shutdown()
        self._drain_raw()
        if self.log_file is not None:
            self.log_file.flush()
            self.log_file.close()
        if self.lock is not None:
            self.lock.close()
        return False

    def _drain_raw(self):
        with self.record_lock:
            batch = list(self.records)
            self.records.clear()
        if batch and self.log_file is not None:
            for r in batch:
                self.log_file.write(json.dumps(r) + '\n')

    def clock(self):
        return time.monotonic()

    def sleep(self, dt):
        time.sleep(dt)

    def emit(self, phase, data):
        row = dict(
            monotonic=time.monotonic(),
            phase=phase,
            data=asdict(data) if hasattr(data, 'source_times') else data,
        )
        self._drain_raw()
        self.log_file.write(json.dumps(row) + '\n')
        self.log_file.flush()
        if phase.isupper():
            print(json.dumps(row, ensure_ascii=False), flush=True)

    def read(self, phase='recover'):
        if self.store.fault:
            raise RuntimeError(self.store.fault)
        if self.arm.has_comm_error():
            raise RuntimeError('SDK communication error')
        return self.store.snapshot()

    def gripper_sample(self):
        deadline = time.monotonic() + 0.25
        while True:
            samples, health = self.store.view()
            if health['fault'] or health['stale'] or health['missing']:
                raise RuntimeError('夹爪/CAN反馈不可用：' + str(health))
            sample = samples[GRIPPER_ID]
            if sample.timestamp > self._last_gripper_ts:
                self._last_gripper_ts = sample.timestamp
                return sample
            if time.monotonic() >= deadline:
                return sample
            time.sleep(0.005)

    def call(self, name, *args):
        self.wrote = True
        self.emit('command', dict(api=name, args=args))
        if name == 'set_standby':
            import can
            from pyAgxArm.protocols.can_protocol.drivers.piper.versions.v188.parser import Codec
            from pyAgxArm.protocols.can_protocol.msgs.piper.versions.v188.arm_mode_ctrl import ArmMsgModeCtrlV188
            msg = ArmMsgModeCtrlV188(ctrl_mode=0, move_mode=1, move_spd_rate_ctrl=5, mit_mode=0, residence_time=0, installation_pos=0)
            self.bus.send(can.Message(arbitration_id=0x151, data=Codec().encode_151_mode_ctrl(msg), is_extended_id=False), timeout=0.1)
            return
        return getattr(self.arm, name)(*args)

    def set_can_j_speed(self, speed_pct):
        self.call('set_speed_percent', int(speed_pct))
        self.call('set_motion_mode', 'j')
        sent = self.clock()
        deadline = sent + 2.0
        stable = None
        while self.clock() < deadline:
            s = self.read('wait_can_j')
            _check_hardware_recoverable(s)
            now = self.clock()
            if all(t > sent for t in s.source_times) and s.ctrl_mode == 1 and s.motion_mode == 1:
                if stable is None:
                    stable = now
                elif now - stable >= 0.06:
                    return s
            else:
                stable = None
            self.sleep(0.02)
        raise TimeoutError('控制器未能切换到 CAN/MOVE_J 模式')

    def ensure_enabled_ready(self):
        s = self.read('preflight')
        _check_hardware_recoverable(s)
        self.emit('UNIVERSAL_RECOVER_INITIAL_STATE', dict(
            q_deg=[round(math.degrees(v), 3) for v in s.joints],
            enabled=list(s.enabled), ctrl_mode=s.ctrl_mode,
            arm_status=s.arm_status, motion_mode=s.motion_mode,
            gripper=list(self.gripper_sample().values),
        ))
        # Case 1: Already enabled and healthy in CAN mode -> preserve holding torque (NEVER reset!)
        if all(s.enabled) and s.arm_status == 0 and s.ctrl_mode == 1:
            return self.set_can_j_speed(10)

        # Case 2: Need reset (estop / controller fault 1..4 / ended teach / uninitialized disabled)
        if s.arm_status != 0 or s.ctrl_mode == 2 or not any(s.enabled):
            self.emit('UNIVERSAL_RECOVER_RESETTING_CONTROLLER', dict(arm_status=s.arm_status, ctrl_mode=s.ctrl_mode))
            at = self.clock()
            self.call('reset')
            # Wait ~2.2s for controller reset re-initialization
            deadline = at + 8.0
            while self.clock() < deadline:
                self.sleep(0.05)
                try:
                    s = self.read('reset_wait')
                except Exception:
                    continue
                if self.clock() - at < 2.1:
                    continue
                if s.arm_status == 0 and s.ctrl_mode == 0 and not s.driver_fault and not s.joint_fault:
                    break
            else:
                raise TimeoutError('控制器复位超时，未回到正常待机状态')

        s = self.read('post_reset')
        _check_hardware_recoverable(s)
        if s.ctrl_mode not in (0, 1):
            self.call('set_standby')
            t_sb = self.clock()
            while self.clock() - t_sb < 2.0:
                self.sleep(0.02)
                s = self.read('standby_wait')
                if s.ctrl_mode == 0:
                    break

        self.set_can_j_speed(10)
        # Enable all 6 axes
        en_deadline = self.clock() + 5.0
        last_en = -math.inf
        while self.clock() < en_deadline:
            s = self.read('enable_wait')
            _check_hardware_recoverable(s)
            if all(s.enabled) and (s.ctrl_mode, s.motion_mode) == (1, 1):
                self.sleep(0.2)
                return self.read('enabled_ready')
            if self.clock() - last_en >= 0.4:
                self.call('enable', 255)
                last_en = self.clock()
            self.sleep(0.03)
        raise TimeoutError('六轴使能超时')

    def legalize_soft_limits_if_needed(self, s):
        clamped = tuple(min(hi, max(lo, v)) for v, (lo, hi) in zip(s.joints, LIMITS))
        max_outside = max(abs(a - b) for a, b in zip(s.joints, clamped))
        if max_outside <= 1e-6:
            return s
        self.emit('UNIVERSAL_RECOVER_LEGALIZING_SOFT_LIMITS', dict(
            from_deg=[round(math.degrees(v), 3) for v in s.joints],
            to_deg=[round(math.degrees(v), 3) for v in clamped],
        ))
        self.set_can_j_speed(5)
        self.call('move_j', list(clamped))
        deadline = self.clock() + 6.0
        stable = None
        while self.clock() < deadline:
            self.sleep(0.02)
            s = self.read('legalize_wait')
            _check_hardware_recoverable(s)
            inside = all(lo - 1e-4 <= v <= hi + 1e-4 for v, (lo, hi) in zip(s.joints, LIMITS))
            near = max(abs(a - b) for a, b in zip(s.joints, clamped)) <= math.radians(0.5)
            if inside and near and getattr(s, 'motion_status', 0) in (0, -1):
                if stable is None:
                    stable = self.clock()
                elif self.clock() - stable >= 0.2:
                    return s
            else:
                stable = None
        raise TimeoutError('软限位边界微调超时')

    def open_gripper_to_ready(self, target_m=0.0955):
        outer = self

        class Eff:
            def move_gripper_m(self, **kw):
                outer.wrote = True
                outer.emit('command', dict(api='move_gripper_m', args=kw))
                outer.effector.move_gripper_m(**kw)

        cg = CubeGripper(
            Eff(), self.gripper_sample, lambda: True,
            clock=self.clock, sleep=self.sleep, force_n=1.0, emit=self.emit
        )
        proof = cg.prepare_open_empty(target_m, checked_opening_range=(0.0, 0.105))
        self.emit('UNIVERSAL_RECOVER_GRIPPER_OPENED', proof)
        return proof


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--camera-profile', type=Path, default=ROOT / 'config/go2_camera.json')
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--keep-gripper', action='store_true', help='do not open gripper; keep current jaw width')
    p.add_argument('--execute', action='store_true')
    p.add_argument('--confirm', default='')
    p.add_argument('--motion-session', type=Path)
    a = p.parse_args()

    if a.execute and a.confirm != 'SUPERVISED_PIPER_L_ZERO_HOLD':
        p.error('explicit confirmation SUPERVISED_PIPER_L_ZERO_HOLD required')

    out_dir = a.output.resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    log_jsonl = out_dir / 'universal_recover.jsonl'
    os.environ.setdefault('PIPER_SDK_SPEED_PERCENT', '12')

    def interrupted(*_):
        raise KeyboardInterrupt('operator interrupted universal recovery')
    signal.signal(signal.SIGTERM, interrupted)

    try:
        # Phase 1: Inspect, clear estop / enable if needed, legalize soft limits, low-pose jaw release
        with _RecoverSession(log_jsonl) as sess:
            if not a.execute:
                s = sess.read('readonly')
                _check_hardware_recoverable(s)
                sess.emit('READONLY_RECOVERABLE_STATE_VERIFIED', dict(
                    q_deg=[round(math.degrees(v), 3) for v in s.joints],
                    gripper=list(sess.gripper_sample().values),
                ))
                return 0

            s = sess.ensure_enabled_ready()
            s = sess.legalize_soft_limits_if_needed(s)
            q_start = tuple(min(hi, max(lo, v)) for v, (lo, hi) in zip(s.joints, LIMITS))
            grip_width = sess.gripper_sample().values[1]

            # If TCP is near ground/table (< 13.5 cm above -0.183m floor) and jaws are closed, release object in place first
            tcp_cfg = json.loads((ROOT / 'config/tcp_nominal_stock.json').read_text())
            model = PiperLModel(flange_from_tcp=tcp_cfg['flange_from_tcp'])
            z_tcp = float(model.fk(q_start)[2, 3])
            if not a.keep_gripper and z_tcp < -0.048 and grip_width < 0.085:
                print('检测到机械臂处于桌面低位且夹爪闭合：先原地张开夹爪脱离物体，再安全抬升回零。', flush=True)
                sess.open_gripper_to_ready(0.0955)
                grip_width = sess.gripper_sample().values[1]
                s = sess.read('after_low_release')
                q_start = tuple(min(hi, max(lo, v)) for v, (lo, hi) in zip(s.joints, LIMITS))

            already_ready = max(abs(a - b) for a, b in zip(q_start, READY_GOAL)) <= math.radians(0.5)
            if already_ready:
                if not a.keep_gripper:
                    sess.open_gripper_to_ready(0.0955)
                s_end = sess.read('final_ready_hold')
                sess.emit('HOME_AND_TELEMETRY_HOLD_VERIFIED', s_end)
                sess.emit('FINISHED_LEFT_ENABLED_NO_DISABLE_OR_RESET', dict(stage='universal-recover'))
                return 0

        # Phase 2: Offline MoveIt collision-checked path planning (Go2 body + camera mount + ground)
        print('正在通过 MoveIt 规划避开机身与地面的安全恢复准备位路径...', flush=True)
        waypoints = _plan_offline_return_subprocess(q_start, grip_width, a.camera_profile, out_dir)

        # Phase 3 & 4: Reconnect CAN, verify arm stayed stationary, follow checked path to ready pose, open jaws
        with _RecoverSession(log_jsonl) as sess:
            s = sess.ensure_enabled_ready()
            q_now = tuple(min(hi, max(lo, v)) for v, (lo, hi) in zip(s.joints, LIMITS))
            if max(abs(a_v - b_v) for a_v, b_v in zip(q_now, q_start)) > math.radians(1.0):
                raise RuntimeError('离线规划期间机械臂位置发生变化，停止恢复执行')
            sess.reference = NearZeroReference(s)
            print(f'防碰撞检查通过（共 {len(waypoints)} 个航点），正在平稳移动至正面平衡准备位...', flush=True)
            s_zero = sdk_follow(sess, q_start, waypoints, s, target_then_mode=True)
            if not a.keep_gripper:
                sess.open_gripper_to_ready(0.0955)
            s_end = sess.read('final_ready_hold')
            if not all(s_end.enabled) or (s_end.ctrl_mode, s_end.motion_mode) != (1, 1):
                raise RuntimeError('恢复结束时未保持在 CAN/J 使能状态')
            sess.emit('HOME_AND_TELEMETRY_HOLD_VERIFIED', s_end)
            sess.emit('FINISHED_LEFT_ENABLED_NO_DISABLE_OR_RESET', dict(stage='universal-recover'))
        return 0
    except (Exception, KeyboardInterrupt) as exc:
        with log_jsonl.open('a', encoding='utf-8') as f:
            f.write(json.dumps(dict(monotonic=time.monotonic(), phase='FAILED_NO_AUTOMATIC_RETRY', data=repr(exc))) + '\n')
        print(f'通用回零未完成：{type(exc).__name__}: {exc}', file=sys.stderr, flush=True)
        return 2


if __name__ == '__main__':
    raise SystemExit(main())
