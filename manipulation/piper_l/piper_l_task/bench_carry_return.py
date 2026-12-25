"""Execute already-held cube LIFT/CARRY/return/place/release with D1 semantics."""
import math
import json
import subprocess
import time
from pathlib import Path
from .bench_tabletop_hover import BenchTabletopHover
from .bench_home import healthy
from .bench_failure import TrackingDeviation,ReportedSpeedLimitExceeded
from .near_zero_feedback import NearZeroReference
from .lifecycle import bounded
from .trajectory_stream import follow
from .cube_gripper import CubeGripper
from .hold_evidence import HoldEvidence


class PayloadRetentionLost(TrackingDeviation):
    """Stop and hold; never open a possibly unsupported payload automatically."""


def retention_check_required(phase):
    # A payload fault must stop the task, but must not prevent the stop policy
    # reading healthy ARM telemetry to issue/verify a position hold.
    return phase not in ('tracking_stop_feedback','tracking_stop_verify',
        'speed_stop_preflight','speed_stop_verify','moving_speed_stop_preflight','moving_speed_stop_verify','timeout_hold_precheck','timeout_position_hold')


class BenchCarryReturn(BenchTabletopHover):
    payload_retention_active=False
    automatic_follow_required=False
    bowl_mechanical_retention=False
    payload_vision=None

    def _sdk_loaded_stationary_hold(self, s, anchor):
        """Lightweight CAN/mode/enable + controller joint hold check for SDK dwells."""
        healthy(s)
        if not all(s.enabled) or (s.ctrl_mode, s.motion_mode) != (1, 1):
            raise PayloadRetentionLost('SDK loaded stationary hold control/enable fault')
        if max(abs(a-b) for a,b in zip(s.joints, anchor[:6])) > math.radians(1.0):
            raise PayloadRetentionLost('SDK loaded stationary hold controller drift')

    def _wait_for_payload_vision(self, pending, anchor, read_gripper, timeout, failure):
        sdk_loaded = bool(getattr(self, 'use_sdk_checked_waypoints', False))
        hold = None if sdk_loaded else HoldEvidence(
            anchor, goal=anchor.joints, adaptive_velocity=self.speed_percent == 5)
        deadline = self.clock() + timeout
        while pending():
            if self.clock() > deadline:
                raise PayloadRetentionLost(failure)
            s = self.read('payload_vision_hold')
            if sdk_loaded:
                self._sdk_loaded_stationary_hold(s, anchor.joints + anchor.motors)
            else:
                self.check_speed(s, reference_rate_deg_s=0.)
                hold.check(s, self.clock())
            self.check_payload(read_gripper())
            self.sleep(.02)

    def prepare_visual_follow(self, s, read_gripper):
        spec = self.payload_vision
        out = Path(spec['output'])
        log = out.with_suffix('.log')
        ready = out.with_suffix('.ready')
        if out.exists() or ready.exists():
            raise PayloadRetentionLost('payload verifier evidence already exists')
        script = Path(__file__).resolve().parents[1] / 'tools/check_payload_follow.py'
        try:
            with log.open('x') as f:
                self._vision_process = subprocess.Popen(
                    [str(spec['python']), str(script), 'verify', '--reference', str(spec['reference']),
                     '--pose', str(out.with_suffix('.pose.json')), '--output', str(out),
                     '--preload-ready', str(ready)],
                    stdin=subprocess.PIPE, stdout=f, stderr=subprocess.STDOUT)
            proc = self._vision_process
            self._wait_for_payload_vision(lambda: proc.poll() is None and not ready.is_file(),
                s, read_gripper, 60., 'payload model preload timeout before lift; see ' + str(log))
            if proc.poll() is not None or not ready.is_file():
                raise PayloadRetentionLost('payload model preload failed before lift; see ' + str(log))
            self.emit('PAYLOAD_VISION_MODEL_READY_BEFORE_LIFT', dict(log=str(log)))
        except (PayloadRetentionLost, ReportedSpeedLimitExceeded):
            raise
        except Exception as e:
            raise PayloadRetentionLost('payload model preload unavailable: ' + str(e)) from e

    def verify_visual_follow(self, s, read_gripper):
        out = Path(self.payload_vision['output'])
        pose = out.with_suffix('.pose.json')
        log = out.with_suffix('.log')
        proc = self._vision_process
        try:
            if proc.poll() is not None:
                raise PayloadRetentionLost('preloaded payload verifier exited; see ' + str(log))
            with pose.open('x') as f:
                json.dump(dict(joints_rad=list(s.joints), wall_s=time.time()), f)
            proc.stdin.write(b'verify\n')
            proc.stdin.close()
            self._wait_for_payload_vision(lambda: proc.poll() is None, s, read_gripper, 20.,
                'payload visual verification timeout; hold, do not carry; see ' + str(log))
            if not out.is_file():
                raise PayloadRetentionLost('payload image does not verify following; see ' + str(log))
            result = json.loads(out.read_text())
            if proc.returncode != 0 or result.get('object_follow_verified') is not True:
                reason = result.get('reason') or 'payload did not follow lift'
                raise PayloadRetentionLost(f'{reason}; hold, do not carry; see {log}')
            self.emit('AUTOMATIC_OBJECT_FOLLOW_VERIFIED_BEFORE_CARRY', result)
            return self.read('payload_follow_verified')
        except (PayloadRetentionLost, ReportedSpeedLimitExceeded):
            raise
        except Exception as e:
            raise PayloadRetentionLost('visual following unavailable: ' + str(e)) from e

    def check_payload(self,grip):
        if not self.payload_retention_active:
            opening=getattr(self,'released_opening',None)
            if opening is not None and (grip is None or grip.values[0]!='width' or grip.values[3]!=64
                    or not 0<=self.clock()-grip.timestamp<=.3 or abs(grip.values[1]-opening)>.002):
                raise TrackingDeviation('open jaw geometry changed during retreat')
            return
        if grip is None:raise PayloadRetentionLost('missing jaw retention feedback')
        mode,width,force,flags=grip.values
        age=self.clock()-grip.timestamp
        if not 0<=age<=.3:
            raise PayloadRetentionLost(f'夹爪反馈时间异常（{age*1000:.1f} ms，要求 0–300 ms）')
        if mode!='width' or flags!=64 or not all(math.isfinite(v) for v in (width,force)):
            raise PayloadRetentionLost(f'夹爪反馈无效（模式 {mode}，状态 {flags}，开口 {width*1000:.1f} mm，力 {force:.3f} N）')
        if self.bowl_mechanical_retention:
            minimum,maximum=self.bowl_width_bounds
            if not minimum<=width<=maximum:
                raise PayloadRetentionLost(
                    f'碗的夹持开口 {width*1000:.1f} mm 超出 {minimum*1000:.2f}–{maximum*1000:.1f} mm'
                    f'（当前夹持力 {abs(force):.3f} N）')
        elif abs(width-self.held_width)>.0015+1e-9:
            raise PayloadRetentionLost(
                f'夹持开口从 {self.held_width*1000:.1f} mm 变为 {width*1000:.1f} mm'
                f'（允许变化 1.5 mm，当前夹持力 {abs(force):.3f} N）')
        if not .02<=abs(force)<=2.2:
            raise PayloadRetentionLost(
                f'夹持力 {abs(force):.3f} N 超出 0.020–2.200 N 范围（当前开口 {width*1000:.1f} mm）')

    def run_cycle(self, proposal, read_gripper):
        self._vision_process = None
        try:
            return self._run_cycle(proposal, read_gripper)
        finally:
            proc = self._vision_process
            if proc is not None:
                if proc.poll() is None:
                    try:
                        proc.terminate()
                    except ProcessLookupError:
                        pass
                if not proc.stdin.closed:
                    try:
                        proc.stdin.close()
                    except BrokenPipeError:
                        pass
                self._vision_process = None

    def _run_cycle(self,proposal,read_gripper):
        if self.speed_percent not in (1,5):raise ValueError('1% loaded commissioning required')
        phases=('lift','carry') if proposal.get('task_mode')=='carry-held' else ('lift','carry','return_to_lift','replace','open_release','retreat')
        if tuple(s['phase'] for s in proposal['stages'])!=phases:raise ValueError('D1 loaded return phase order required')
        for stage in proposal['stages']:
            dwell=stage.get('hold_seconds',.5)
            if not isinstance(dwell,(int,float)) or not .5<=dwell<=5.:
                raise ValueError('bounded carry dwell required')
        if self.automatic_follow_required and not self.payload_vision:raise ValueError('automatic CARRY requires payload verifier')
        if self.bowl_mechanical_retention and (
                self.automatic_follow_required or proposal.get('task_mode')!='carry-held'
                or proposal.get('target_class') not in ('bowl', 'yellow_cube', 'zucchini')):
            raise ValueError('mechanical retention requires carry-held route')
        if self.bowl_mechanical_retention:
            target_cls = proposal.get('target_class', 'bowl')
            if target_cls == 'bowl':
                from .object_profiles import profiles
                bowl=profiles()['bowl']
                self.bowl_width_bounds=(bowl['gripper_contact_min_width_m'],max(bowl['gripper_contact_max_width_m'],.028))
            elif target_cls == 'zucchini':
                self.bowl_width_bounds=(.007, .062)
            else:
                self.bowl_width_bounds=(.025, .085)
        sdk_mode = bool(getattr(self,'use_sdk_checked_waypoints',False))
        start_tol = math.radians(1.0) if sdk_mode else math.radians(.15)
        if sdk_mode:
            if proposal.get('task_mode')!='carry-held' or not (self.automatic_follow_required or self.bowl_mechanical_retention):
                raise ValueError('loaded SDK requires carry-held mode and payload retention evidence')
            self.emit('LOADED_SDK_ROUTE_SELECTED',dict(backend='sdk_checked_waypoints',
                phases=['lift','carry'],gripper_operation=False,release_permitted=False))
        object_follow_verified=False
        bowl_lift_retention_checked=False
        s=self.read('carry_return_preflight');healthy(s)
        if (not all(s.enabled) or (s.ctrl_mode,s.motion_mode)!=(1,1)
                or max(abs(a-b) for a,b in zip(s.joints,proposal['start_joints_rad']))>start_tol):
            raise ValueError('actual held start differs from checked loaded route')
        self.held_width=proposal['initial_gripper_width_m'];self.payload_retention_active=True
        self.check_payload(read_gripper())
        self.emit('CARRY_KEEP_EXISTING_CLAMP_NO_GRIPPER_COMMAND',dict(width_m=self.held_width))
        self.phase='carry_return_configure';at=self.clock()
        self.call('set_speed_percent',self.speed_percent);self.call('set_motion_mode','j')
        mode_ready=lambda x:(x.ctrl_mode,x.motion_mode)==(1,1)
        s=(self._sdk_wait_stationary(mode_ready,timeout=3.,after=at)
            if getattr(self,'use_sdk_checked_waypoints',False)
            else self.wait(mode_ready,timeout=3.,after=at,anchor=s.joints+s.motors))
        if self.automatic_follow_required:
            self.phase = 'payload_model_preload'
            self.prepare_visual_follow(s, read_gripper)
            s = self.read('payload_vision_ready')
            self.check_payload(read_gripper())
        self.reference=NearZeroReference(s)
        for stage in proposal['stages']:
            name=stage['phase'];self.phase=name
            if name=='carry' and self.automatic_follow_required and not object_follow_verified:
                raise PayloadRetentionLost('object follow not verified; no CARRY target permitted')
            if name=='carry' and self.bowl_mechanical_retention and not bowl_lift_retention_checked:
                raise PayloadRetentionLost('bowl retention not checked after lift')
            if name=='open_release':
                # Replacement must have physically reported arrival at the
                # same originally supported grasp pose before any jaw write.
                if max(abs(a-b) for a,b in zip(s.joints,proposal['start_joints_rad']))>math.radians(.15):
                    raise PayloadRetentionLost('replacement not at original support pose; do not release')
                self.payload_retention_active=False
                anchor=self.read('replacement_hold_anchor');evidence=HoldEvidence(anchor,goal=anchor.joints,adaptive_velocity=self.speed_percent==5)
                outer=self
                class Effector:
                    def move_gripper_m(self,**kw):
                        outer.wrote=True;outer.emit('command',dict(api='move_gripper_m',args=kw));outer.port.move_gripper_m(**kw)
                def guard():
                    snap=self.read('release_arm_hold');return evidence.check(snap,self.clock())
                jaws=CubeGripper(Effector(),read_gripper,guard,clock=self.clock,sleep=self.sleep,force_n=1.,emit=self.emit)
                jaws.open(stage['target_width_m']);self.released_opening=stage['target_width_m']
                self.emit('RELEASE_AT_ORIGINAL_SUPPORT_POSE',dict(force_support_measured=False))
                s=self.read('release_completed')
                continue
            start=bounded(stage['from_joints_rad']);points=[bounded(q) for q in stage['command_joints_rad']]
            if (not points or max(abs(a-b) for a,b in zip(s.joints,start))>start_tol):
                raise TrackingDeviation('actual carry stage start mismatch')
            self.reference=NearZeroReference(s)
            self.stream_phase=stage['phase']
            s=follow(self,start,points,s,target_then_mode=True)
            dwell=.25 if sdk_mode else stage.get('hold_seconds',.5)
            self.phase=name+'_hold';until=self.clock()+dwell;anchor=s.joints+s.motors
            while self.clock()<until:
                s=self.read(self.phase);healthy(s)
                if getattr(self,'use_sdk_checked_waypoints',False):
                    self._sdk_loaded_stationary_hold(s,anchor)
                else:
                    self.check_speed(s,reference_rate_deg_s=0.)
                    if max(abs(a-b) for a,b in zip(s.joints+s.motors,anchor))>math.radians(.25):
                        raise TrackingDeviation('carry hold drift')
                self.check_payload(read_gripper());self.sleep(.02)
            self.emit('CARRY_RETURN_'+name.upper()+'_HELD',s)
            if name=='lift' and self.automatic_follow_required:
                s=self.verify_visual_follow(s,read_gripper);object_follow_verified=True
            if name=='lift' and self.bowl_mechanical_retention:
                self.check_payload(read_gripper())
                bowl_lift_retention_checked=True
                self.emit('BOWL_LIFT_RETENTION_CHECKED',dict(width_m=self.held_width))
        if proposal.get('task_mode')=='carry-held':
            s=self.read('loaded_final_hold');healthy(s)
            if not all(s.enabled) or (s.ctrl_mode,s.motion_mode)!=(1,1):
                raise PayloadRetentionLost('loaded endpoint disabled or left CAN/J mode')
            self.check_payload(read_gripper())
            self.emit('PICK_LIFT_CARRY_HELD',dict(arm_enabled=True,gripper_remains_closed=True,
                mechanical_retention_checked=True,physical_object_follow_verified=object_follow_verified,
                bowl_lift_retention_checked=bowl_lift_retention_checked,
                final_joints_rad=list(s.joints),no_release_sent=True))
            return s
        self.emit('CARRY_RETURN_PLACED_RELEASED_RETREATED',dict(arm_enabled=True,
            mechanical_retention_checked=True,physical_object_follow_verified=object_follow_verified,
            original_grasp_depth_changed=False))
        return s
