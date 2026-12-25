#!/usr/bin/env python3
"""Dedicated empty-arm demonstration. Default is PLAN ONLY, never Pick/Drop.

Run inside the active board container. Joint5 is preserved exactly in every
native segment; Joint6 receives no gripper action. The native controller still
transmits all seven joint targets, preserving its existing gripper setpoint.
"""
import argparse
import copy
import math
import signal
import socket
import struct
import subprocess
import threading
import time


class RawFeedbackMonitor:
    """Passive DDS feedback, independent of republished ROS joint-state stamps.

    The existing isolated gateway is started in feedback-only mode. It creates
    no command publisher and never opens the arm serial port. An ephemeral
    loopback socket avoids sharing/stealing the control stack's feedback port.
    """
    packet = struct.Struct('<IHHQIIII7d')

    def __init__(self, gateway, interface, domain, max_age=1.0):
        self.max_age = max_age
        self.last_seen = None
        self.last_sequence = None
        self.samples = 0
        self.error = None
        self.lock = threading.Lock()
        self.closing = threading.Event()
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(('127.0.0.1', 0))
        self.sock.settimeout(.2)
        self.process = None
        self.thread = None
        try:
            self.process = subprocess.Popen(
                [str(gateway), '--domain', str(domain), '--interface', interface,
                 '--direction', 'feedback', '--feedback-port', str(self.sock.getsockname()[1])],
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            self.thread = threading.Thread(target=self._receive, daemon=True)
            self.thread.start()
        except BaseException:
            self.close()
            raise

    @classmethod
    def decode(cls, data):
        if len(data) != cls.packet.size:
            return None
        values = cls.packet.unpack(data)
        if values[:3] != (0x44314350, 2, 2):
            return None
        if not all(math.isfinite(v) and abs(v) <= 360. for v in values[-7:]):
            return None
        return values[3]

    def record(self, data, now):
        sequence = self.decode(data)
        if sequence is None:
            return
        with self.lock:
            if self.last_sequence is not None and sequence <= self.last_sequence:
                return
            self.last_sequence = sequence
            self.last_seen = now
            self.samples += 1

    def _receive(self):
        while not self.closing.is_set():
            try:
                data, source = self.sock.recvfrom(4096)
                if source[0] == '127.0.0.1':
                    self.record(data, time.monotonic())
            except socket.timeout:
                continue
            except OSError as error:
                if not self.closing.is_set():
                    self.error = str(error)
                return

    def require_fresh(self, now=None):
        now = time.monotonic() if now is None else now
        with self.lock:
            ready = (self.samples >= 3 and self.last_seen is not None and
                     0. <= now - self.last_seen <= self.max_age)
        if self.error or self.process.poll() is not None or not ready:
            raise RuntimeError('D1 raw feedback unavailable/stale; republished ROS joint '
                               'states are not proof of arm connectivity; no new segment permitted')

    def wait_ready(self, timeout=8.):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if self.error or self.process.poll() is not None:
                break
            try:
                self.require_fresh()
                return
            except RuntimeError:
                self.closing.wait(.05)
        self.require_fresh()

    def close(self):
        self.closing.set()
        if self.process is not None and self.process.poll() is None:
            try:
                self.process.send_signal(signal.SIGINT)
                self.process.wait(timeout=2)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait(timeout=2)
        if self.thread is not None:
            self.thread.join(timeout=1)
        self.sock.close()


def gesture_target(current, gesture, side_reach_profile='verified'):
    if gesture not in ('front', 'left', 'right'):
        raise ValueError('unknown gesture')
    if len(current) != 6 or not all(math.isfinite(v) for v in current):
        raise ValueError('invalid six-joint feedback')
    if side_reach_profile not in ('verified', 'compact', 'side-facing', 'ground-facing'):
        raise ValueError('unknown side reach profile')
    if side_reach_profile in ('side-facing', 'ground-facing') and gesture != 'right':
        raise ValueError('side/ground-facing candidate is right-only')
    if gesture == 'front' and side_reach_profile != 'verified':
        raise ValueError('compact profile is side-only')
    # Compact is an EMPTY-demo candidate, not a repair of the base actuator.
    side_yaw = 25. if side_reach_profile != 'verified' else 60.
    yaw = {'front': 0., 'right': side_yaw, 'left': -side_yaw}[gesture]
    roll = -10. if gesture == 'left' else 10.
    return [math.radians(v) for v in (yaw, -10., 30., roll, 15.)] + [current[5]]


def base_yaw_probe_target(current):
    """Diagnostic only: positive 10deg relative motion, preserve Joint1..5."""
    if len(current) != 6 or not all(math.isfinite(v) for v in current):
        raise ValueError('invalid six-joint feedback')
    target = list(current)
    target[0] += math.radians(10.)
    return target


def base_yaw_probe_sequence(current, target_degrees=None):
    """Explicit positive-base diagnostic; absolute targets never exceed 60deg."""
    target=base_yaw_probe_target(current)
    if target_degrees is not None:
        if not math.isfinite(target_degrees) or not 0 < target_degrees <= 60:
            raise ValueError('base diagnostic absolute target must be in (0,60] deg')
        target[0]=math.radians(target_degrees)
        if target[0] <= current[0]:
            raise ValueError('base diagnostic requires a positive outbound rotation')
    return [('base_yaw_probe_%02d'%index,q) for index,q in enumerate(
        interpolation(current,target,step=math.radians(10.))[1:],1)]


def base_yaw_return_target(current):
    """Explicit one-way return from the diagnosed positive-base range."""
    if len(current)!=6 or not all(math.isfinite(v) for v in current):
        raise ValueError('invalid six-joint feedback')
    if not 0 <= current[0] <= math.radians(60.):
        raise ValueError('base-only return requires a measured base in [0,60] deg')
    target=list(current)
    target[0]=0.
    if not fold_ready(target):
        raise ValueError('base-only return requires other joints already folded')
    return target


def gesture_sequence(current, gesture, front_reach_profile='verified', side_reach_profile='verified'):
    if front_reach_profile not in ('verified', 'farther'):
        raise ValueError('unknown front reach profile')
    if gesture != 'front' and front_reach_profile != 'verified':
        raise ValueError('farther profile is front-only')
    reach = gesture_target(current, gesture, side_reach_profile)
    tilt = list(reach)
    tilt[1] = 0.
    tilt[2] = math.radians(25.)
    tilt[3] = math.radians(-5. if gesture == 'left' else 5.)
    tilt[4] = math.radians(35.)
    lift = list(reach)
    lift[1] = math.radians(-15.)
    lift[2] = math.radians(35.)
    lift[3] = math.radians(-15. if gesture == 'left' else 15.)
    lift[4] = math.radians(10.)
    stages = [('reach', reach), ('wrist_pitch', tilt), ('lift', lift)]
    if side_reach_profile == 'side-facing':
        # Offline URDF candidate: TCP +Z (gripper forward) faces near -Y.
        # This is not yet a physically verified gesture; live full-route
        # collision planning is mandatory before any native command.
        stages.append(('side_facing', [math.radians(v) for v in
                       (25., 3., 38., 95., 61.)] + [current[5]]))
    elif side_reach_profile == 'ground-facing':
        # Right-front ground-view candidate: constrain fingertip and calibrated
        # RGB optical forward axes toward the ground, not horizontal -Y.
        stages.append(('ground_facing', [math.radians(v) for v in
                       (25., 18., 6., 9., 66.)] + [current[5]]))
    if gesture == 'front':
        # The complete outward/return route must pass live MoveIt and native-chord
        # collision checks before any segment is executed. Side pickup stays
        # unchanged; axial wrist and gripper targets remain preserved.
        # 'verified' completed all three EMPTY cycles on 2026-10-14.
        # 'farther' adds ~7.8 cm in model TCP X while retaining height
        # (~-2.2 mm) and orientation. Its live collision-planned EMPTY
        # roundtrip passed on 2026-10-15; the operator confirmed no contact
        # and sufficient reach. The task selects this profile explicitly;
        # standalone demos retain the prior pose as their default.
        angles = ((0., 25., -15., 0., 10.) if front_reach_profile == 'verified'
                  else (0., 50., -60., 0., 30.))
        extended = [math.radians(v) for v in angles] + [current[5]]
        stages.append(('forward_extend', extended))
    return stages


def check_compact_base_envelope(q):
    """Reject planner detours outside +/-30deg; not an actuator hard limit."""
    if len(q) != 6 or not all(math.isfinite(v) for v in q):
        raise ValueError('invalid six-joint feedback')
    if abs(q[0]) > math.radians(30.) + 1e-9:
        raise ValueError('compact EMPTY demo base left +/-30deg envelope')


def demo_fold_target(current):
    # Demonstration-only fold, NOT canonical STOWED. Leave room for native
    # endpoint error rather than returning to the measured near-contact pose.
    if len(current) != 6 or not all(math.isfinite(v) for v in current):
        raise ValueError('invalid six-joint feedback')
    return [math.radians(v) for v in (0., -86.5, 85., 0., 5.)] + [current[5]]


def fold_ready(current):
    legacy = [0., -1.54, 1.55, 0., 0., current[5]]
    demonstration = demo_fold_target(current)
    # Include the transitional fold after the separately authorized elbow-only
    # correction; this gate does not replace the subsequent collision check.
    return all(min(a,b)-math.radians(2.) <= q <= max(a,b)+math.radians(2.)
               for q,a,b in zip(current,legacy,demonstration))


def interpolation(start, end, step=math.radians(1.)):
    count = max(1, math.ceil(max(abs(a-b) for a,b in zip(start,end))/step))
    return [[a+(b-a)*i/count for a,b in zip(start,end)] for i in range(count+1)]


def validate_joint_bounds(current, limits):
    """Never disguise an out-of-model start as a valid planning start."""
    if len(current) != 6 or len(limits) != 6:
        raise ValueError('requires six joint positions and bounds')
    for index, (position, (lower, upper)) in enumerate(zip(current, limits)):
        if not all(math.isfinite(v) for v in (position, lower, upper)) or lower >= upper:
            raise ValueError('invalid joint feedback or model bounds')
        if not lower <= position <= upper:
            raise ValueError('Joint%d=%.3f deg outside model [%.3f, %.3f] deg; '
                             'automatic out-of-limit recovery is not validated; no command issued'
                             % (index, math.degrees(position), math.degrees(lower), math.degrees(upper)))


def shoulder_recovery_target(current, limits):
    """A bounded, explicit recovery exception, never a planning-state clamp.

    Only a shoulder below its lower bound by <=2 degrees is eligible, while
    the rest of the empty arm is already close to the folded configuration.
    The true out-of-bounds start must still pass collision sampling.
    """
    if len(current) != 6 or len(limits) != 6:
        raise ValueError('requires six joint positions and bounds')
    lower, upper = limits[1]
    if not all(math.isfinite(v) for v in current + [lower, upper]) or lower >= upper:
        raise ValueError('invalid recovery feedback or shoulder bounds')
    if lower <= current[1] <= upper:
        validate_joint_bounds(current, limits)
        return None
    if not lower-math.radians(2.) <= current[1] < lower:
        raise ValueError('shoulder recovery permits only <=2 deg below the lower bound')
    target = list(current)
    target[1] = lower + math.radians(1.5)
    validate_joint_bounds(target, limits)  # Includes every unchanged joint.
    if (abs(current[0]) > math.radians(10.) or
            abs(current[2]-math.radians(85.)) > math.radians(15.) or
            abs(current[3]) > math.radians(10.) or
            abs(current[4]) > math.radians(20.)):
        raise ValueError('shoulder micro-recovery requires an already near-folded empty arm')
    return target


def check_shoulder_recovery(start, target, limits, collision_valid):
    expected = shoulder_recovery_target(start, limits)
    if expected is None or max(abs(a-b) for a,b in zip(expected,target)) > 1e-8:
        raise ValueError('shoulder recovery target does not match the measured start')
    # Do not invent a valid start by clamping the feedback. Query the exact
    # measured geometry, including the out-of-bounds shoulder, at <=0.1 deg.
    for sample in interpolation(start, target, step=math.radians(.1)):
        if not collision_valid(sample):
            raise RuntimeError('shoulder micro-recovery path is not collision-valid; no command issued')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--gesture', choices=('front', 'left', 'right'), default='front')
    parser.add_argument('--front-reach-profile', choices=('verified', 'farther'),
                        default='verified', help='explicit front-only reach profile; farther EMPTY demo verified 2026-10-15')
    parser.add_argument('--side-reach-profile', choices=('verified', 'compact', 'side-facing', 'ground-facing'),
                        default='verified', help='EMPTY candidates, base +/-25deg, route bounded +/-30deg; side/ground-facing right-only')
    parser.add_argument('--execute', action='store_true')
    parser.add_argument('--confirm', default='')
    parser.add_argument('--check-only', action='store_true')
    parser.add_argument('--prepare-only', action='store_true',
                        help='plan/execute only the independent demo fold; never grasp or open gripper')
    parser.add_argument('--base-yaw-probe', action='store_true',
                        help='diagnostic only: Joint0 +10deg and back at 5deg/s; preserve all other targets')
    parser.add_argument('--base-yaw-probe-target-degrees',type=float,default=None,
                        help='explicit diagnostic absolute Joint0 endpoint (0,60] deg, <=10deg target steps')
    parser.add_argument('--base-yaw-return-zero',action='store_true',
                        help='explicit one-way base-only return to zero at 5deg/s, preserve other targets')
    parser.add_argument('--wrist-degrees', type=float, default=None,
                        help='optional expected fixed wrist angle; otherwise capture stationary live angle')
    parser.add_argument('--dds-interface', default='eth0', help='passive native D1 feedback interface')
    parser.add_argument('--dds-domain', type=int, default=0, help='native D1 DDS domain')
    args = parser.parse_args()
    base_motion=args.base_yaw_probe or args.base_yaw_return_zero
    compact_side=args.side_reach_profile!='verified'
    if args.side_reach_profile in ('side-facing','ground-facing') and args.gesture!='right':
        parser.error('side/ground-facing candidate is right-only')
    if compact_side and (args.gesture=='front' or args.front_reach_profile!='verified'
                        or args.check_only or args.prepare_only or base_motion):
        parser.error('compact profile requires a side gesture only')
    if args.base_yaw_return_zero and (args.base_yaw_probe or args.check_only or args.prepare_only
            or args.gesture!='front' or args.front_reach_profile!='verified'):
        parser.error('base-only return cannot be combined with other operations')
    if args.base_yaw_probe_target_degrees is not None and (
            not args.base_yaw_probe or not math.isfinite(args.base_yaw_probe_target_degrees)
            or not 0 < args.base_yaw_probe_target_degrees <= 60):
        parser.error('explicit base target requires base-yaw-probe and finite (0,60] degrees')
    if args.base_yaw_probe and (args.check_only or args.prepare_only or
                               args.gesture != 'front' or args.front_reach_profile != 'verified'):
        parser.error('base yaw probe cannot be combined with other operations/profiles')
    if args.front_reach_profile != 'verified' and (
            args.gesture != 'front' or args.check_only or args.prepare_only):
        parser.error('farther profile requires a front gesture, not check/preparation')
    if args.wrist_degrees is not None and not math.isfinite(args.wrist_degrees):
        parser.error('expected fixed wrist angle must be finite')
    if not args.dds_interface or not 0 <= args.dds_domain <= 232:
        parser.error('a valid native DDS interface/domain is required')
    if args.check_only and args.prepare_only:
        parser.error('check-only and prepare-only are mutually exclusive')
    if args.execute and (args.confirm != 'FIXED_WRIST_EMPTY_DEMO' or args.check_only):
        parser.error('execution requires the explicit empty fixed-wrist confirmation')
    import rclpy
    from rclpy.node import Node
    from rclpy.action import ActionClient
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import JointState
    from moveit_msgs.action import MoveGroup
    from moveit_msgs.msg import Constraints, JointConstraint
    from moveit_msgs.srv import GetStateValidity
    from d1_ros2_control.action import ExecuteJointSegment
    from ament_index_python.packages import get_package_share_directory, get_package_prefix
    from pathlib import Path
    from d1_constrained_description import joint_limits_from_urdf
    from d1_moveit_config.planning_description import load_planning_description
    description_path = Path(get_package_share_directory('d1_constrained_description')) / 'urdf/d1_description.urdf'
    limits = joint_limits_from_urdf(load_planning_description(description_path, 'D1095'),
                                  ['Joint'+str(i) for i in range(6)])
    rclpy.init()
    node = Node('d1_fixed_wrist_empty_demo')
    samples = []
    subscription = node.create_subscription(JointState, '/d1/joint_states',
                                           lambda m: samples.append((time.monotonic(),m)),
                                           qos_profile_sensor_data)
    names = ['Joint'+str(i) for i in range(6)]
    locked = None
    gripper = None
    raw_feedback = None

    def wait(future, seconds):
        rclpy.spin_until_future_complete(node, future, timeout_sec=seconds)
        if not future.done():
            raise RuntimeError('request timed out; no further command issued')
        result = future.result()
        if result is None:
            raise RuntimeError('missing request result')
        return result

    def feedback():
        raw_feedback.require_fresh()
        end = time.monotonic()+.25
        while time.monotonic()<end:
            rclpy.spin_once(node,timeout_sec=.02)
        raw_feedback.require_fresh()
        if not samples or time.monotonic()-samples[-1][0] > 1.:
            raise RuntimeError('fresh feedback unavailable')
        state = copy.deepcopy(samples[-1][1])
        values = dict(zip(state.name,state.position))
        q = [values[k] for k in names]
        if not all(math.isfinite(v) for v in q+[values['Joint6']]):
            raise RuntimeError('nonfinite feedback')
        # Mechanical fixation need not coincide with encoder zero. Capture
        # and preserve the real angle; model bounds and collision checks still
        # apply, and changing feedback is not hidden by replacing it with zero.
        if args.wrist_degrees is not None and abs(math.degrees(q[5])-args.wrist_degrees) > .5:
            raise RuntimeError('fixed wrist differs from calibrated angle')
        if locked is not None and abs(q[5]-locked)>math.radians(.5):
            raise RuntimeError('fixed wrist feedback changed')
        if gripper is not None and abs(values['Joint6']-gripper)>.001:
            raise RuntimeError('gripper feedback changed')
        return state,q,values['Joint6']

    try:
        gateway = (Path(get_package_prefix('d1_ros2_control')) / 'lib' /
                   'd1_ros2_control' / 'd1_control_gateway')
        raw_feedback = RawFeedbackMonitor(gateway, args.dds_interface, args.dds_domain)
        raw_feedback.wait_ready()
        print('D1 RAW FEEDBACK VERIFIED: independent passive DDS frames; no command sent', flush=True)
        end=time.monotonic()+3
        while time.monotonic()<end:
            rclpy.spin_once(node,timeout_sec=.1)
        state,current,gripper=feedback()
        measured_start = list(current)
        correction = shoulder_recovery_target(current, limits) if args.prepare_only else None
        if correction is None:
            validate_joint_bounds(current, limits)
        wrist_samples=[dict(zip(m.name,m.position))['Joint5'] for t,m in samples
                       if time.monotonic()-t <= 1.]
        if len(wrist_samples)<3 or max(wrist_samples)-min(wrist_samples)>math.radians(.5):
            raise RuntimeError('fixed wrist feedback is not stationary')
        folded=demo_fold_target(current)
        if args.base_yaw_return_zero:
            folded=base_yaw_return_target(current)
        elif not args.prepare_only and not fold_ready(current):
            raise RuntimeError('arm must already be folded; demo never auto-recovers')
        if abs(gripper-.03)>.001:
            raise RuntimeError('requires operator-confirmed empty, open gripper')
        locked=current[5]
        print('FIXED WRIST DEMO: EMPTY simulation, Joint5_deg=%.3f; no gripper action'
              % math.degrees(locked),flush=True)
        validity=node.create_client(GetStateValidity,'/check_state_validity')
        if not validity.wait_for_service(timeout_sec=3):
            raise RuntimeError('collision service unavailable')

        def collision_valid(q):
            request=GetStateValidity.Request(group_name='arm')
            request.robot_state.joint_state=copy.deepcopy(state)
            vals=dict(zip(state.name,state.position)); vals.update(zip(names,q))
            request.robot_state.joint_state.position=[vals[k] for k in state.name]
            request.robot_state.is_diff=True
            return wait(validity.call_async(request),4).valid

        def valid(q):
            validate_joint_bounds(q, limits)
            return collision_valid(q)

        if correction is not None:
            check_shoulder_recovery(measured_start, correction, limits, collision_valid)
            print('SHOULDER MICRO-RECOVERY CHECK PASS: actual=%.3f target=%.3f deg; '
                  'only Joint1, speed=5 deg/s; wrist/gripper preserved'
                  % (math.degrees(measured_start[1]),math.degrees(correction[1])),flush=True)
            # Subsequent MoveIt planning starts at the explicit future endpoint.
            # Physical feedback remains untouched until the checked command.
            current = list(correction)
        if not valid(current):
            raise RuntimeError('current folded state collides')
        segment=ActionClient(node,ExecuteJointSegment,'/arm_controller/execute_joint_segment')
        if not segment.wait_for_server(timeout_sec=3):
            raise RuntimeError('active native controller unavailable; no startup performed')
        if args.check_only:
            print('FIXED WRIST FOLD VERIFIED',flush=True)
            return 0
        planner=ActionClient(node,MoveGroup,'/move_action')
        if not planner.wait_for_server(timeout_sec=3):
            raise RuntimeError('planner unavailable')
        stages=[] if args.prepare_only else gesture_sequence(
            current, args.gesture, args.front_reach_profile, args.side_reach_profile)
        if compact_side:
            check_compact_base_envelope(current)
            print('COMPACT SIDE EMPTY CANDIDATE: base target +/-25deg; entire route bounded +/-30deg; '
                  'NOT a repaired base or a real grasp',flush=True)
            print('SIDE REACH PROFILE: '+args.side_reach_profile,flush=True)
        if args.base_yaw_probe:
            folded=list(current)  # Return to measured start, not canonical fold.
            stages=base_yaw_probe_sequence(current,args.base_yaw_probe_target_degrees)
            print('BASE YAW PROBE: Joint0 %.2f -> %.2f deg then measured start; '
                  'target steps<=10deg speed=5deg/s; Joint1..6 targets preserved'
                  %(math.degrees(current[0]),math.degrees(stages[-1][1][0])),flush=True)
        elif args.base_yaw_return_zero:
            stages=[('base_yaw_return_zero',folded)]
            print('BASE ONLY RETURN: Joint0 %.2f -> 0deg; target steps<=10deg '
                  'speed=5deg/s; Joint1..6 targets preserved'%math.degrees(current[0]),flush=True)
        if stages and args.gesture == 'front':
            print('FRONT REACH PROFILE: %s%s' % (
                args.front_reach_profile,
                ' (supervised EMPTY demo verified 2026-10-15)' if args.front_reach_profile == 'farther' else ''),
                flush=True)
        target=current if args.prepare_only else stages[-1][1]

        def planned_route(start,target):
            if base_motion:
                if any(abs(target[i]-measured_start[i])>1e-8 for i in range(1,6)):
                    raise RuntimeError('base probe must preserve all other joint targets')
                if not all(valid(q) for q in interpolation(start,target,step=math.radians(.25))):
                    raise RuntimeError('base probe direct chord collides; no detour permitted')
                return interpolation(start,target,step=math.radians(10.))[1:]
            goal=MoveGroup.Goal()
            goal.planning_options.plan_only=True
            goal.request.group_name='arm'
            goal.request.planner_id='RRTConnectkConfigDefault'
            goal.request.allowed_planning_time=5.
            goal.request.num_planning_attempts=1
            goal.request.start_state.joint_state=copy.deepcopy(state)
            vals=dict(zip(state.name,state.position)); vals.update(zip(names,start))
            goal.request.start_state.joint_state.position=[vals[k] for k in state.name]
            lock=JointConstraint(joint_name='Joint5',position=locked,
                                 tolerance_above=.0001,tolerance_below=.0001,weight=1.)
            goal.request.path_constraints=Constraints(joint_constraints=[lock])
            goal.request.goal_constraints=[Constraints(joint_constraints=[
                JointConstraint(joint_name=k,position=v,tolerance_above=.0001,
                                tolerance_below=.0001,weight=1.) for k,v in zip(names,target)])]
            handle=wait(planner.send_goal_async(goal),8)
            if not handle.accepted:
                raise RuntimeError('plan rejected')
            out=wait(handle.get_result_async(),15).result
            trajectory=out.planned_trajectory.joint_trajectory
            if out.error_code.val!=1 or not trajectory.points:
                raise RuntimeError('locked-wrist plan failed: code=%s'%out.error_code.val)
            route=[list(start)]
            for point in trajectory.points:
                q=dict(zip(trajectory.joint_names,point.positions))
                q=[q[k] for k in names]
                if abs(q[5]-locked)>.00010001:
                    raise RuntimeError('planner moved the locked wrist')
                q[5]=locked  # Native target must match the lock EXACTLY, not a tolerance.
                route.append(q)
            route.append(list(target))
            if compact_side:
                for posture in route:
                    check_compact_base_envelope(posture)
            # Greedy compaction preserves detours. Every proposed native chord is
            # collision checked at <=1 degree spacing, including its endpoints.
            compact=[]; index=0
            while index<len(route)-1:
                for end in range(len(route)-1,index,-1):
                    if all(valid(q) for q in interpolation(route[index],route[end])):
                        compact.append(route[end]); index=end; break
                else:
                    raise RuntimeError('no collision-checked native segment exists')
            return compact

        outbound=[]
        start=current
        for label, posture in stages:
            route=planned_route(start,posture)
            outbound.append((label,route))
            print('PLANNED FREE-JOINT STAGE',label,'target_deg',
                  [round(math.degrees(v),3) for v in posture],flush=True)
            start=posture
        inward=[] if args.base_yaw_return_zero else planned_route(target,folded)
        print('FIXED WRIST ROUNDTRIP PLAN PASS: gesture=%s outbound=%d return=%d'
              %(args.gesture,sum(len(route) for _,route in outbound),len(inward)),flush=True)
        if not args.execute:
            print('PLAN ONLY: NO EXECUTION',flush=True)
            return 0

        def send_segment(q, speed):
            raw_feedback.require_fresh()
            request=ExecuteJointSegment.Goal()
            request.joint_names=names
            request.positions=q
            request.motion_profile=ExecuteJointSegment.Goal.COMMON_ARRIVAL
            request.speed_deg_s=speed
            handle=wait(segment.send_goal_async(request),5)
            if not handle.accepted:
                raise RuntimeError('native segment rejected')
            result=wait(handle.get_result_async(),25)
            if result.status!=4 or not result.result.success:
                raise RuntimeError('native execution failed: '+result.result.detail)

        if correction is not None:
            _,live,_=feedback()
            if max(abs(a-b) for a,b in zip(live,measured_start))>math.radians(.5):
                raise RuntimeError('arm moved since micro-recovery planning; no command issued')
            # Preserve all other LIVE joints, not just their earlier samples.
            actual_target=shoulder_recovery_target(live, limits)
            if actual_target is None:
                raise RuntimeError('shoulder start changed; re-plan preparation without automatic retry')
            check_shoulder_recovery(live, actual_target, limits, collision_valid)
            print('EXECUTING SHOULDER MICRO-RECOVERY ONCE',flush=True)
            send_segment(actual_target,5.)
            _,live,_=feedback()
            validate_joint_bounds(live,limits)
            if (abs(live[1]-actual_target[1])>math.radians(1.) or
                    any(abs(live[i]-actual_target[i])>math.radians(.5) for i in (0,2,3,4,5)) or
                    not valid(live)):
                raise RuntimeError('shoulder recovery endpoint not verified; no fold command issued')
            print('SHOULDER MICRO-RECOVERY VERIFIED: now within model bounds',flush=True)

        def execute(route):
            for q in route:
                _,live,_=feedback()
                # Recheck actual measured start, not only the planned start.
                live[5]=locked
                if compact_side:
                    check_compact_base_envelope(live)
                    check_compact_base_envelope(q)
                if not all(valid(p) for p in interpolation(live,q)):
                    raise RuntimeError('actual-to-target native chord collides')
                if base_motion and (
                        abs(q[0]-live[0])>math.radians(12.) or
                        any(abs(live[i]-measured_start[i])>math.radians(.5) for i in range(1,6))):
                    raise RuntimeError('base probe measured start left guarded envelope; no new segment')
                send_segment(q,5. if base_motion else 15.)
                _,live,_=feedback()
                if compact_side:
                    check_compact_base_envelope(live)
                if max(abs(a-b) for a,b in zip(live,q))>math.radians(2):
                    raise RuntimeError('native endpoint not verified')
                if base_motion:
                    if any(abs(live[i]-measured_start[i])>math.radians(.5) for i in range(1,6)):
                        raise RuntimeError('base probe other joint changed; no automatic return/retry')
                    print('BASE YAW PROBE ENDPOINT: measured_deg='+str(
                        [round(math.degrees(v),3) for v in live]),flush=True)
        for label,route in outbound:
            print('EXECUTING FREE-JOINT STAGE',label,flush=True)
            execute(route)
            end=time.monotonic()+1.
            while time.monotonic()<end:
                feedback()
        end=time.monotonic()+(0. if args.prepare_only or args.base_yaw_return_zero else 3.)
        while time.monotonic()<end:
            feedback()
        execute(inward)
        _,live,_=feedback()
        if max(abs(a-b) for a,b in zip(live,folded))>math.radians(2) or not valid(live):
            raise RuntimeError('folded endpoint not verified')
        if args.base_yaw_return_zero:
            print('BASE ONLY RETURN COMPLETE: measured base within 2deg of zero; '
                  'no other joint/gripper action; no outbound retry',flush=True)
            return 0
        if args.base_yaw_probe:
            print('BASE YAW PROBE COMPLETE: stepwise rotation and measured-start return verified; '
                  'no reach/gripper action',flush=True)
            return 0
        if args.prepare_only:
            print('FIXED WRIST PREPARATION COMPLETE: EMPTY FOLDED VERIFIED; no gripper action',flush=True)
            return 0
        print('FIXED WRIST DEMO COMPLETE: gesture=%s EMPTY FOLDED VERIFIED; no gripper action'
              %args.gesture,flush=True)
        return 0
    except Exception as error:
        print('FIXED WRIST DEMO STOPPED: %s; no automatic recovery/retry'%error,flush=True)
        return 1
    finally:
        if raw_feedback is not None:
            raw_feedback.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__=='__main__':
    raise SystemExit(main())
