#!/usr/bin/env python3
"""One supervised J1 +1deg probe from already-enabled CAN/MOVE_J.

No enable/reset/zero/gripper command, standby handoff, auto-return or retry.
Default is read-only. Actual motor feedback must confirm the controller target.
"""
import argparse
import math
import signal
import time

from check_joint_nudge import make_target


def check_envelope(q, anchor):
    delta = [math.degrees(x-y) for x, y in zip(q, anchor)]
    if len(delta) != 6 or not all(math.isfinite(x) for x in delta):
        raise RuntimeError('Invalid six-axis delta')
    if not -.4 <= delta[0] <= 1.5 or any(abs(x) > .5 for x in delta[1:]):
        raise RuntimeError('Probe envelope exceeded: delta_deg='+str(delta))


def make_can_j_mode(mode_class):
    # pyAgxArm 1.0.0 set_speed_percent transmits MOVE=0xFF, which this
    # controller echoes as UNKNOWN. Send the already-required valid J mode
    # explicitly instead; installation_pos=0 means no installation change.
    return mode_class(ctrl_mode=1, move_mode=1, move_spd_rate_ctrl=1,
                      mit_mode=0, residence_time=0, installation_pos=0)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--channel', required=True)
    parser.add_argument('--execute', action='store_true')
    parser.add_argument('--confirm', default='')
    args = parser.parse_args()
    if args.execute:
        parser.error('Live execution suspended: lifecycle replacement is offline-only; '
                     'requires separate reviewed hardware commissioning')
    if args.execute and args.confirm != 'SUPERVISED_CAN_J1_ONE_DEGREE':
        parser.error('Explicit supervised confirmation required')
    from importlib.metadata import version
    from pyAgxArm import create_agx_arm_config, AgxArmFactory, ArmModel
    if version('pyAgxArm') != '1.0.0':
        raise RuntimeError('SDK changed: review API before use')
    cfg = create_agx_arm_config(robot=ArmModel.PIPER_L,
                               firmeware_version='v189', interface='socketcan',
                               channel=args.channel)
    arm = AgxArmFactory.create_arm(cfg)
    sent = False

    def read():
        ja, st = arm.get_joint_angles(), arm.get_arm_status()
        motors = [arm.get_motor_states(i) for i in range(1, 7)]
        drivers = [arm.get_driver_states(i) for i in range(1, 7)]
        for msg in [ja, st] + motors + drivers:
            if msg is None or not -.05 <= time.time()-msg.timestamp <= .25:
                raise RuntimeError('Missing/stale arm, motor or driver feedback')
        if arm.has_comm_error():
            raise RuntimeError('CAN communication error')
        s = st.msg
        if (int(s.ctrl_mode), int(s.arm_status), int(s.mode_feedback)) != (1, 0, 1):
            raise RuntimeError('Require NORMAL CAN_CTRL MOVE_J: '+str(s))
        if int(s.teach_status) not in (0, 2):
            raise RuntimeError('Teaching is not stopped')
        if any(getattr(s.err_status, f'joint_{i}_angle_limit') or
               getattr(s.err_status, f'communication_status_joint_{i}') for i in range(1, 7)):
            raise RuntimeError('Controller joint error')
        for d in drivers:
            flags = vars(d.msg.foc_status)
            if not flags['driver_enable_status'] or any(
                    value for key, value in flags.items() if key != 'driver_enable_status'):
                raise RuntimeError('Driver disabled or protection flag: '+str(flags))
        q = list(ja.msg)
        motor_q = [m.msg.position for m in motors]
        if len(q) != 6 or not all(math.isfinite(v) for v in q+motor_q):
            raise RuntimeError('Invalid angle feedback')
        stamps = tuple(m.timestamp for m in [ja]+motors)
        return q, motor_q, stamps

    try:
        arm.connect()
        time.sleep(.5)
        fw = arm.get_firmware(timeout=2.)
        print('FIRMWARE', fw, flush=True)
        if not fw or fw.get('software_version') != 'S-V1.9-1':
            raise RuntimeError('Firmware unverified/changed')
        anchor, motor_anchor, stamps = read()
        for _ in range(6):
            time.sleep(.05)
            q, motor_q, new_stamps = read()
            if any(b <= a for a, b in zip(stamps, new_stamps)):
                raise RuntimeError('Feedback not advancing')
            if max(abs(x-y) for x, y in zip(q, anchor)) > math.radians(.2) or max(
                    abs(x-y) for x, y in zip(motor_q, motor_anchor)) > math.radians(.2):
                raise RuntimeError('Preflight not stationary')
            stamps = new_stamps
        target, changes = make_target(anchor, cfg['joint_limits'])
        if changes:
            raise RuntimeError('Refusing SDK target clamping: '+str(changes))
        for i, v in enumerate(anchor):
            low, high = cfg['joint_limits'][f'joint{i+1}']
            if not low <= v <= high:
                raise RuntimeError('Current feedback outside SDK limits')
        print('START_DEG', [round(math.degrees(x), 3) for x in anchor], flush=True)
        print('MOTOR_START_DEG', [round(math.degrees(x), 3) for x in motor_anchor], flush=True)
        print('TARGET_DEG', [round(math.degrees(x), 3) for x in target], flush=True)
        if not args.execute:
            print('READONLY PREFLIGHT: no control sent', flush=True)
            return 0
        signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
        arm.set_auto_set_motion_mode_enabled(False)  # Local flag only.
        sent = True
        arm._msg_mode = make_can_j_mode(arm._MSG_ModeCtrl)
        arm._set_mode()  # Same verified CAN/J mode, speed1%; no enable/reset.
        # Check for unexpected movement while changing the speed setting.
        end = time.monotonic()+.3
        while time.monotonic() < end:
            q, motor_q, _ = read()
            if max(abs(x-y) for x, y in zip(q, anchor)) > math.radians(.3) or max(
                    abs(x-y) for x, y in zip(motor_q, motor_anchor)) > math.radians(.3):
                raise RuntimeError('Movement during speed setting')
            time.sleep(.02)
        arm.move_j(target)
        print('ONE OUTBOUND TARGET SENT, speed=1%; no automatic return', flush=True)
        deadline = time.monotonic()+8.
        stable_since = None
        last_print = 0.
        prior_stamps = None
        while time.monotonic() < deadline:
            q, motor_q, stamps = read()
            check_envelope(q, anchor)
            check_envelope(motor_q, motor_anchor)
            controller_err = abs(q[0]-target[0])
            motor_err = abs((motor_q[0]-motor_anchor[0])-math.radians(1.))
            now = time.monotonic()
            if now-last_print >= .2:
                print('MEASURED controller_deg=', [round(math.degrees(x), 3) for x in q],
                      'motor_delta_deg=', [round(math.degrees(x-y), 3)
                                          for x, y in zip(motor_q, motor_anchor)], flush=True)
                last_print = now
            if stamps != prior_stamps:
                if max(controller_err, motor_err) <= math.radians(.25):
                    if stable_since is None:
                        stable_since = now
                    if now-stable_since >= .5:
                        print('OUTBOUND VERIFIED: controller and motor J1 within 0.25deg; '
                              'no return/gripper action; CAN hold at 1% retained', flush=True)
                        return 0
                else:
                    stable_since = None
                prior_stamps = stamps
            time.sleep(.02)
        raise RuntimeError('Endpoint unverified after 8s; no automatic return or retry')
    except BaseException:
        if sent:
            try:
                arm.electronic_emergency_stop()
                print('PROTECTIVE STOP REQUESTED; no reset/retry/return', flush=True)
            except Exception as error:
                print('STOP SEND FAILED: '+str(error), flush=True)
        raise
    finally:
        arm.disconnect()


if __name__ == '__main__':
    raise SystemExit(main())
