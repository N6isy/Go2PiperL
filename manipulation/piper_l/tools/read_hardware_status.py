#!/usr/bin/env python3
"""PiPER-L CAN status diagnostic: no enable/disable, motion, zeroing or writes.

The firmware query transmits a non-motion request; this is not a completely
passive CAN sniffer. DEFAULT is used only for initial status/firmware discovery,
never as permission to run motion with an unverified firmware profile.
"""
import argparse
import math
import time


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--channel', required=True, help='verified PiPER-L SocketCAN interface')
    parser.add_argument('--seconds', type=float, default=10.)
    parser.add_argument('--profile', choices=('default','v189'), default='default',
                        help='v189 only after confirmed S-V1.8-9 or later firmware')
    parser.add_argument('--driver-states', action='store_true', help='also read periodic motor/driver feedback')
    parser.add_argument('--joint-limits', action='store_true',
                        help='query controller angle/velocity limits; no parameter changes')
    parser.add_argument('--gripper', action='store_true',
                        help='read original agx_gripper feedback and query its range; no gripper control')
    args = parser.parse_args()
    if not args.channel.strip() or not math.isfinite(args.seconds) or not 1 <= args.seconds <= 60:
        parser.error('channel required and seconds must be finite in [1,60]')
    from pyAgxArm import create_agx_arm_config, AgxArmFactory, ArmModel, PiperFW

    cfg = create_agx_arm_config(robot=ArmModel.PIPER_L,
                               firmeware_version=args.profile,
                               interface='socketcan', channel=args.channel)
    arm = AgxArmFactory.create_arm(cfg)
    # Registers a feedback parser only; does not enable or calibrate the gripper.
    gripper = arm.init_effector('agx_gripper') if args.gripper else None
    seen_angles = seen_status = False
    seen_gripper = False
    try:
        arm.connect()
        time.sleep(.5)  # Allow reader startup before the non-motion query.
        print('STATUS QUERY ONLY: no enable, motion, gripper, zero or parameter setter', flush=True)
        firmware = arm.get_firmware(timeout=2.)
        print('FIRMWARE:', firmware, flush=True)
        if firmware is None:
            print('Firmware query has no reply; do not infer a firmware version.', flush=True)
        if args.joint_limits:
            for joint in range(1, 7):
                limit = arm.get_joint_angle_vel_limits(joint, timeout=2.)
                if limit is None:
                    print('CONTROLLER_LIMIT', joint, 'NO REPLY', flush=True)
                    continue
                data = limit.msg
                print('CONTROLLER_LIMIT', joint, dict(
                    min_deg=math.degrees(data.min_angle_limit),
                    max_deg=math.degrees(data.max_angle_limit),
                    max_speed_deg_s=math.degrees(data.max_joint_spd),
                    age_s=round(time.time()-limit.timestamp, 3)), flush=True)
        if gripper is not None:
            param = gripper.get_gripper_teaching_pendant_param(timeout=2.)
            if param is None:
                print('GRIPPER_PARAMETERS: NO REPLY; range is not verified', flush=True)
            else:
                print('GRIPPER_PARAMETERS:', dict(
                    teaching_range_percent=param.msg.teaching_range_per,
                    max_range_m=param.msg.max_range_config,
                    teaching_friction=param.msg.teaching_friction), flush=True)
        deadline = time.monotonic() + args.seconds
        while time.monotonic() < deadline:
            angles = arm.get_joint_angles()
            status = arm.get_arm_status()
            if angles is not None:
                values = list(angles.msg)
                if len(values) != 6 or not all(math.isfinite(v) for v in values):
                    raise RuntimeError('invalid six-joint angle feedback')
                seen_angles = True
                print('JOINT_DEG:', [round(math.degrees(v), 3) for v in values],
                      'source_timestamp:', angles.timestamp, 'reported_hz:', angles.hz, flush=True)
            if status is not None:
                seen_status = True
                print('ARM_STATUS:', status.msg, flush=True)
            if gripper is not None:
                gs = gripper.get_gripper_status()
                if gs is None:
                    print('GRIPPER: NO FEEDBACK', flush=True)
                else:
                    age = time.time()-gs.timestamp
                    if not -.1 <= age <= .5:
                        raise RuntimeError('gripper feedback stale')
                    g = gs.msg
                    if not all(math.isfinite(v) for v in (g.value, g.force)):
                        raise RuntimeError('invalid gripper feedback')
                    seen_gripper = True
                    print('GRIPPER:', dict(mode=g.mode, value=g.value,
                          value_unit='m' if g.mode == 'width' else 'deg',
                          reported_force_N=g.force, flags=vars(g.foc_status),
                          age_s=round(age, 3)), flush=True)
            if args.driver_states:
                for joint in range(1,7):
                    driver=arm.get_driver_states(joint)
                    motor=arm.get_motor_states(joint)
                    if driver is not None:
                        d=driver.msg
                        print('DRIVER',joint,dict(voltage=d.vol,driver_temp=d.foc_temp,
                              motor_temp=d.motor_temp,bus_current=d.bus_current,
                              flags=vars(d.foc_status),age_s=round(time.time()-driver.timestamp,3)),flush=True)
                    else:
                        print('DRIVER',joint,'NO FEEDBACK',flush=True)
                    if motor is not None:
                        m=motor.msg
                        print('MOTOR',joint,dict(position_rad=m.position,velocity_rad_s=m.velocity,
                              current_A=m.current,torque_Nm=m.torque,
                              age_s=round(time.time()-motor.timestamp,3)),flush=True)
                    else:
                        print('MOTOR',joint,'NO FEEDBACK',flush=True)
            time.sleep(1.)
        if arm.has_comm_error():
            raise RuntimeError('SDK communication error: ' + str(arm.get_comm_error()))
        if not seen_angles or not seen_status:
            raise RuntimeError('required angle/status feedback missing; no motion was sent')
        if gripper is not None and not seen_gripper:
            raise RuntimeError('required gripper feedback missing; no control was sent')
        print('STATUS READ FINISHED: data received, NOT a motion/zero/safety acceptance', flush=True)
        return 0
    finally:
        arm.disconnect()


if __name__ == '__main__':
    raise SystemExit(main())
