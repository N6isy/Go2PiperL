#!/usr/bin/env python3
"""Compare raw decoder with installed SDK parsers; creates no CAN socket."""
from importlib.metadata import version
import math
from pathlib import Path
import struct
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from piper_l_task.feedback import decode


def main():
    if version('pyAgxArm') != '1.0.0':
        raise RuntimeError('SDK changed; review feedback mapping')
    import can
    from pyAgxArm.utiles.fps import FPSManager
    from pyAgxArm.protocols.can_protocol.drivers.piper.versions.v188.parser import Parser
    from pyAgxArm.protocols.can_protocol.drivers.effector.agx_gripper.default.parser import Parser as GripperParser
    # v189 inherits the v188 parser. FPS manager is not started.
    parser, gripper = Parser(FPSManager()), GripperParser(FPSManager())
    count = 0
    def check(i, data, expected, p=parser):
        nonlocal count
        result = p.parse_packet(can.Message(arbitration_id=i, data=data, is_extended_id=False)).msg
        actual = decode(i, data)
        sdk = expected(result)
        assert len(actual) == len(sdk)
        for a, b in zip(actual, sdk):
            assert a == b if isinstance(a, str) else math.isclose(a, b, rel_tol=1e-12, abs_tol=1e-12), (i, actual, sdk)
        count += 1

    check(0x2A1, bytes((1,0,1,0,0,0,1,2)),
          lambda m: (int(m.ctrl_mode), int(m.arm_status), int(m.mode_feedback),
                     int(m.teach_status), int(m.motion_status), m.trajectory_num, m.err_code))
    for i, names in [(0x2A5, ('joint_1','joint_2')), (0x2A6, ('joint_3','joint_4')),
                     (0x2A7, ('joint_5','joint_6'))]:
        check(i, struct.pack('>ii', -12345, 34567), lambda m: tuple(getattr(m, n) for n in names))
    for i in range(0x251, 0x257):
        check(i, struct.pack('>hhi', -123, 456, -789), lambda m: (m.position, m.velocity, m.current))
    for i in range(0x261, 0x267):
        check(i, struct.pack('>HhbBH', 240, -3, -2, 0xC1, 123),
              lambda m: (m.vol, m.foc_temp, m.motor_temp, m.foc_status_code, m.bus_current))
    for mode in (0,1):
        check(0x2A8, struct.pack('>ihBB', 99500, 300, 64, mode),
              lambda m: (m.mode, m.value, m.force, m.status_code), gripper)
    print(f'FEEDBACK SDK CONTRACT PASS: {count} frames, all 16 arm sources and both gripper modes; no CAN socket')


if __name__ == '__main__':
    main()
