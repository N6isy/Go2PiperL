#!/usr/bin/env python3
"""Exercise installed public SDK methods with fake senders. NEVER opens CAN.

Does not create an arm instance, enable, reset, or construct a CAN socket.
Run with the existing SDK Python environment; no ROS/SDK installation needed.
"""
from types import MethodType, SimpleNamespace
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from piper_l_task.lifecycle import Intent
from piper_l_task.sdk_dispatch import SdkDispatcher


def main():
    from importlib.metadata import version
    from pyAgxArm import create_agx_arm_config, ArmModel
    from pyAgxArm.protocols.can_protocol.drivers.piper.default.driver import Driver
    from pyAgxArm.protocols.can_protocol.drivers.piper.default.parser import PiperDefaultDriverAPIOptions
    from pyAgxArm.protocols.can_protocol.drivers.piper.versions.v188.parser import Codec
    from pyAgxArm.protocols.can_protocol.msgs.piper.versions.v188.arm_mode_ctrl import ArmMsgModeCtrlV188

    if version('pyAgxArm') != '1.0.0':
        raise RuntimeError('SDK version changed; review before updating contract')
    events = []
    fake = SimpleNamespace(
        _msg_mode=ArmMsgModeCtrlV188(), _auto_set_motion_mode_enabled=True,
        OPTIONS=PiperDefaultDriverAPIOptions, _JOINT_NUMS=6,
        _joint_limits_enabled=True,
        _config=create_agx_arm_config(robot=ArmModel.PIPER_L, firmeware_version='v189'),
        _parser=SimpleNamespace(_make_joint_ctrl_msgs=lambda q: [tuple(q)]))
    fake._set_mode = lambda: events.append(
        ('mode', bytes(Codec().encode_151_mode_ctrl(fake._msg_mode)).hex()))
    fake._send_msgs = lambda msgs: events.append(('target_mdeg', msgs))
    for name in ('set_speed_percent', 'move_j', 'set_motion_mode',
                 '_maybe_set_motion_mode', '_deal_move_j_msgs'):
        setattr(fake, name, MethodType(getattr(Driver, name), fake))

    # Exact proposed PUBLIC API sequence. Fake sender only, no transport.
    adapter = SdkDispatcher(fake)
    adapter.submit((Intent('set_speed_percent', 1), Intent('set_motion_mode', 'j')))
    assert events == [('mode', '01ff010000000000'), ('mode', '0101010000000000')]
    assert not any(kind == 'target_mdeg' for kind, _ in events)
    adapter.submit((Intent('move_j', (.017453292519943295, 0., 0., 0., 0., 0.)),))
    assert events[-2] == ('mode', '0101010000000000')
    assert events[-1] == ('target_mdeg', [(1000, 0, 0, 0, 0, 0)])
    events.clear()
    # A new stage must refresh its local cached speed before move_j's automatic
    # mode frame. Verify the actual bench setting as well as the 1% probe case.
    adapter.submit((Intent('set_speed_percent', 5), Intent('set_motion_mode', 'j')))
    adapter.submit((Intent('move_j', (0.,)*6),))
    assert events == [('mode','01ff050000000000'),('mode','0101050000000000'),
                      ('mode','0101050000000000'),('target_mdeg',[(0,0,0,0,0,0)])]
    # Official CAN quick-start step4 gives target -> mode. Verify the proposed
    # one-target comparison using public SDK calls with fake senders only.
    fake._auto_set_motion_mode_enabled=False
    fake.set_speed_percent(1);fake.set_motion_mode('j');events.clear()
    fake.move_j([0.,0.,0.,0.,0.,0.]);fake.set_motion_mode('j')
    assert events==[('target_mdeg',[(0,0,0,0,0,0)]),('mode','0101010000000000')]
    print('OFFLINE SDK CONTRACT PASS: default order and explicit target -> mode comparison')
    print('Events:', events)
    print('No arm instance, CAN socket, hardware commands or force verification.')


if __name__ == '__main__':
    main()
