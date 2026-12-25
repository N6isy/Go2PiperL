import struct
import pytest
from piper_l_task.can_transport import decode_link,recovery_shape
from piper_l_task.feedback import FeedbackStore


RECOVERED=bytes.fromhex('0000000000005f00')


def event(store,can_id=4,data=RECOVERED,**kwargs):
    stamp=dict(kernel_wall=1000.01,now_wall=1000.011,now_mono=10.011,error=True)
    stamp.update(kwargs);store.ingest(can_id,data,**stamp)


def test_exact_recorded_notice_requires_independent_active_state_and_supplies_no_robot_data():
    s=FeedbackStore(started_mono=10,started_wall=1000)
    s.can_recovery_probe=lambda:True
    event(s)
    assert s.fault is None
    assert s.last_transport_notice['kind']=='GS_USB_ERROR_ACTIVE_RECOVERY_CONFIRMED'
    assert s.last_transport_notice['tx_error_count']==95
    samples,health=s.view(10.012)
    assert not samples and health['missing']  # Cannot masquerade as healthy arm telemetry.
    s.fail('earlier bus off');event(s)
    assert s.fault=='earlier bus off'  # Recovery never clears a fault latch.


@pytest.mark.parametrize('probe',(None,False,'unknown'))
def test_identical_frame_without_verified_active_kernel_state_is_still_a_fault(probe):
    s=FeedbackStore(started_mono=10,started_wall=1000)
    s.can_recovery_probe=None if probe is None else lambda:probe
    event(s)
    assert s.fault=='CAN error frame'


@pytest.mark.parametrize('can_id,data',[(0x20,RECOVERED),(0x40,RECOVERED),(0x80,RECOVERED),
    (0x104,RECOVERED),(0x4,bytes.fromhex('0008000000006000')),
    (0x4,bytes.fromhex('0020000000008000')),(0x4,bytes.fromhex('0000000000006000')),
    (0x4,bytes.fromhex('0000000000000060')),(0x4,bytes.fromhex('0000010000005f00')),
    (0x4,b'\0'*7)])
def test_real_errors_unknown_flags_or_high_counters_always_stop_even_if_kernel_is_active(can_id,data):
    s=FeedbackStore(started_mono=10,started_wall=1000);s.can_recovery_probe=lambda:True
    event(s,can_id,data)
    assert s.fault=='CAN error frame'
    assert s.last_transport_notice is None


@pytest.mark.parametrize('kwargs',[dict(kernel_wall=999.99),dict(kernel_wall=999.),
    dict(extended=True),dict(fd=True),dict(remote=True),dict(received=False),dict(now_wall=1001.)])
def test_stale_or_malformed_recovery_notice_does_not_relax_transport_rules(kwargs):
    s=FeedbackStore(started_mono=10,started_wall=1000);s.can_recovery_probe=lambda:True
    event(s,**kwargs)
    assert s.fault=='CAN error frame'


def attr(kind,data):
    b=struct.pack('=HH',4+len(data),kind)+data
    return b+b'\0'*((-len(b))%4)


def test_kernel_state_parser_uses_can_state_and_rejects_down_wrong_device_or_truncation():
    def reply(index=7,flags=1,kind=b'can\0',state=0):
        nested=attr(1,kind)+attr(2,attr(4,struct.pack('=I',state)))
        return struct.pack('=BBHiII',0,0,0,index,flags,0)+attr(18,nested)
    assert decode_link(reply(),7)==0
    assert decode_link(reply(state=1),7)==1  # Warning must never become active.
    for payload in (reply(flags=0),reply(index=8),reply(kind=b'ether\0'),reply()[:-1]):
        with pytest.raises((ValueError,KeyError)):decode_link(payload,7)
    assert recovery_shape(4,RECOVERED)
