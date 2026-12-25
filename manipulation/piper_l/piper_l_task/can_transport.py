"""Read-only gs_usb recovery-notice classification, never CAN transmission.

Linux v6.8 gs_update_state() treats CAN_ERR_CRTL without warning/passive bits
as ERROR_ACTIVE. This is NOT permission to ignore arbitrary CAN error frames.
Only the specific clean controller notification with both counters <96 is
accepted, and only when RTM_GETLINK independently confirms an UP, active CAN.
"""
from pathlib import Path
import socket
import struct


def attributes(data):
    result={};at=0
    while at<len(data):
        if at+4>len(data):raise ValueError('truncated netlink attribute')
        length,kind=struct.unpack_from('=HH',data,at)
        if length<4 or at+length>len(data):raise ValueError('invalid netlink attribute')
        result[kind&0x3fff]=data[at+4:at+length]
        at+=(length+3)&~3
    return result


def decode_link(payload,index):
    if len(payload)<16:raise ValueError('truncated interface response')
    _,_,_,actual,flags,_=struct.unpack_from('=BBHiII',payload)
    if actual!=index or not flags&1:raise ValueError('wrong or DOWN CAN interface')
    info=attributes(attributes(payload[16:])[18])  # IFLA_LINKINFO
    if info[1].rstrip(b'\0')!=b'can':raise ValueError('not a CAN interface')
    state=attributes(info[2])[4]  # IFLA_INFO_DATA / IFLA_CAN_STATE
    if len(state)!=4:raise ValueError('invalid CAN state attribute')
    return struct.unpack('=I',state)[0]


def kernel_can_state(channel):
    index=socket.if_nametoindex(channel)
    payload=struct.pack('=BBHiII',0,0,0,index,0,0)
    request=struct.pack('=IHHII',16+len(payload),18,1,1,0)+payload  # RTM_GETLINK only
    with socket.socket(socket.AF_NETLINK,socket.SOCK_RAW,socket.NETLINK_ROUTE) as sock:
        sock.settimeout(.05)
        sock.bind((0,0));sock.sendto(request,(0,0))
        packet=sock.recv(65536)
    if len(packet)<16:raise ValueError('truncated netlink reply')
    size,kind,_,seq,_=struct.unpack_from('=IHHII',packet)
    if size<16 or size>len(packet) or seq!=1 or kind!=16:  # RTM_NEWLINK
        raise ValueError('failed CAN state query')
    return decode_link(packet[16:size],index)


def recovery_shape(can_id,data):
    return (can_id==4 and len(data)==8 and data[1] in (0,0x40)
        and not any(data[i] for i in (0,2,3,4,5)) and data[6]<96 and data[7]<96)


def gs_usb_recovery_probe(interface,channel):
    if interface!='socketcan' or not isinstance(channel,str):return None
    driver=Path('/sys/class/net')/channel/'device/driver'
    try:
        if driver.resolve(strict=True).name!='gs_usb':return None
    except OSError:return None
    def confirmed():
        # Recheck identity, rather than carrying a permission over USB changes.
        return driver.resolve(strict=True).name=='gs_usb' and kernel_can_state(channel)==0
    return confirmed
