#!/usr/bin/env python3
"""Temporary SPDP discovery-only relay. No application/control DATA accepted."""
import argparse
import json
import select
import socket
import struct
import time

def is_spdp(data):
    if data[:4]!=b'RTPS' or len(data)<24:return False
    offset=20
    found=False
    while offset+4<=len(data):
        kind,flags=data[offset],data[offset+1]
        size=struct.unpack('<H' if flags&1 else '>H',data[offset+2:offset+4])[0]
        body=data[offset+4:offset+4+size] if size else data[offset+4:]
        if kind==0x15:
            if len(body)<12 or body[8:12]!=b'\x00\x01\x00\xc2':return False
            found=True
        elif kind not in (0x01,0x09,0x0c,0x0e):return False
        if not size:break
        offset+=4+size
    return found

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds',type=int,default=180)
    args=parser.parse_args()
    if not 30<=args.seconds<=300:parser.error('seconds must be 30..300')
    laptop='192.168.123.110'
    internal='192.168.123.18'
    peer='192.168.123.161'
    group='239.255.0.1'
    incoming=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
    incoming.bind(('192.168.123.117',17400))
    multicast=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
    multicast.setsockopt(socket.SOL_SOCKET,socket.SO_REUSEADDR,1)
    multicast.bind(('',7400))
    multicast.setsockopt(socket.IPPROTO_IP,socket.IP_ADD_MEMBERSHIP,socket.inet_aton(group)+socket.inet_aton(internal))
    multicast.setsockopt(socket.IPPROTO_IP,socket.IP_MULTICAST_IF,socket.inet_aton(internal))
    multicast.setsockopt(socket.IPPROTO_IP,socket.IP_MULTICAST_TTL,1)
    counters={'to_internal':0,'to_laptop':0,'rejected':0}
    print('SPDP_RELAY_READY: discovery only, bounded lifetime',flush=True)
    deadline=time.monotonic()+args.seconds
    try:
        while time.monotonic()<deadline:
            for sock in select.select([incoming,multicast],[],[],.5)[0]:
                data,source=sock.recvfrom(65535)
                allowed=laptop if sock is incoming else peer
                if source[0]!=allowed or not is_spdp(data):
                    counters['rejected']+=1
                    continue
                if sock is incoming:
                    multicast.sendto(data,(group,7400));counters['to_internal']+=1
                else:
                    incoming.sendto(data,(laptop,7458));counters['to_laptop']+=1
    finally:
        incoming.close();multicast.close()
        print(json.dumps(counters),flush=True)

if __name__=='__main__':main()
