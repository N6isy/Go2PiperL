#!/usr/bin/env python3
"""Discovery-only bridge for the explicitly configured laptop/internal peers.

No application DATA is accepted. User traffic travels over host routes, not
through this process. Addresses/ports are learned only from SPDP locators.
"""
import argparse
import json
from pathlib import Path
import select
import signal
import socket
import struct
import time
from routing_lease import validate

SPDP_WRITER=b'\x00\x01\x00\xc2'

def spdp_locators(data, expected_ip):
    """Return advertised discovery unicast ports, or None for non-SPDP DATA."""
    if data[:4]!=b'RTPS' or len(data)<24:return None
    offset=20
    found=False
    ports=set()
    while offset+4<=len(data):
        kind,flags=data[offset],data[offset+1]
        endian='<' if flags&1 else '>'
        size=struct.unpack(endian+'H',data[offset+2:offset+4])[0]
        end=offset+4+size if size else len(data)
        if end>len(data):return None
        body=data[offset+4:end]
        if kind==0x15:
            if len(body)<24 or body[8:12]!=SPDP_WRITER or not flags&4:return None
            found=True
            payload=4+struct.unpack(endian+'H',body[2:4])[0]
            if payload<20:return None
            if flags&2: # Skip inline QoS, including its sentinel.
                while payload+4<=len(body):
                    pid,length=struct.unpack(endian+'HH',body[payload:payload+4]);payload+=4
                    if pid==1:break
                    payload+=(length+3)&~3
                else:return None
            if payload+4>len(body):return None
            encoding=body[payload:payload+2]
            if encoding not in (b'\x00\x02',b'\x00\x03'):return None
            pe='<' if encoding==b'\x00\x03' else '>'
            cursor=payload+4
            while cursor+4<=len(body):
                pid,length=struct.unpack(pe+'HH',body[cursor:cursor+4]);cursor+=4
                if pid==1:break
                if cursor+length>len(body):return None
                value=body[cursor:cursor+length]
                if pid==0x32 and length==24:
                    locator_kind,port=struct.unpack(pe+'iI',value[:8])
                    if locator_kind==1 and value[8:20]==b'\x00'*12 and socket.inet_ntoa(value[20:24])==expected_ip and 1024<=port<=65535:
                        ports.add(port)
                cursor+=(length+3)&~3
        elif kind not in (0x01,0x09,0x0c,0x0e):return None
        offset=end
        if not size:break
    return ports if found and offset==len(data) else None

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config',type=Path,required=True)
    parser.add_argument('--seconds',type=int,default=180)
    parser.add_argument('--service',action='store_true',help='run until stopped by systemd')
    args=parser.parse_args()
    if not 30<=args.seconds<=3600:parser.error('seconds must be 30..3600')
    c=validate(json.loads(args.config.read_text()))
    laptop=c['laptop_ip'];wifi=c['board_wifi_ip']
    addresses=json.loads(__import__('subprocess').check_output(['ip','-j','address','show','dev',c['board_internal_interface']]))
    ips=[a['local'] for i in addresses for a in i.get('addr_info',[]) if a.get('family')=='inet']
    if len(ips)!=1:raise RuntimeError('one internal interface address required')
    internal=ips[0];group='239.255.0.1'
    direct=socket.socket(socket.AF_INET,socket.SOCK_DGRAM);direct.bind((wifi,17400))
    multicast=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
    multicast.setsockopt(socket.SOL_SOCKET,socket.SO_REUSEADDR,1);multicast.bind(('',7400))
    for ip in (internal,wifi):
        multicast.setsockopt(socket.IPPROTO_IP,socket.IP_ADD_MEMBERSHIP,socket.inet_aton(group)+socket.inet_aton(ip))
    multicast.setsockopt(socket.IPPROTO_IP,socket.IP_MULTICAST_IF,socket.inet_aton(internal))
    multicast.setsockopt(socket.IPPROTO_IP,socket.IP_MULTICAST_TTL,1)
    ports={};cache={};count={'to_internal':0,'to_laptop':0,'rejected':0}
    print('SPDP_DISCOVERY_READY',flush=True)
    deadline=None if args.service else time.monotonic()+args.seconds
    def stop(*_):raise KeyboardInterrupt
    for sig in (signal.SIGTERM,signal.SIGHUP):signal.signal(sig,stop)
    report=time.monotonic()+10
    try:
        while deadline is None or time.monotonic()<deadline:
            now=time.monotonic()
            ports={p:t for p,t in ports.items() if now-t<90}
            cache={g:item for g,item in cache.items() if now-item[1]<30}
            for sock in select.select([direct,multicast],[],[],.5)[0]:
                data,source=sock.recvfrom(65535)
                if source[0]==laptop:
                    learned=spdp_locators(data,laptop)
                    if not learned:count['rejected']+=1;continue
                    for port in learned:
                        if port not in ports:
                            for packet,_ in cache.values():direct.sendto(packet,(laptop,port))
                        ports[port]=now
                    multicast.sendto(data,(group,7400));count['to_internal']+=1
                elif source[0] in c['internal_peers']:
                    if spdp_locators(data,source[0]) is None:count['rejected']+=1;continue
                    cache[data[8:20]]=(data,now)
                    for port in ports:direct.sendto(data,(laptop,port));count['to_laptop']+=1
            if now>=report:
                print(json.dumps(dict(count,participants=len(ports))),flush=True);report=now+10
    except KeyboardInterrupt:pass
    finally:
        direct.close();multicast.close();print(json.dumps(count),flush=True)

if __name__=='__main__':main()
