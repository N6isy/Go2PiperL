#!/usr/bin/env python3
"""25-second passive UDP/ARP summary; never sends packets or robot commands."""
import collections
import json
import socket
import struct
import subprocess
import time

def main():
    counts=collections.Counter()
    volumes={}
    sock=socket.socket(socket.AF_PACKET,socket.SOCK_RAW,socket.htons(3))
    sock.settimeout(.5)
    started=time.monotonic()
    deadline=started+25
    try:
        while time.monotonic()<deadline:
            try:data,address=sock.recvfrom(65535)
            except socket.timeout:continue
            if len(data)<34:continue
            iface=address[0]
            ethertype=data[12:14]
            if ethertype==b'\x08\x06':
                if len(data)>=42:
                    counts[(iface,'ARP',socket.inet_ntoa(data[28:32]),socket.inet_ntoa(data[38:42]))]+=1
                continue
            if ethertype!=b'\x08\x00' or data[23]!=17:continue
            src,dst=socket.inet_ntoa(data[26:30]),socket.inet_ntoa(data[30:34])
            bucket=volumes.setdefault((iface,src,dst),[0]*25)
            bucket[min(24,int(time.monotonic()-started))]+=len(data)
            # Non-initial IP fragments do not contain a UDP header.
            if struct.unpack('!H',data[20:22])[0]&0x1fff:continue
            ihl=(data[14]&15)*4
            offset=14+ihl
            if len(data)<offset+8:continue
            sport,dport=struct.unpack('!HH',data[offset:offset+4])
            rtps=data[offset+8:offset+12]==b'RTPS'
            if src.startswith('192.168.123.') or dst.startswith('192.168.123.'):
                counts[(iface,'RTPS' if rtps else 'UDP',src,str(sport),dst,str(dport))]+=1
    finally:sock.close()
    result={'duration_s':25,'motion_commands_sent':False,
            'udp_bytes_per_second':[{'flow':list(k),'bytes':v} for k,v in volumes.items()],
            'packets':[{'flow':list(k),'count':v} for k,v in counts.most_common(160)]}
    print(json.dumps(result,indent=2),flush=True)
    subprocess.run(['iptables','-nvL','FORWARD'],check=False)

if __name__=='__main__':main()
