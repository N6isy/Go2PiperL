#!/usr/bin/env python3
"""Bounded, reversible host routes and explicit proxy ARP. NO robot commands.

Default is plan-only. Apply independently on board/laptop in attended sudo
terminals. Never flush rules, replace routes, change defaults, enable global
proxy ARP, disable eth0, or enable forwarding globally.
"""
import argparse
import ipaddress
import json
import os
from pathlib import Path
import re
import signal
import socket
import subprocess
import subprocess
import tempfile
import time
import uuid


def run(argv, check=True):
    return subprocess.run(argv, text=True, capture_output=True, check=check, timeout=8)


def validate(config):
    config=dict(config)
    for key in ('laptop_ip','board_wifi_ip'):
        config[key]=str(ipaddress.IPv4Address(config[key]))
    config['internal_peers']=[str(ipaddress.IPv4Address(a)) for a in config['internal_peers']]
    addresses=[config['laptop_ip'],config['board_wifi_ip']]+config['internal_peers']
    if len(addresses)!=len(set(addresses)) or not 1<=len(config['internal_peers'])<=4:
        raise ValueError('distinct endpoints and 1..4 internal peers required')
    if any(not ipaddress.IPv4Address(a).is_private or ipaddress.IPv4Address(a).is_loopback
           or ipaddress.IPv4Address(a).is_multicast for a in addresses):
        raise ValueError('only private unicast endpoints allowed')
    for key in ('laptop_interface','board_wifi_interface','board_internal_interface'):
        if not re.fullmatch(r'[a-zA-Z0-9_.:-]{1,15}',config[key]):
            raise ValueError('invalid interface')
    if config['board_wifi_interface']==config['board_internal_interface']:
        raise ValueError('wireless and internal interfaces must differ')
    return config


def route_pairs(config,role):
    c=validate(config)
    if role=='board':
        specs=[(c['laptop_ip'],['dev',c['board_wifi_interface']])]
    elif role=='laptop':
        specs=[(peer,['via',c['board_wifi_ip'],'dev',c['laptop_interface']])
               for peer in c['internal_peers']]
    else:raise ValueError('role must be board or laptop')
    return [(['ip','route','add',ip+'/32']+options,
             ['ip','route','del',ip+'/32']+options) for ip,options in specs]


def arp_pairs(config,role,read):
    """Keep each board IP on its own NIC; restore original per-NIC settings."""
    c=validate(config)
    if role=='laptop':return []
    if role!='board':raise ValueError('role must be board or laptop')
    pairs=[]
    for iface in (c['board_internal_interface'],c['board_wifi_interface']):
        for name,minimum in (('arp_ignore',1),('arp_announce',2)):
            key='net.ipv4.conf.'+iface+'.'+name
            before=int(read(key))
            # Do not reduce a stricter pre-existing host policy.
            target=max(before,minimum)
            if target!=before:
                pairs.append((['sysctl','-w',key+'='+str(target)],
                              ['sysctl','-w',key+'='+str(before)]))
    return pairs


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--config',type=Path,required=True)
    p.add_argument('--role',choices=('board','laptop'),required=True)
    p.add_argument('--seconds',type=int,default=1800)
    p.add_argument('--service',action='store_true',help='remain until explicitly stopped; intended for systemd')
    p.add_argument('--apply',action='store_true')
    p.add_argument('--confirm')
    args=p.parse_args()
    c=validate(json.loads(args.config.read_text()))
    if not 60<=args.seconds<=3600:raise ValueError('lease must be 60..3600 seconds')
    pairs=route_pairs(c,args.role)
    if not args.apply:
        print(json.dumps({'role':args.role,'routes':pairs,'config':c,
            'board_extras':'explicit laptop proxy ARP; endpoint-only UDP/ICMP forward rules',
            'motion_commands_sent':False},indent=2))
        return
    if os.geteuid()!=0 or args.confirm!='STATIC_NETWORK_ONLY':
        raise RuntimeError('attended sudo and STATIC_NETWORK_ONLY confirmation required')
    iface=c['board_wifi_interface'] if args.role=='board' else c['laptop_interface']
    expected=c['board_wifi_ip'] if args.role=='board' else c['laptop_ip']
    addresses=json.loads(run(['ip','-j','address','show','dev',iface]).stdout)
    if not any(a.get('local')==expected for i in addresses for a in i.get('addr_info',[])):
        raise RuntimeError('live interface address differs from config')
    pre_existing_routes=set()
    for add,_ in pairs:
        existing=json.loads(run(['ip','-j','route','show','exact',add[3]]).stdout or '[]')
        if existing:
            if all(r.get('dev')==iface for r in existing):
                pre_existing_routes.add(add[3])
            else:
                raise RuntimeError('existing host route on unexpected interface: inspect instead of replacing '+add[3])
    if args.role=='board':
        if Path('/proc/sys/net/ipv4/ip_forward').read_text().strip()!='1':
            raise RuntimeError('forwarding is not already enabled; no global change made')
        proxies=json.loads(run(['ip','-j','neigh','show','proxy','dev',c['board_internal_interface']]).stdout or '[]')
        if any(a.get('dst')==c['laptop_ip'] for a in proxies):
            raise RuntimeError('pre-existing proxy entry: inspect rather than overwrite')
        run(['iptables','-S','FORWARD']) # Refuse if firewall inspection is unavailable.
    state_dir=Path(tempfile.mkdtemp(prefix='go2_routing_'+args.role+'_'))
    tag='go2-wifi-'+uuid.uuid4().hex[:12]
    state={'role':args.role,'config':c,'boot_id':Path('/proc/sys/kernel/random/boot_id').read_text().strip(),
           'deadline':None if args.service else time.monotonic()+args.seconds,'tag':tag,'undo':[],
           'motion_commands_sent':False,'ready':False}
    state_file=state_dir/'state.json'
    def save():state_file.write_text(json.dumps(state,indent=2)+'\n')
    save()
    def apply(add,undo):
        # Record intent before applying, and mark success before later steps.
        item={'command':undo,'applied':False};state['undo'].append(item);save()
        run(add);item['applied']=True;save()
    def interrupt(*_):raise KeyboardInterrupt
    for sig in (signal.SIGINT,signal.SIGTERM,signal.SIGHUP):signal.signal(sig,interrupt)
    try:
        # eth0 and wlan0 share a subnet. Linux's default weak-host ARP can
        # advertise wlan0's IP using eth0's MAC, bypassing the wlan0->eth0
        # endpoint rules. Do not work around that with permissive forwarding.
        for add,undo in arp_pairs(c,args.role,lambda key:run(['sysctl','-n',key]).stdout):
            apply(add,undo)
        for add,undo in pairs:
            if add[3] not in pre_existing_routes:
                apply(add,undo)
        if args.role=='board':
            proxy=['neigh','add','proxy',c['laptop_ip'],'dev',c['board_internal_interface']]
            apply(['ip']+proxy,['ip','neigh','del']+proxy[2:])
            # Docker may set FORWARD DROP. Add only the named endpoints/protocols;
            # no flush, NAT, permissive policy, or LAN-wide forwarding exception.
            for peer in c['internal_peers']:
                directions=[(iface,c['board_internal_interface'],c['laptop_ip'],peer),
                            (c['board_internal_interface'],iface,peer,c['laptop_ip'])]
                for incoming,outgoing,src,dst in directions:
                    for proto in ('udp','icmp'):
                        rule=['FORWARD','-i',incoming,'-o',outgoing,'-s',src+'/32','-d',dst+'/32',
                              '-p',proto,'-m','comment','--comment',tag,'-j','ACCEPT']
                        apply(['iptables','-I']+rule,['iptables','-D']+rule)
        state['ready']=True;save()
        notify=os.environ.get('NOTIFY_SOCKET')
        if notify:
            with socket.socket(socket.AF_UNIX,socket.SOCK_DGRAM) as channel:
                channel.connect('\0'+notify[1:] if notify.startswith('@') else notify)
                channel.sendall(b'READY=1')
        print('ROUTING_LEASE_READY '+str(state_file),flush=True)
        print('No robot commands. Stop the service/terminal to roll back owned entries.',flush=True)
        while (state['deadline'] is None or time.monotonic()<state['deadline']) and not (state_dir/'stop').exists():time.sleep(.5)
    except KeyboardInterrupt:
        print('Ending routing lease.',flush=True)
    finally:
        state['ready']=False;state['rollback_errors']=[]
        for item in reversed(state['undo']):
            if item['applied']:
                try:
                    result=run(item['command'],check=False)
                    if result.returncode:state['rollback_errors'].append(result.stderr.strip())
                except (OSError, subprocess.SubprocessError) as exc:
                    # A failed cleanup must not prevent cleanup of other entries.
                    state['rollback_errors'].append(str(exc))
        save()
        print('ROUTING_LEASE_ENDED '+json.dumps(state['rollback_errors']),flush=True)


if __name__=='__main__':main()
