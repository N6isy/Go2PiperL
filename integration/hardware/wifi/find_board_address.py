#!/usr/bin/env python3
"""Find an explicitly specified MAC in the current IPv4 LAN, no login or motion.

Reads Linux neighbour cache; --probe-lan optionally sends one ICMP echo per
address (ARP resolution) in at most one private /24. No TCP/port scanning,
credentials, service starts, installs, route changes or Wi-Fi modifications.
"""
import argparse
from concurrent.futures import ThreadPoolExecutor
import ipaddress
import json
import re
import subprocess


def lan(addresses):
    records=[a for interface in addresses for a in interface.get('addr_info',[])
             if a.get('family')=='inet' and a.get('scope')=='global']
    if len(records)!=1:raise ValueError('接口必须只有一个全局IPv4地址')
    a=records[0];interface=ipaddress.IPv4Interface(f"{a['local']}/{a['prefixlen']}")
    if not interface.ip.is_private or interface.network.prefixlen<24:
        raise ValueError('仅允许当前接口的私有/24或更小网段；不自动扩大扫描范围')
    return interface


def matches(neighbours,mac,network):
    result=[]
    for row in neighbours:
        try:address=ipaddress.IPv4Address(row['dst'])
        except (KeyError,ValueError):continue
        if (row.get('lladdr','').lower()==mac.lower() and address in network
            and not set(row.get('state',[]))&{'FAILED','INCOMPLETE'}):
            result.append(dict(ip=str(address),state=row.get('state',[])))
    return result


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--interface',default='wlp4s0')
    p.add_argument('--mac',default='90:de:80:4e:33:b7')
    p.add_argument('--probe-lan',action='store_true')
    a=p.parse_args()
    if not re.fullmatch(r'[A-Za-z0-9_.:-]{1,32}',a.interface):p.error('invalid interface')
    if not re.fullmatch(r'(?:[0-9a-fA-F]{2}:){5}[0-9a-fA-F]{2}',a.mac):p.error('invalid MAC')
    def read(args):return json.loads(subprocess.check_output(args,text=True,timeout=5))
    interface=lan(read(['ip','-j','address','show','dev',a.interface]))
    def lookup():return matches(read(['ip','-j','neigh','show','dev',a.interface]),a.mac,interface.network)
    found=lookup()
    if not found and a.probe_lan:
        targets=[str(ip)for ip in interface.network.hosts()if ip!=interface.ip]
        print(f'只读地址探测：{interface.network}，最多{len(targets)}个地址，每个1次ICMP；约20秒。',flush=True)
        def probe(ip):
            try:
                subprocess.run(['ping','-n','-c','1','-W','1','-I',a.interface,ip],
                    stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL,timeout=2)
            except (OSError,subprocess.SubprocessError):pass
        with ThreadPoolExecutor(max_workers=16) as pool:list(pool.map(probe,targets))
        found=lookup()
    report=dict(target_mac=a.mac.lower(),interface=a.interface,local_ip=str(interface.ip),
        subnet=str(interface.network),matches=found,motion_commands_sent=False,configuration_changed=False,
        source='Linux neighbour/ARP cache; SSH host-key identity still required')
    print(json.dumps(report,ensure_ascii=False,indent=2))
    if len(found)==1:
        print('板端候选IP：'+found[0]['ip']+'；下一步严格校验原主机密钥。');return 0
    print('未找到唯一地址。请在路由器终端设备页按MAC查询，或接回有线上行后查询；不要猜地址。')
    return 2


if __name__=='__main__':
    try:raise SystemExit(main())
    except (ValueError,OSError,subprocess.SubprocessError) as e:
        print('地址定位失败：'+str(e));raise SystemExit(2)
