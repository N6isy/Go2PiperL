#!/usr/bin/env python3
"""Read-only cloud statistics; use only inside the bounded Humble container."""
import json
import time
import argparse
import struct
from pathlib import Path
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.qos import QoSProfile,ReliabilityPolicy
from sensor_msgs.msg import PointCloud2

def udp_stats():
    rows=Path('/proc/net/snmp').read_text().splitlines()
    for i,row in enumerate(rows[:-1]):
        if row.startswith('Udp:'):
            return dict(zip(row.split()[1:],map(int,rows[i+1].split()[1:])))
    return {}

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--guarded-container',action='store_true')
    parser.add_argument('--topic',default='/utlidar/cloud_deskewed')
    parser.add_argument('--reliable',action='store_true')
    parser.add_argument('--seconds',type=int,default=20)
    parser.add_argument('--graph-only',action='store_true')
    args=parser.parse_args()
    if not 5<=args.seconds<=60:parser.error('seconds must be 5..60')
    # A diagnostic must never be allowed to consume the board's entire RAM.
    if args.guarded_container:
        limits=[Path('/sys/fs/cgroup/memory.max'),Path('/sys/fs/cgroup/memory/memory.limit_in_bytes')]
        if not any(p.exists() and p.read_text().strip().isdigit() and 0<int(p.read_text().strip())<=1024**3 for p in limits):
            raise RuntimeError('bounded container memory cgroup is required')
    else:raise RuntimeError('run only in the bounded Humble diagnostic container; host Foxy is unsupported')
    rclpy.init();node=rclpy.create_node('go2_wireless_board_cloud_probe')
    if args.graph_only:
        deadline=time.monotonic()+args.seconds
        try:
            while time.monotonic()<deadline:rclpy.spin_once(node,timeout_sec=.1)
            print(json.dumps({'topics':[(name,types) for name,types in node.get_topic_names_and_types() if 'lidar' in name.lower()],
                              'motion_commands_sent':False}),flush=True)
        finally:
            node.destroy_node()
            if rclpy.ok():rclpy.shutdown()
        return
    stats={'frames':0,'max_gap_s':0.,'last':None,'bytes':0,'source_max_gap_s':0.,'last_source':None,'gaps':[]}
    def receive(message):
        now=time.monotonic()
        gap=None if stats['last'] is None else now-stats['last']
        source=None
        if len(message)>=12 and message[:2] in (b'\x00\x01',b'\x00\x00'):
            sec,nsec=struct.unpack('<iI' if message[1]==1 else '>iI',message[4:12])
            if nsec<1000000000:source=sec+nsec/1e9
        if source is not None and stats['last_source'] is not None:
            source_gap=source-stats['last_source']
            stats['source_max_gap_s']=max(stats['source_max_gap_s'],source_gap)
            if gap is not None and gap>1:stats['gaps'].append({'arrival_gap_s':gap,'source_gap_s':source_gap})
        stats['last_source']=source
        if gap is not None:stats['max_gap_s']=max(stats['max_gap_s'],gap)
        stats['last']=now;stats['frames']+=1;stats['bytes']+=len(message)
    qos=QoSProfile(depth=5,reliability=ReliabilityPolicy.RELIABLE) if args.reliable else qos_profile_sensor_data
    sub=node.create_subscription(PointCloud2,args.topic,receive,qos,raw=True)
    start=time.monotonic()
    udp_before=udp_stats()
    try:
        while time.monotonic()-start<args.seconds:rclpy.spin_once(node,timeout_sec=.1)
        last=stats.pop('last')
        stats.pop('last_source')
        stats['age_s']=None if last is None else time.monotonic()-last
        stats['mbps']=stats['bytes']*8/(time.monotonic()-start)/1e6
        udp_after=udp_stats()
        stats['udp_receive_buffer_errors_delta']=udp_after.get('RcvbufErrors',0)-udp_before.get('RcvbufErrors',0)
        stats['publishers']=[{'node':p.node_name,'type':p.topic_type,'reliability':str(p.qos_profile.reliability)}
                             for p in node.get_publishers_info_by_topic(args.topic)]
        print(json.dumps(dict(stats,motion_commands_sent=False)),flush=True)
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()

if __name__=='__main__':main()
