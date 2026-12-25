#!/usr/bin/env python3
"""Passive sensor reception check. Creates subscribers only."""
import argparse
import json
import time
import rclpy
from rclpy.qos import qos_profile_sensor_data
from unitree_go.msg import SportModeState,LidarState
from sensor_msgs.msg import PointCloud2

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds',type=float,default=15)
    args=parser.parse_args()
    if not 5<=args.seconds<=60:parser.error('seconds must be 5..60')
    rclpy.init()
    node=rclpy.create_node('go2_wireless_sensor_check')
    started=time.monotonic()
    stats={name:{'count':0,'last':None,'max_gap_s':0.} for name in ('sport','cloud')}
    lidar_state={'count':0,'last':None}
    def state_received(message):
        lidar_state.update(count=lidar_state['count']+1,last=time.monotonic(),
            error_state=int(message.error_state),cloud_frequency=float(message.cloud_frequency),
            cloud_packet_loss_rate=float(message.cloud_packet_loss_rate),cloud_size=int(message.cloud_size),
            cloud_scan_num=int(message.cloud_scan_num),imu_frequency=float(message.imu_frequency),
            imu_packet_loss_rate=float(message.imu_packet_loss_rate),
            sys_rotation_speed=float(message.sys_rotation_speed),firmware_version=message.firmware_version)
    def receive(name):
        def callback(message):
            now=time.monotonic()
            if stats[name]['last'] is not None:
                stats[name]['max_gap_s']=max(stats[name]['max_gap_s'],now-stats[name]['last'])
            stats[name]['count']+=1
            stats[name]['last']=now
            if name=='sport':
                stats[name]['mode']=int(message.mode)
                stats[name]['error_code']=int(message.error_code)
        return callback
    subscriptions=[
        node.create_subscription(SportModeState,'/lf/sportmodestate',receive('sport'),qos_profile_sensor_data),
        node.create_subscription(PointCloud2,'/utlidar/cloud_deskewed',receive('cloud'),qos_profile_sensor_data),
        node.create_subscription(LidarState,'/utlidar/lidar_state',state_received,qos_profile_sensor_data)]
    try:
        while time.monotonic()-started<args.seconds:rclpy.spin_once(node,timeout_sec=.2)
        now=time.monotonic()
        for record in stats.values():
            last=record.pop('last')
            record['age_s']=None if last is None else now-last
            record['fresh']=record['count']>=3 and record['age_s'] is not None and record['age_s']<1
            record['continuous']=record['fresh'] and record['max_gap_s']<1
        passed=all(record['continuous'] for record in stats.values())
        last_state=lidar_state.pop('last')
        lidar_state['age_s']=None if last_state is None else now-last_state
        print(json.dumps({'passed':passed,'duration_s':now-started,'topics':stats,
                          'lidar_state':lidar_state,'motion_commands_sent':False}),flush=True)
        return 0 if passed else 2
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()

if __name__=='__main__':raise SystemExit(main())
