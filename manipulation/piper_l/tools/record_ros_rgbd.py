#!/usr/bin/env python3
"""Record ROS wrist images, actual CameraInfo and optional real arm state.

No arm command publisher/client exists. SDK and CAN are not imported.
"""
import argparse
from collections import deque
import json
from pathlib import Path
import time
import cv2
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo, JointState
from geometry_msgs.msg import PoseStamped
from cv_bridge import CvBridge


def stamp(msg):
    return msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output', required=True, type=Path)
    p.add_argument('--seconds', type=float, default=8.)
    a = p.parse_args()
    if not 3 <= a.seconds <= 30:
        p.error('seconds must be in [3,30]')
    a.output.mkdir(parents=True, exist_ok=False)
    rclpy.init()
    node = rclpy.create_node('piper_l_rgbd_recorder')
    names = ('color','depth','info','joint','flange')
    queues = {k: deque(maxlen=15) for k in names}
    totals = dict.fromkeys(names,0)
    def receive(key, msg):
        totals[key] += 1
        queues[key].append((time.monotonic(),msg))
    topics = (
        ('color',Image,'/piper_l/piper_l_camera/color/image_raw'),
        ('depth',Image,'/piper_l/piper_l_camera/aligned_depth_to_color/image_raw'),
        ('info',CameraInfo,'/piper_l/piper_l_camera/color/camera_info'),
        ('joint',JointState,'/piper_l/feedback/joint_states'),
        ('flange',PoseStamped,'/piper_l/calibration/flange_pose'))
    subscriptions = [node.create_subscription(cls,topic,lambda msg,key=key:receive(key,msg),
        qos_profile_sensor_data) for key,cls,topic in topics]
    try:
        until = time.monotonic()+a.seconds
        while time.monotonic() < until:
            rclpy.spin_once(node,timeout_sec=.02)
        now = time.monotonic()
        for key in ('color','depth','info'):
            if not queues[key] or now-queues[key][-1][0]>.5:
                raise RuntimeError('missing/stale ROS '+key)
        _,color_msg = queues['color'][-1]
        _,depth_msg = min(queues['depth'],key=lambda item:abs(stamp(item[1])-stamp(color_msg)))
        _,info = min(queues['info'],key=lambda item:abs(stamp(item[1])-stamp(color_msg)))
        if max(abs(stamp(color_msg)-stamp(m)) for m in (depth_msg,info))>.03:
            raise RuntimeError('RGB-D/CameraInfo timestamp mismatch >30ms')
        if len({m.header.frame_id for m in (color_msg,depth_msg,info)})!=1:
            raise RuntimeError('RGB-D not in same optical frame')
        if depth_msg.encoding != '16UC1' or info.width != color_msg.width or info.height != color_msg.height:
            raise RuntimeError('unexpected ROS depth encoding or camera calibration size')
        bridge = CvBridge()
        color = bridge.imgmsg_to_cv2(color_msg,desired_encoding='bgr8').copy()
        depth = bridge.imgmsg_to_cv2(depth_msg,desired_encoding='passthrough').copy()
        if depth.dtype!=np.uint16 or color.shape!=(*depth.shape,3):
            raise RuntimeError('aligned RGB-D shape/type mismatch')
        metadata = dict(schema_version=1,aligned_to='color',depth_encoding='uint16',
            frame_id=color_msg.header.frame_id,depth_scale_m=.001,
            depth_scale_source='RealSense ROS 16UC1 image: millimetres (not raw sensor Z16 units)',
            color_stamp_s=stamp(color_msg),depth_stamp_s=stamp(depth_msg),
            intrinsics=dict(width=info.width,height=info.height,fx=info.k[0],fy=info.k[4],
                cx=info.k[2],cy=info.k[5],distortion_model='none_rectified' if not any(info.d) else info.distortion_model),
            original_distortion_coefficients=list(info.d),counts=totals,
            hardware_execution_permitted=False)
        states = {}
        for key in ('joint','flange'):
            if not queues[key]:
                continue
            received,msg = min(queues[key],key=lambda item:abs(stamp(item[1])-stamp(color_msg)))
            delta = abs(stamp(msg)-stamp(color_msg))
            # Never attach stale arm state merely because a cached message exists.
            if delta>.03 or now-received>.5:
                continue
            if key=='joint':
                states[key] = dict(stamp_s=stamp(msg),delta_s=delta,names=list(msg.name),
                    positions=list(msg.position),velocities=list(msg.velocity))
            else:
                states[key] = dict(stamp_s=stamp(msg),delta_s=delta,frame=msg.header.frame_id,
                    xyz_m=[msg.pose.position.x,msg.pose.position.y,msg.pose.position.z],
                    quaternion_xyzw=[msg.pose.orientation.x,msg.pose.orientation.y,msg.pose.orientation.z,msg.pose.orientation.w])
        np.savez_compressed(a.output/'rgbd.npz',color_bgr=color,depth_u16=depth)
        (a.output/'metadata.json').write_text(json.dumps(metadata,indent=2)+'\n')
        (a.output/'synchronized_arm.json').write_text(json.dumps(states,indent=2)+'\n')
        cv2.imwrite(str(a.output/'color.jpg'),color)
        cv2.imwrite(str(a.output/'depth_u16.png'),depth)
        print(json.dumps(dict(counts=totals,frame_id=metadata['frame_id'],
            image_shape=list(color.shape),synchronized_arm=list(states),output=str(a.output))),flush=True)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__=='__main__':
    main()
