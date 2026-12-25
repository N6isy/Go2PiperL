#!/usr/bin/env python3
"""Official ROS message publishers in a bounded, feedback-only tabletop entry.

No motion subscribers/services; overrides upstream reconnect re-enable loop.
The upstream source remains unmodified. TCP is unknown: publish flange instead.
"""
import argparse
from collections import deque
import fcntl
import json
from pathlib import Path
import sys
import threading
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from piper_l_task.feedback import FeedbackStore, SOURCE_IDS, GRIPPER_ID
from piper_l_task.feedback_capture import open_feedback_capture
from monitor_feedback import receive_loop


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--seconds', type=float, default=15.)
    p.add_argument('--output', type=Path, required=True)
    a = p.parse_args()
    if not 3 <= a.seconds <= 60:
        p.error('bounded observation requires 3..60 seconds')
    import can
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from scipy.spatial.transform import Rotation
    from agx_arm_ctrl.agx_arm_ctrl_single_node import AgxArmRosNode
    from importlib.metadata import version
    if version('pyAgxArm') != '1.0.0':
        raise RuntimeError('SDK version changed')
    lock = open('/tmp/piper_l_bench_home_can0.lock', 'a')
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    done = threading.Event()
    record_lock, records = threading.Lock(), deque(maxlen=20000)
    bus = node = reader = probe = None
    tx_file = Path('/sys/class/net/can0/statistics/tx_packets')
    tx_before = int(tx_file.read_text())
    counts = dict(joint=0, status=0, gripper=0, flange=0)
    received = dict(joint=0, status=0, gripper=0, flange=0)
    latest = {}
    with a.output.open('x') as log:
        def emit(kind, **data):
            row = dict(kind=kind, monotonic=time.monotonic(), **data)
            log.write(json.dumps(row)+'\n')
            log.flush()
            print(json.dumps(row), flush=True)

        class Observer(AgxArmRosNode):
            def _load_parameters(self):
                super()._load_parameters()
                if (self.arm_type != 'piper_l' or self.effector_type != 'agx_gripper'
                    or self.auto_enable or self.control_enabled or self.fast_mode
                    or self.speed_percent != 0 or self.fw_version != 'v191'
                    or self.tcp_offset != [0.]*6):
                    raise RuntimeError('observer parameters must not authorize controls')

            def _setup_subscribers(self):
                pass

            def _setup_services(self):
                pass

            def _setup_publishers(self):
                super()._setup_publishers()
                self.destroy_publisher(self.tcp_pose_pub)
                self.flange_pub = self.create_publisher(PoseStamped, 'calibration/flange_pose', 1)

            def _publish_pose(self):
                pose = self.agx_arm.get_flange_pose()
                if pose is None or pose.hz <= 0 or not 0 <= time.time()-pose.timestamp <= .3:
                    return
                msg = PoseStamped()
                msg.header.stamp = self._float_to_ros_time(pose.timestamp)
                msg.header.frame_id = 'base_link'
                msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = pose.msg[:3]
                q = Rotation.from_euler('xyz', pose.msg[3:]).as_quat()
                msg.pose.orientation.x, msg.pose.orientation.y, msg.pose.orientation.z, msg.pose.orientation.w = q
                self.flange_pub.publish(msg)
                counts['flange'] += 1

            def _publish_thread(self):
                # Explicitly no calls to upstream recovery/control-ready logic.
                while not done.wait(.05) and rclpy.ok():
                    try:
                        health = store.view()[1]
                        if health['fault']:
                            continue
                        if health['missing'] or health['stale']:
                            if time.monotonic()-store.started > 3.:
                                store.fail('feedback source lost; observer requires restart')
                            continue
                        store.snapshot()
                        self._publish_joint_states()
                        counts['joint'] += 1
                        self._publish_arm_status()
                        counts['status'] += 1
                        self._publish_effector_status()
                        counts['gripper'] += 1
                        self._publish_pose()
                    except Exception as exc:
                        store.fail('observer publisher: '+repr(exc))

        try:
            bus,store = open_feedback_capture(can.Bus,interface='socketcan', channel='can0',
                can_filters=[dict(can_id=i,can_mask=0x7FF,extended=False) for i in SOURCE_IDS+(GRIPPER_ID,)])
            wall,mono=store.wall_anchor,store.started
            reader = threading.Thread(target=receive_loop, args=(bus,store,done,records,record_lock), daemon=True)
            reader.start()
            rclpy.init(args=['--ros-args','-r','__ns:=/piper_l',
                '-p','arm_type:=piper_l','-p','can_port:=can0','-p','effector_type:=agx_gripper',
                '-p','auto_enable:=false','-p','control_enabled:=false','-p','fast_mode:=false',
                '-p','speed_percent:=0','-p','fw_version:=v191','-p','pub_rate:=20'])
            node = Observer()
            from sensor_msgs.msg import JointState
            from agx_arm_msgs.msg import AgxArmStatus, GripperStatus
            probe = rclpy.create_node('piper_l_observer_probe')
            def observe(kind, msg):
                received[kind] += 1
                if kind == 'joint':
                    latest[kind] = dict(names=list(msg.name), positions=list(msg.position))
                elif kind == 'flange':
                    latest[kind] = dict(frame=msg.header.frame_id,
                        xyz_m=[msg.pose.position.x,msg.pose.position.y,msg.pose.position.z])
                elif kind == 'gripper':
                    latest[kind] = dict(width_m=msg.width, enabled=msg.driver_enable_status)
                else:
                    latest[kind] = dict(ctrl=msg.ctrl_mode, status=msg.arm_status, mode=msg.mode_feedback)
            subscriptions = [probe.create_subscription(cls, '/piper_l/'+topic,
                lambda msg, kind=kind: observe(kind,msg), 10)
                for kind,cls,topic in (
                    ('joint',JointState,'feedback/joint_states'),
                    ('status',AgxArmStatus,'feedback/arm_status'),
                    ('gripper',GripperStatus,'feedback/gripper_status'),
                    ('flange',PoseStamped,'calibration/flange_pose'))]
            deadline, next_report = time.monotonic()+a.seconds, 0.
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=.005)
                rclpy.spin_once(probe, timeout_sec=.01)
                if time.monotonic() >= next_report:
                    samples, health = store.view()
                    emit('observer_health', **health, publish_calls=counts.copy(),
                        controller_raw=samples[0x2A1].values if 0x2A1 in samples else None,
                        tx_delta=int(tx_file.read_text())-tx_before,
                        received=received.copy(), latest=latest.copy(),
                        hardware_motion_enabled=False)
                    next_report = time.monotonic()+1.
                    if health['fault']:
                        raise RuntimeError(health['fault'])
                with record_lock:
                    batch = list(records)
                    records.clear()
                for row in batch:
                    log.write(json.dumps(row)+'\n')
            delta = int(tx_file.read_text())-tx_before
            if delta != 0 or min(counts.values()) == 0 or min(received.values()) == 0:
                raise RuntimeError('unexpected CAN transmission or incomplete ROS feedback')
            emit('ROS_OBSERVATION_COMPLETE', tx_delta=delta, publish_calls=counts,
                 received=received, latest=latest,
                 no_auto_enable=True, no_control_endpoints=True, tcp_calibrated=False)
        finally:
            done.set()
            if node is not None:
                node.publisher_thread.join(.5)
                node.agx_arm.disconnect()
                node.destroy_node()
            if probe is not None:
                probe.destroy_node()
            if reader is not None:
                reader.join(.2)
            if bus is not None and (reader is None or not reader.is_alive()):
                bus.shutdown()
            if rclpy.ok():
                rclpy.shutdown()
            lock.close()


if __name__ == '__main__':
    main()
