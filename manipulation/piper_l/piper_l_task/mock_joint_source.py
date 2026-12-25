"""Publishes constant SYNTHETIC joints only in isolated offline domain 51."""
import os
import argparse
import json
import time
from .offline_scene import MOCK_JOINTS


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--animate',action='store_true')
    args=parser.parse_args()
    if os.environ.get("ROS_DOMAIN_ID") != "51":
        raise RuntimeError("mock joints must not enter live Go2 domain")
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from sensor_msgs.msg import JointState
    from std_msgs.msg import String
    from rclpy.qos import QoSProfile, DurabilityPolicy
    from visualization_msgs.msg import MarkerArray
    rclpy.init()
    node = rclpy.create_node("piper_l_synthetic_joint_source")
    pub = node.create_publisher(JointState, "/piper_l/control/joint_states", 10)
    timeline=None
    started=0.
    label='Waiting for full collision-checked paths'
    markers=None
    if args.animate:
        from .preview import PreviewTimeline
        from .preview_markers import scene_markers
        qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        markers=node.create_publisher(MarkerArray,'/piper_l/offline_preview/markers',qos)
        def load(message):
            nonlocal timeline,started
            try:
                value=json.loads(message.data)
                if value.get('mode')!='OFFLINE_TRAJECTORY_PREVIEW':
                    raise ValueError('not an offline preview')
                timeline=PreviewTimeline(value['cycles'])
                started=time.monotonic()
                node.get_logger().info('PLAYBACK READY: %.1fs three-class loop; visualization only'%timeline.duration)
            except (ValueError,KeyError,TypeError) as error:
                node.get_logger().error('Preview rejected: '+str(error))
        subscription=node.create_subscription(String,'/piper_l/offline_preview/plans',load,qos)
    def publish():
        msg = JointState()
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.name = [f"joint{i}" for i in range(1, 7)] + ["gripper"]
        nonlocal label
        joints=MOCK_JOINTS
        if timeline is not None:
            joints,label=timeline.sample(time.monotonic()-started)
        msg.position = list(joints) + [.08]
        pub.publish(msg)
        if markers is not None:
            markers.publish(scene_markers(label,node.get_clock().now().to_msg()))
    timer = node.create_timer(.04 if args.animate else .1, publish)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.destroy_timer(timer)
            node.destroy_node()
            rclpy.try_shutdown()
        except (KeyboardInterrupt, ExternalShutdownException):
            # launch may send a second SIGINT during local-only cleanup.
            pass


if __name__ == "__main__":
    main()
