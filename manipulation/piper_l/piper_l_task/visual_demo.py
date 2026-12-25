"""Plan three synthetic tasks, then publish ONLY an offline animation queue."""
import json
import os
from pathlib import Path
import subprocess
import sys


def main():
    if os.environ.get('ROS_DOMAIN_ID')!='51':
        raise RuntimeError('preview must remain isolated from live robot domain')
    cycles=[]
    for name in ('yellow_cube','zucchini','bowl'):
        print('PLANNING OFFLINE PREVIEW: '+name,flush=True)
        command=[sys.executable,'-m','piper_l_task.cli','moveit-plan','--target-class',name,
                 '--include-release','--include-trajectories']
        result=subprocess.run(command,capture_output=True,text=True,timeout=45)
        if result.returncode:
            raise RuntimeError('preview planning failed; no animation sent:\n'+result.stdout+result.stderr)
        cycle=json.loads(result.stdout)
        cycle['class_name']=name
        cycles.append(cycle)
    payload={'mode':'OFFLINE_TRAJECTORY_PREVIEW','physics_simulated':False,'cycles':cycles}
    output=Path(__file__).parents[1]/'output'
    output.mkdir(exist_ok=True)
    (output/'preview_plans.json').write_text(json.dumps(payload,indent=2))
    from .preview import PreviewTimeline
    PreviewTimeline(cycles)  # Validate before any offline playback publication.
    import rclpy
    from rclpy.qos import QoSProfile, DurabilityPolicy
    from rclpy.executors import ExternalShutdownException
    from std_msgs.msg import String
    rclpy.init()
    node=rclpy.create_node('piper_l_visual_preview_loader')
    pub=node.create_publisher(String,'/piper_l/offline_preview/plans',
                             QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    pub.publish(String(data=json.dumps(payload)))
    print('ALL THREE PLANNED: RViz preview is looping; NO contact/gripper physics.',flush=True)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt,ExternalShutdownException):
        pass
    finally:
        try:
            node.destroy_node();rclpy.try_shutdown()
        except (KeyboardInterrupt,ExternalShutdownException):
            pass


if __name__=='__main__':
    main()
