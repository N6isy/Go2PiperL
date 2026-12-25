"""Persist radar evidence without changing the clearance/STOP decision."""
from datetime import datetime
import json
from pathlib import Path

import numpy as np

from lidar_turn_clearance import odom_points_to_body


def write_lidar_record(points, *, body_pose, cloud_pose, metadata, directory=None):
    destination = Path(directory) if directory else Path(__file__).resolve().parent / "output/lidar_faults"
    destination.mkdir(parents=True, exist_ok=True)
    stem = destination / datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    xyz = np.asarray(points, dtype=np.float32).reshape(-1, 3)
    x, y, z, yaw = body_pose
    body = odom_points_to_body(xyz, robot_x_m=x, robot_y_m=y,
                               robot_z_m=z, robot_yaw_rad=yaw)
    np.savez_compressed(stem.with_suffix('.npz'), points_odom=xyz, points_body=body)
    record = dict(metadata, body_pose=list(body_pose),
                  body_pose_at_cloud_receive=None if cloud_pose is None else list(cloud_pose),
                  point_count=len(xyz), point_file=stem.with_suffix('.npz').name)
    stem.with_suffix('.json').write_text(json.dumps(record, indent=2, allow_nan=False) + '\n')
    return stem.with_suffix('.json')
