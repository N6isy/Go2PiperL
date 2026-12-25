import json

import numpy as np

from integration.lidar_fault_record import write_lidar_record


def test_record_retains_original_cloud_and_both_poses(tmp_path):
    points = np.array([[2,3,.5], [2,4,.2]], dtype=np.float32)
    path = write_lidar_record(points, body_pose=(1,3,.5,np.pi/2),
                              cloud_pose=(1,3,.5,0), metadata={'clearance_m':.02},
                              directory=tmp_path)
    data = json.loads(path.read_text())
    assert data['clearance_m'] == .02
    assert data['body_pose_at_cloud_receive'] == [1,3,.5,0]
    with np.load(tmp_path / data['point_file']) as saved:
        np.testing.assert_array_equal(saved['points_odom'], points)
        np.testing.assert_allclose(saved['points_body'][0], [0,-1,0], atol=1e-6)
