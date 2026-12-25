"""Independent URDF forward-kinematics check; no ROS or motion dependency."""
from pathlib import Path
import math
import xml.etree.ElementTree as ET
import numpy as np
from d1_fixed_wrist_demo import gesture_sequence


def rotation(axis, angle):
    x,y,z=axis
    skew=np.array([[0,-z,y],[z,0,-x],[-y,x,0]])
    return np.eye(3)+math.sin(angle)*skew+(1-math.cos(angle))*(skew@skew)


def tcp(q):
    urdf=Path(__file__).parents[2]/'manipulation/src/d1_description/urdf/d1_description.urdf'
    joints={j.find('child').get('link'):j for j in ET.parse(urdf).getroot().findall('joint')}
    chain=[]; link='tcp_link'
    while link in joints:
        joint=joints[link]; chain.insert(0,joint); link=joint.find('parent').get('link')
    values=dict(zip(('Joint'+str(i) for i in range(6)),q))
    matrix=np.eye(4)
    for joint in chain:
        origin=joint.find('origin'); transform=np.eye(4)
        transform[:3,3]=[float(v) for v in origin.get('xyz','0 0 0').split()]
        roll,pitch,yaw=[float(v) for v in origin.get('rpy','0 0 0').split()]
        transform[:3,:3]=(rotation((0,0,1),yaw)@rotation((0,1,0),pitch)@rotation((1,0,0),roll))
        matrix=matrix@transform
        if joint.get('name') in values:
            turn=np.eye(4)
            turn[:3,:3]=rotation(tuple(float(v) for v in joint.find('axis').get('xyz').split()),values[joint.get('name')])
            matrix=matrix@turn
    return matrix


def test_new_front_pose_is_farther_with_preserved_orientation():
    current=[0,0,0,0,0,math.radians(4)]
    old=tcp([math.radians(v) for v in (0,15,-5,0,10,4)])
    new=tcp(gesture_sequence(current,'front')[-1][1])
    assert .04 < new[0,3]-old[0,3] < .05
    assert abs(new[2,3]-old[2,3]) < .018
    np.testing.assert_allclose(new[:3,:3],old[:3,:3],atol=1e-6)


def test_side_facing_candidate_points_gripper_right_without_more_base_rotation():
    current=[0.,0.,0.,0.,0.,math.radians(5.)]
    old=tcp(gesture_sequence(current,'right',side_reach_profile='compact')[0][1])
    stages=gesture_sequence(current,'right',side_reach_profile='side-facing')
    assert stages[-1][0]=='side_facing'
    q=stages[-1][1]; new=tcp(q)
    assert q[0]==math.radians(25.) and q[5]==current[5]
    # URDF tcp_fixed_joint documents +Z as the wrist-to-fingertips axis.
    forward=new[:3,2]
    yaw=math.degrees(math.atan2(forward[1],forward[0]))
    assert -95. < yaw < -85.
    assert new[1,3] < old[1,3]-.10
    assert abs(new[2,3]-old[2,3]) < .015
    assert all(abs(p[0]) <= math.radians(30.) for _,p in stages)
    import pytest
    with pytest.raises(ValueError,match='right-only'):
        gesture_sequence(current,'left',side_reach_profile='side-facing')


def test_ground_facing_candidate_checks_gripper_and_camera_not_only_yaw():
    current=[0.,0.,0.,0.,0.,math.radians(5.4)]
    stages=gesture_sequence(current,'right',side_reach_profile='ground-facing')
    q=stages[-1][1]; t=tcp(q)
    assert stages[-1][0]=='ground_facing'
    assert q[0]==math.radians(25.) and q[5]==current[5]
    model=ET.parse(Path(__file__).parents[2]/'manipulation/src/d1_description/urdf/d1_description.urdf').getroot()
    origin=model.find("link[@name='Link6']/visual[@name='wrist_camera_d435i']/origin")
    r,p,y=map(float,origin.get('rpy').split())
    camera_rotation=rotation((0,0,1),y)@rotation((0,1,0),p)@rotation((1,0,0),r)
    camera_forward=(t[:3,:3]@camera_rotation)[:,2]
    assert t[2,2] < -math.cos(math.radians(12.))
    assert camera_forward[2] < -math.cos(math.radians(20.))
    assert t[1,3] < -.12 and t[2,3] > .10


def test_task_uses_30cm_stop_without_changing_emergency_depth():
    from basket_alignment_policy import BasketAlignmentConfig
    root=Path(__file__).parents[1]
    source=(root/'run_commissioning_return_only.sh').read_text()
    assert 'BASKET_STOP_DEPTH="0.30"' in source
    assert '--stop-depth 0.35' not in source
    assert BasketAlignmentConfig().emergency_stop_depth_m == .18


def test_opt_in_farther_candidate_preserves_height_and_orientation():
    current = [0., 0., 0., 0., 0., math.radians(2.4)]
    old = tcp(gesture_sequence(current, 'front')[-1][1])
    candidate = gesture_sequence(current, 'front', 'farther')[-1][1]
    new = tcp(candidate)
    assert .075 < new[0,3] - old[0,3] < .080
    assert abs(new[2,3] - old[2,3]) < .003
    assert abs(new[1,3] - old[1,3]) < .0001
    np.testing.assert_allclose(new[:3,:3], old[:3,:3], atol=2e-6)
    assert candidate[5] == current[5]
    # Check nominal model limits; this is NOT a collision or live planning test.
    root = ET.parse(Path(__file__).parents[2] /
                    'manipulation/src/d1_description/urdf/d1_description.urdf').getroot()
    for i, q in enumerate(candidate):
        limit = root.find(f"joint[@name='Joint{i}']/limit")
        assert float(limit.get('lower')) <= q <= float(limit.get('upper'))


def test_farther_candidate_does_not_replace_verified_default_or_pickup():
    import pytest
    current = [0., 0., 0., 0., 0., .04]
    default = gesture_sequence(current, 'front')
    candidate = gesture_sequence(current, 'front', 'farther')
    assert default == gesture_sequence(current, 'front', 'verified')
    assert default[:3] == candidate[:3]
    assert default[-1][1][:5] == [math.radians(v) for v in (0.,25.,-15.,0.,10.)]
    assert candidate[-1][1][:5] == [math.radians(v) for v in (0.,50.,-60.,0.,30.)]
    for invalid in ('left', 'right'):
        with pytest.raises(ValueError, match='front-only'):
            gesture_sequence(current, invalid, 'farther')
    with pytest.raises(ValueError, match='unknown front reach profile'):
        gesture_sequence(current, 'front', 'typo')


def test_farther_profile_is_explicitly_selected_and_planning_is_still_default():
    source = (Path(__file__).parents[1] / 'd1_fixed_wrist_demo.py').read_text()
    assert "default='verified'" in source
    assert "goal.planning_options.plan_only=True" in source
    assert "if not args.execute:" in source
    assert 'args.front_reach_profile, args.side_reach_profile)' in source
    assert "parser.error('farther profile requires a front gesture, not check/preparation')" in source


def test_three_cycle_placement_explicitly_selects_confirmed_farther_profile():
    root = Path(__file__).parents[1]
    source = (root / 'run_integrated_real_task.sh').read_text()
    assert 'FIXED_WRIST_FRONT_REACH_PROFILE="farther"' in source
    assert '--front-reach-profile "$FIXED_WRIST_FRONT_REACH_PROFILE" --execute' in source
    assert '--confirm FIXED_WRIST_EMPTY_DEMO >>"$RETURN_LOG"' in source
    # The selected profile applies only to the fixed-wrist FRONT placement,
    # after navigation and the read-only standing-still check succeeded.
    start = source.index('if [[ $child_status -eq 0 && "$base_only_fixed_arm" == true ]]')
    front = source.index('--front-reach-profile "$FIXED_WRIST_FRONT_REACH_PROFILE"', start)
    assert source.index('"$SCRIPT_DIR/run_fixed_wrist_demo.sh" --gesture front', start) < front
    gateway = (root / 'go2_sport_task_gateway.py').read_text()
    assert '--front-reach-profile' not in gateway
