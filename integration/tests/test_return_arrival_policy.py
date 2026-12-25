"""Validate actual launch wiring without executing any launch actions."""
import importlib.util
import math
from pathlib import Path
from types import SimpleNamespace
import pytest
import yaml
from return_arrival_policy import basket_arrival_verified, validated_xy_tolerance

ROOT = Path(__file__).parents[1]


def test_ten_centimeter_basket_arrival_rejects_old_coarse_success():
    assert basket_arrival_verified(.099, .20, .10)
    assert not basket_arrival_verified(.15, .20, .10)
    assert basket_arrival_verified(.15, .20)  # Legacy/patrol defaults unchanged.
    assert not basket_arrival_verified(.05, .36, .10)


@pytest.mark.parametrize('value', [0, -.1, .049, .251, math.nan, math.inf])
def test_invalid_precision_cannot_authorize_arrival(value):
    with pytest.raises(ValueError):
        validated_xy_tolerance(value)


@pytest.mark.parametrize('distance,heading', [(math.inf,0), (0,math.nan), (-.1,0), (0,-.1)])
def test_invalid_pose_error_is_not_arrival(distance, heading):
    assert not basket_arrival_verified(distance, heading, .10)


@pytest.mark.parametrize('configured', ['0.10', '0.25'])
def test_real_launch_setup_routes_tolerance_to_controller_only(monkeypatch, configured):
    pytest.importorskip('launch_ros')
    spec = importlib.util.spec_from_file_location('arrival_launch_test', ROOT/'nav2_return_stack.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    monkeypatch.setattr(module, 'get_package_share_directory', lambda _: '/tmp/launch_spec_only')
    # Capture constructors, never execute any Node or ExecuteProcess action.
    monkeypatch.setattr(module, 'Node', lambda **kw: kw)
    monkeypatch.setattr(module, 'ExecuteProcess', lambda **kw: kw)
    configurations = {'speed': '.12', 'angular_speed': '.30',
                      'goal_xy_tolerance': configured,
                      'planner_params_file': 'planner.yaml',
                      'controller_params_file': 'controller.yaml',
                      'nav_to_pose_bt_xml': 'tree.xml'}
    actions = module.setup(SimpleNamespace(launch_configurations=configurations))
    controller = next(action for action in actions if action.get('name') == 'controller_server')
    overrides = controller['parameters'][1]
    assert overrides['general_goal_checker.xy_goal_tolerance'] == float(configured)
    assert overrides['FollowPath.desired_linear_vel'] == .12
    assert overrides['FollowPath.rotate_to_heading_angular_vel'] == .30


def test_precision_is_scoped_to_basket_launcher_not_patrol():
    script = (ROOT/'run_commissioning_return_only.sh').read_text()
    assert 'BASKET_GOAL_XY_TOLERANCE="0.18"' in script
    assert 'goal_xy_tolerance:="\'$BASKET_GOAL_XY_TOLERANCE\'"' in script
    assert script.count('--basket-arrival-tolerance "\'$BASKET_GOAL_XY_TOLERANCE\'"') == 2
    assert 'BASKET_STOP_DEPTH="0.30"' in script
    assert '--map-staging-edge-reacquire' in script
    entry = (ROOT/'run_integrated_real_task.sh').read_text()
    assert 'goal_xy_tolerance:=' not in entry
    base = yaml.safe_load((ROOT/'config/drop_return_controller.yaml').read_text())
    assert base['controller_server']['ros__parameters']['general_goal_checker']['xy_goal_tolerance'] == .25
    main_launch = (ROOT/'return_to_drop_navigation.launch.py').read_text()
    assert '"goal_xy_tolerance": LaunchConfiguration("goal_xy_tolerance")' in main_launch
    assert 'DeclareLaunchArgument("goal_xy_tolerance", default_value="0.25")' in main_launch
