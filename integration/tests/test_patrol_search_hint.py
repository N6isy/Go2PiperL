"""Exercise actual explorer callbacks without ROS or robot commands."""

import ast
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock

import pytest
import yaml


INTEGRATION = Path(__file__).resolve().parents[1]
EXPLORER = Path('/home/liuzeqi/EAI/go2/go2_ros2_nav/src/dog-bot/'
                'go2_frontier_explorer/go2_frontier_explorer/bounded_coverage.py')


def callback(name):
    tree = ast.parse(EXPLORER.read_text())
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef)
               and n.name == 'BoundedCoverageExplorer')
    method = next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == name)
    namespace = {
        'inside_boundary': lambda p, boundary, margin: 0 <= p[0] <= 1 and 0 <= p[1] <= 1,
        'path_inside_boundary': lambda points, boundary, margin: all(
            0 <= p[0] <= 1 and 0 <= p[1] <= 1 for p in points),
        'Bool': NS,
        'GoalStatus': NS(STATUS_SUCCEEDED=4),
        'generate_boustrophedon_targets': Mock(return_value=[(0.5, 0.5)]),
    }
    exec(compile(ast.Module(body=[method], type_ignores=[]), str(EXPLORER), 'exec'), namespace)
    return namespace[name], namespace


def explorer(strict):
    node = NS(enforce_patrol_boundary=strict, boundary=[(0, 0), (1, 0), (1, 1), (0, 1)],
              boundary_selection_active=False, latest_map=object(), latest_costmap=object(),
              navigation_client=NS(server_is_ready=lambda: True),
              compute_path_client=NS(server_is_ready=lambda: True),
              require_initial_pose=False, stop_margin=0, boundary_margin=0.2,
              row_spacing=0.6, point_spacing=0.6, rolling_radius=1.2,
              state='stopped', reached_targets={}, complete_publisher=Mock(),
              _robot_position=lambda: (-0.01, 0.5), get_logger=lambda: Mock(),
              _cancel_active_goal=Mock(), _mark_current=Mock(), _send_navigation_goal=Mock())
    node._reject_start = lambda response, reason: NS(success=False, message=reason)
    return node


@pytest.mark.parametrize('strict,success', [(True, False), (False, True)])
def test_start_just_outside_search_region(strict, success):
    start, namespace = callback('_start_callback')
    node = explorer(strict)
    response = start(node, None, NS())
    assert response.success is success
    if success:
        assert 'search_hint' in response.message
        namespace['generate_boustrophedon_targets'].assert_called_once_with(
            node.boundary, 0.6, 0.6, 0.2)


@pytest.mark.parametrize('strict,stopped', [(True, True), (False, False)])
def test_watchdog_does_not_stop_at_approximate_frame(strict, stopped):
    watchdog, _ = callback('_boundary_watchdog')
    node = explorer(strict)
    node.state = 'running'
    watchdog(node)
    assert node._cancel_active_goal.called is stopped


@pytest.mark.parametrize('strict,points,status,allowed', [
    (False, [(-0.01, 0.5), (0.5, 0.5)], 4, True),
    (True, [(-0.01, 0.5), (0.5, 0.5)], 4, False),
    (False, [], 4, False),
    (False, [(0.5, 0.5)], 6, False),
])
def test_only_successful_nonempty_nav2_paths_can_be_dispatched(strict, points, status, allowed):
    result, _ = callback('_path_result')
    node = explorer(strict)
    node.state = 'running'
    poses = [NS(pose=NS(position=NS(x=x, y=y))) for x, y in points]
    result(node, NS(result=lambda: NS(status=status, result=NS(path=NS(poses=poses)))))
    assert node._send_navigation_goal.called is allowed


def test_task_config_opt_in_and_upstream_default_strict():
    config = yaml.safe_load((INTEGRATION / 'config/drop_return_navigation.yaml').read_text())
    assert config['go2_frontier_explorer']['ros__parameters']['enforce_patrol_boundary'] is False
    assert 'self.declare_parameter("enforce_patrol_boundary", True)' in EXPLORER.read_text()
