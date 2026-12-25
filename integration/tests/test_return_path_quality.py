import math
from types import SimpleNamespace as NS

from return_path_quality import holonomic_forward_samples, profile_route, reverse_start_clearance_ok


def test_forward_and_reverse_route_profiles():
    forward = profile_route([(0, 0, 0), (0.1, 0, 0), (0.2, 0, 0)])
    assert forward.first_direction == "forward"
    assert forward.reverse_m == 0
    assert forward.direction_switches == 0

    reverse = profile_route([(0, 0, 0), (-0.1, 0, 0), (-0.2, 0, 0)])
    assert reverse.first_direction == "reverse"
    assert math.isclose(reverse.reverse_m, 0.2)
    assert reverse.direction_switches == 0


def test_direction_switch_is_counted_once():
    route = profile_route([(0, 0, 0), (-0.1, 0, 0), (0, 0, 0)])
    assert route.first_direction == "reverse"
    assert math.isclose(route.reverse_m, 0.1)
    assert route.direction_switches == 1


def test_tiny_steps_do_not_create_false_reversal():
    route = profile_route([(0, 0, 0), (-0.001, 0, 0), (0.1, 0, 0)])
    assert route.first_direction == "forward"
    assert route.direction_switches == 0


def test_reverse_start_requires_finite_clearance():
    reverse = profile_route([(0, 0, 0), (-0.1, 0, 0)])
    forward = profile_route([(0, 0, 0), (0.1, 0, 0)])
    assert reverse_start_clearance_ok(forward, None, 0.9)
    assert not reverse_start_clearance_ok(reverse, None, 0.9)
    assert not reverse_start_clearance_ok(reverse, math.nan, 0.9)
    assert not reverse_start_clearance_ok(reverse, 0.89, 0.9)
    assert reverse_start_clearance_ok(reverse, 0.9, 0.9)


def test_holonomic_unoriented_navfn_path_travelling_west_is_forward():
    # NavfnPlanner leaves intermediate orientations at (0,0,0,1) while goal has final yaw.
    poses = [
        NS(pose=NS(position=NS(x=1.6, y=0.0), orientation=NS(x=0.0, y=0.0, z=0.0, w=1.0))),
        NS(pose=NS(position=NS(x=0.8, y=0.0), orientation=NS(x=0.0, y=0.0, z=0.0, w=1.0))),
        NS(pose=NS(position=NS(x=0.0, y=0.0), orientation=NS(x=0.0, y=0.0, z=-0.7071068, w=0.7071068))),
    ]
    route = profile_route(holonomic_forward_samples(NS(poses=poses)))
    assert math.isclose(route.length_m, 1.6)
    assert route.reverse_m == 0.0
    assert route.direction_switches == 0
    assert route.first_direction == "forward"
