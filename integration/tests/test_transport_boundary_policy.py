import ast
import math
from pathlib import Path
from types import SimpleNamespace
import pytest
from integration.transport_boundary_policy import within_transport_boundary, EMPTY_ENTRY_TOLERANCE_M


POLYGON=[(.7,1.45),(.7,-2.75),(-2.15,-2.75),(-2.15,1.45)]


def test_recorded_22_mm_exterior_sample_only_allowed_with_small_tolerance():
    assert not within_transport_boundary(-2.172,.049,POLYGON)
    assert within_transport_boundary(-2.172,.049,POLYGON,.05)
    assert not within_transport_boundary(-2.201,.049,POLYGON,.05)


def test_corner_margin_is_distance_not_expanded_square():
    assert within_transport_boundary(-2.18,1.48,POLYGON,.05)
    assert not within_transport_boundary(-2.19,1.49,POLYGON,.05)


@pytest.mark.parametrize('x,y,margin',[(math.nan,0,.05),(0,math.inf,.05),(0,0,-.1),(0,0,.1)])
def test_invalid_or_excessive_margin_rejected(x,y,margin):
    assert not within_transport_boundary(x,y,POLYGON,margin)


def test_empty_entry_only_and_all_three_checks_use_same_policy():
    source=(Path(__file__).resolve().parents[1]/'return_payload_to_drop_zone.py').read_text()
    tree=ast.parse(source)
    method=next(n for n in ast.walk(tree) if isinstance(n,ast.FunctionDef) and n.name=='_transport_point_allowed')
    scope={'math':math,'within_transport_boundary':within_transport_boundary,'EMPTY_ENTRY_TOLERANCE_M':EMPTY_ENTRY_TOLERANCE_M}
    exec(compile(ast.Module(body=[method],type_ignores=[]),'<boundary>','exec'),scope)
    node=SimpleNamespace(transport_boundary=POLYGON,post_drop_empty=True,patrol_entry_radius_m=.4)
    assert scope['_transport_point_allowed'](node,-2.172,.049)
    node.post_drop_empty=False
    assert not scope['_transport_point_allowed'](node,-2.172,.049)
    node.post_drop_empty=True;node.patrol_entry_radius_m=None
    assert not scope['_transport_point_allowed'](node,-2.172,.049)
    # Full-lab unbounded mode: empty/None boundary permits finite coordinates and rejects non-finite ones.
    node.transport_boundary=[]
    assert scope['_transport_point_allowed'](node,4.2,-3.8)
    assert not scope['_transport_point_allowed'](node,math.nan,0.0)
    node.transport_boundary=None
    assert scope['_transport_point_allowed'](node,-5.0,2.5)
    assert not scope['_transport_point_allowed'](node,0.0,math.inf)
    for name in ('execute_navigation','_plan_callback','_boundary_watchdog'):
        function=next(n for n in ast.walk(tree) if isinstance(n,ast.FunctionDef) and n.name==name)
        assert '_transport_point_allowed' in ast.unparse(function)
