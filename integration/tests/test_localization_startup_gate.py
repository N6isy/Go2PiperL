"""Pure startup rules; no DDS initialization and no motion interfaces."""
import ast
import math
from pathlib import Path


source = Path(__file__).resolve().parents[1] / "check_return_localization.py"
tree = ast.parse(source.read_text())
scope = {"math": math}
definitions = [node for node in tree.body
               if isinstance(node, (ast.ClassDef, ast.FunctionDef))
               and node.name in {"StableReadiness", "near_fixed_start"}]
exec(compile(ast.Module(body=definitions, type_ignores=[]), str(source), "exec"), scope)


def test_stability_restarts_after_missing_data():
    gate = scope["StableReadiness"](3)
    assert not gate.observe(True, 0)
    assert not gate.observe(True, 2)
    assert not gate.observe(False, 2.5)
    assert not gate.observe(True, 3)
    assert not gate.observe(True, 5)
    assert gate.observe(True, 6)


def test_fixed_start_wraps_yaw_but_rejects_wrong_location():
    near = scope["near_fixed_start"]
    assert near((0, 0, -179), (0, 0, 179))
    assert not near((1, 0, 179), (0, 0, 179))
    assert not near((0, 0, 90), (0, 0, 179))
    assert not near((math.nan, 0, 179), (0, 0, 179))
