"""Check the production arm-state gate without importing ROS or commanding Go2."""
import ast
from pathlib import Path
from types import SimpleNamespace

import pytest


@pytest.mark.parametrize("empty,synthetic,empty_ready,held_ready,expected", [
    (True, False, True, False, True),
    (True, False, False, True, False),
    (True, True, False, True, False),
    (False, False, True, False, False),
    (False, False, False, True, True),
    (False, True, False, False, True),
])
def test_required_arm_state(empty, synthetic, empty_ready, held_ready, expected):
    path = Path(__file__).resolve().parents[1] / "return_payload_to_drop_zone.py"
    tree = ast.parse(path.read_text())
    method = next(node for node in ast.walk(tree)
                  if isinstance(node, ast.FunctionDef) and node.name == "required_arm_ready")
    scope = {}
    exec(compile(ast.Module(body=[method], type_ignores=[]), str(path), "exec"), scope)
    node = SimpleNamespace(post_drop_empty=empty, commissioning_no_payload=synthetic,
                           base_only_fixed_arm=False,
                           empty_ready=lambda: empty_ready, payload_ready=lambda: held_ready)
    assert scope["required_arm_ready"](node) is expected
    # Both the pre-goal check and live state callback must use this same gate.
    for name in ("_arm_callback",):
        callback = next(n for n in ast.walk(tree)
                        if isinstance(n, ast.FunctionDef) and n.name == name)
        assert any(isinstance(n, ast.Attribute) and n.attr == "required_arm_ready"
                   for n in ast.walk(callback))
    source = path.read_text()
    assert "if not self.required_arm_ready():" in source
