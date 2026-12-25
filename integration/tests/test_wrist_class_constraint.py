"""Exercise the production selector method without ROS, cameras or inference."""
import ast
from pathlib import Path
from types import SimpleNamespace

import pytest


def selector():
    source = Path(__file__).resolve().parents[2] / "manipulation/src/d1_manipulation/scripts/detect_target_server.py"
    tree = ast.parse(source.read_text())
    server = next(node for node in tree.body if isinstance(node, ast.ClassDef) and node.name == "DetectTargetServer")
    method = next(node for node in server.body if isinstance(node, ast.FunctionDef) and node.name == "_match")
    selected = []
    def diagnostics(_detections, _center, _distance, allowed, _confidence):
        selected.append(tuple(allowed))
        return []
    def match(_detections, _center, _hint, _distance, allowed, _confidence):
        selected.append(tuple(allowed))
        return SimpleNamespace(detection=SimpleNamespace(class_name=allowed[0]))
    namespace = {"target_detection_diagnostics": diagnostics, "match_target_detection": match}
    exec(compile(ast.Module(body=[method], type_ignores=[]), str(source), "exec"), namespace)
    node = SimpleNamespace(_allowed_target_classes=("yellow_cube", "zucchini", "bowl"),
                           _max_optical_center_mask_distance_px=200, _minimum_target_confidence=0.7,
                           _point_in_frame=lambda *_: (0, 0, 1),
                           get_logger=lambda: SimpleNamespace(warning=lambda *_: None))
    return node, namespace["_match"], selected


@pytest.mark.parametrize("expected", ["yellow_cube", "zucchini", "bowl"])
def test_only_expected_class_reaches_wrist_selector(expected):
    node, match, selected = selector()
    info = SimpleNamespace(k=[1, 0, 320, 0, 1, 240])
    response = match(node, None, "optical", info, [], expected)
    assert response.detection.class_name == expected
    assert selected == [(expected,), (expected,)]


def test_unknown_class_is_rejected_before_matching():
    node, match, selected = selector()
    with pytest.raises(ValueError):
        match(node, None, "optical", None, [], "other")
    assert not selected
