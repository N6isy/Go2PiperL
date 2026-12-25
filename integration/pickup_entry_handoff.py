"""Read a current-run, atomic vision confirmation (never a motion command)."""
import json
from pathlib import Path


def confirmed_target(path):
    if not path:
        return None
    try:
        result = json.loads(Path(path).read_text(encoding="utf-8"))
        name = result.get("class_name")
        if (name in ("yellow_cube", "zucchini", "bowl")
                and result.get("motion_output") is False
                and int(result.get("confirmed_frames", 0)) >= 3):
            return name
    except (OSError, ValueError, TypeError):
        pass
    return None
