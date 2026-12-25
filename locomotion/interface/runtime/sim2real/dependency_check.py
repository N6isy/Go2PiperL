"""Verify the pinned project-local runtime without contacting a package index."""

from __future__ import annotations

from importlib.metadata import distributions
from pathlib import Path
import sys


EXPECTED = {
    "numpy": "2.2.6",
    "cyclonedds": "0.10.2",
    "mujoco": "3.3.6",
}


def main() -> int:
    project_root = Path(__file__).resolve().parents[1]
    dependency_dir = project_root / ".python_deps"
    installed = {
        distribution.metadata["Name"].lower(): distribution.version
        for distribution in distributions(path=[str(dependency_dir)])
    }
    mismatches = {
        name: {"expected": expected, "actual": installed.get(name)}
        for name, expected in EXPECTED.items()
        if installed.get(name) != expected
    }
    if mismatches:
        print(f"项目本地依赖缺失或版本不匹配: {mismatches}", file=sys.stderr)
        return 1
    sys.path.insert(0, str(dependency_dir))
    try:
        import cyclonedds  # noqa: F401
        import mujoco  # noqa: F401
        import numpy  # noqa: F401
    except Exception as exc:
        print(f"项目本地依赖无法导入: {exc}", file=sys.stderr)
        return 1
    print("项目本地依赖检查通过")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
