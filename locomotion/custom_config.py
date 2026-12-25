from __future__ import annotations

import copy
import os
import shutil
from functools import lru_cache
from pathlib import Path
from typing import Any

import yaml


SUPPORTED_ROBOTS = (
    "unitree_a1",
    "unitree_b2",
    "unitree_go2",
    "unitree_g1",
    "unitree_h1",
    "unitree_go2w",
    "unitree_b2_piper",
)
SUPPORTED_TERRAINS = ("random", "ATEC-A", "ATEC-D")
SUPPORTED_POLICIES = ("mlp", "act")

_COMPONENT_FIELDS = {"robot", "terrain", "policy"}
_TOP_LEVEL_FIELDS = _COMPONENT_FIELDS | {"train", "play"}


def _default_config_path() -> Path:
    return Path(__file__).resolve().parent / "config.yaml"


def _config_path() -> Path:
    override = os.environ.get("ROBOT_LAB_CONFIG")
    if override:
        return Path(override).expanduser().resolve()
    return _default_config_path()


def _deep_merge(base: dict[str, Any], override: dict[str, Any]) -> dict[str, Any]:
    merged = copy.deepcopy(base)
    for key, value in override.items():
        if key in _COMPONENT_FIELDS:
            merged[key] = copy.deepcopy(value)
        elif isinstance(value, dict) and isinstance(merged.get(key), dict):
            merged[key] = _deep_merge(merged[key], value)
        else:
            merged[key] = copy.deepcopy(value)
    return merged


def _read_yaml(path: Path) -> dict[str, Any]:
    if not path.exists():
        raise FileNotFoundError(f"Robot Lab config does not exist: {path}")
    with path.open("r", encoding="utf-8") as f:
        data = yaml.safe_load(f) or {}
    if not isinstance(data, dict):
        raise TypeError(f"{path} must contain a YAML mapping at the top level.")
    unknown_fields = set(data) - _TOP_LEVEL_FIELDS
    if unknown_fields:
        raise ValueError(f"{path} contains unsupported top-level fields: {sorted(unknown_fields)}")
    return data


def _load_config(path: Path) -> dict[str, Any]:
    path = path.expanduser().resolve()
    default_path = _default_config_path().resolve()
    data = _read_yaml(path)
    if path == default_path:
        return data
    return _deep_merge(_read_yaml(default_path), data)


@lru_cache(maxsize=1)
def get_robot_lab_config() -> dict[str, Any]:
    config = _load_config(_config_path())
    unknown_fields = set(config) - _TOP_LEVEL_FIELDS
    missing_fields = _TOP_LEVEL_FIELDS - set(config)
    if unknown_fields or missing_fields:
        details = []
        if unknown_fields:
            details.append(f"unknown fields: {sorted(unknown_fields)}")
        if missing_fields:
            details.append(f"missing fields: {sorted(missing_fields)}")
        raise ValueError(
            f"{_config_path()} must contain exactly robot/terrain/policy/train/play; " + ", ".join(details)
        )
    for field in _COMPONENT_FIELDS:
        section = config[field]
        if not isinstance(section, dict) or not section.get("name"):
            raise ValueError(f"{_config_path()}: {field}.name is required.")
    return config


def get_robot_lab_config_path() -> Path:
    return _config_path()


def get_robot_lab_config_source_paths() -> list[Path]:
    active_path = _config_path()
    default_path = _default_config_path().resolve()
    if active_path == default_path:
        return [default_path]
    return [default_path, active_path]


def set_active_task_name(task_name: str | None) -> None:
    if task_name:
        os.environ["ROBOT_LAB_TASK"] = task_name


def get_active_task_name() -> str | None:
    return os.environ.get("ROBOT_LAB_TASK")


def parse_task_components(task_name: str | None) -> dict[str, str]:
    """Parse composed task names: <robot>_<terrain>_<policy>."""
    if not task_name:
        return {}
    task_name = task_name.split(":")[-1]
    parts = task_name.rsplit("_", 1)
    if len(parts) != 2 or parts[1] not in SUPPORTED_POLICIES:
        return {}
    robot_terrain, policy = parts

    for robot in sorted(SUPPORTED_ROBOTS, key=len, reverse=True):
        prefix = f"{robot}_"
        if robot_terrain.startswith(prefix):
            terrain = robot_terrain[len(prefix):]
            if terrain in SUPPORTED_TERRAINS:
                return {"robot": robot, "terrain": terrain, "policy": policy}
    return {}


def validate_composed_task(task_name: str | None) -> dict[str, str]:
    """Validate a composed task and its terrain config before Isaac Sim starts."""
    if not task_name:
        raise ValueError("A task is required. Expected <robot>_<terrain>_<policy>.")

    components = parse_task_components(task_name)
    if not components:
        raise ValueError(
            f"Unsupported task '{task_name}'. Expected a registered <robot>_<terrain>_<policy> combination."
        )

    for component in ("robot", "terrain", "policy"):
        configured_name = str(get_config_value(f"{component}.name", ""))
        if configured_name != components[component]:
            raise ValueError(
                f"Task {component} '{components[component]}' does not match config {component} "
                f"'{configured_name}' in {get_robot_lab_config_path()}."
            )
    return components


def get_task_components(task_name: str | None = None) -> dict[str, str]:
    components = parse_task_components(task_name or get_active_task_name())
    if components:
        return components
    return {
        "robot": str(get_config_value("robot.name", "")),
        "terrain": str(get_config_value("terrain.name", "")),
        "policy": str(get_config_value("policy.name", "mlp")),
    }


def save_robot_lab_config_snapshot(output_dir: str | os.PathLike[str]) -> None:
    output_path = Path(output_dir)
    output_path.mkdir(parents=True, exist_ok=True)

    active_path = get_robot_lab_config_path()
    source_paths = get_robot_lab_config_source_paths()
    source_output_path = output_path / "config_sources"
    source_output_path.mkdir(parents=True, exist_ok=True)

    copied_sources: list[str] = []
    for index, source_path in enumerate(source_paths):
        if not source_path.exists():
            continue
        source_copy_path = source_output_path / f"{index:02d}_{source_path.name}"
        shutil.copy2(source_path, source_copy_path)
        copied_sources.append(str(source_copy_path.relative_to(output_path)))
        if source_path == active_path:
            shutil.copy2(source_path, output_path / "config_source.yaml")

    with (output_path / "config_effective.yaml").open("w", encoding="utf-8") as f:
        yaml.safe_dump(get_robot_lab_config(), f, allow_unicode=True, sort_keys=False)

    manifest = {
        "active_config": str(active_path),
        "source_configs": [str(path) for path in source_paths],
        "copied_source_configs": copied_sources,
        "effective_config": "config_effective.yaml",
    }
    with (output_path / "config_manifest.yaml").open("w", encoding="utf-8") as f:
        yaml.safe_dump(manifest, f, allow_unicode=True, sort_keys=False)


def get_config_value(path: str, default: Any = None) -> Any:
    value: Any = get_robot_lab_config()
    for key in path.split("."):
        if not isinstance(value, dict) or key not in value:
            return default
        value = value[key]
    return copy.deepcopy(value)


def get_config_section(path: str) -> dict[str, Any]:
    value = get_config_value(path, {})
    return value if isinstance(value, dict) else {}


def as_tuple(value: Any, default: tuple[Any, ...]) -> tuple[Any, ...]:
    if value is None:
        return default
    if isinstance(value, tuple):
        return value
    if isinstance(value, list):
        return tuple(value)
    return default


def as_bool(value: Any, default: bool = False) -> bool:
    if value is None:
        return default
    return bool(value)
