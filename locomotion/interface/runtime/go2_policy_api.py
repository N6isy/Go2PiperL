#!/usr/bin/env python3
"""Public Python API for velocity-controlled Go2 policy deployment.

Importing this module performs no network or robot operation.  Construct a
controller with :func:`create_controller`, then call ``command(vx, wz)``.
"""

from __future__ import annotations

from pathlib import Path
import sys
from typing import Optional


PROJECT_ROOT = Path(__file__).resolve().parent
LOCAL_DEPENDENCIES = PROJECT_ROOT / ".python_deps"
if LOCAL_DEPENDENCIES.is_dir():
    sys.path.insert(0, str(LOCAL_DEPENDENCIES))

from run_go2_policy import build_config  # noqa: E402
from sim2real.controller import (  # noqa: E402
    ControlStatus,
    Go2PolicyController,
    StatusCallback,
    VelocityCommand,
)


def create_controller(
    *,
    safety_confirmed: bool,
    command_timeout_s: float = 0.5,
    on_status: Optional[StatusCallback] = None,
) -> Go2PolicyController:
    """Create a controller using the audited settings in ``run_go2_policy.py``.

    ``safety_confirmed=True`` is a programmatic acknowledgement that the
    configured control mode's physical safety requirements are already met.
    It replaces the old per-stage terminal phrases; it does not disable any
    gate, link, posture, temperature, joint, action, or watchdog check.
    """
    return Go2PolicyController(
        build_config(),
        safety_confirmed=safety_confirmed,
        command_timeout_s=command_timeout_s,
        on_status=on_status,
    )


__all__ = [
    "ControlStatus",
    "Go2PolicyController",
    "VelocityCommand",
    "create_controller",
]
