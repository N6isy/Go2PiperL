"""Stable public interface for Go2 real-robot policy control."""

from .go2_control import (
    Go2ControlConfig,
    Go2LocomotionInterface,
    create_go2_controller,
)

__all__ = [
    "Go2ControlConfig",
    "Go2LocomotionInterface",
    "create_go2_controller",
]
