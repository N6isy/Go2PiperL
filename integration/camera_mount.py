"""Camera-optical to Go2 body-frame geometry used by integration code."""

from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class CameraMount:
    """Measured camera pose relative to the temporary Go2 body reference."""

    forward_offset_m: float = 0.179
    lateral_offset_m: float = -0.009
    height_m: float = 0.420
    pitch_down_deg: float = 25.0

    def optical_to_body(
        self, position_camera_m: tuple[float, float, float]
    ) -> tuple[float, float, float]:
        """Return body (+forward, +left, +up) coordinates.

        RealSense optical coordinates are +X right, +Y down, +Z forward.
        """

        x_right, y_down, z_forward = position_camera_m
        pitch = math.radians(self.pitch_down_deg)
        forward_from_camera = (
            z_forward * math.cos(pitch) - y_down * math.sin(pitch)
        )
        up_from_camera = -(
            z_forward * math.sin(pitch) + y_down * math.cos(pitch)
        )
        return (
            self.forward_offset_m + forward_from_camera,
            self.lateral_offset_m - x_right,
            self.height_m + up_from_camera,
        )

    def forward_from_camera(
        self, position_camera_m: tuple[float, float, float]
    ) -> float:
        """Horizontal forward displacement from the camera optical center."""

        return self.optical_to_body(position_camera_m)[0] - self.forward_offset_m
