"""Validate saved aligned RGB-D records without a camera, network or driver.

NPZ keys: color_bgr uint8 HxWx3, depth_u16 uint16 HxW. Metadata is a
separate JSON; depth must already be aligned to the saved color intrinsics.
This is record validation/backprojection, NOT object recognition.
"""
from pathlib import Path
import math
import numpy as np


def validate_record(path, metadata):
    if metadata.get("schema_version") != 1 or metadata.get("aligned_to") != "color":
        raise ValueError("version 1 aligned-to-color RGB-D required")
    if metadata.get("frame_id") != "piper_l_camera_color_optical_frame":
        raise ValueError("explicit new wrist optical frame required")
    if metadata.get("depth_encoding") != "uint16":
        raise ValueError("uint16 raw depth required; not JPEG or display colors")
    scale = metadata["depth_scale_m"]
    if not math.isfinite(scale) or not 0 < scale <= .01:
        raise ValueError("invalid explicit depth scale")
    times = [metadata[k] for k in ("color_stamp_s", "depth_stamp_s")]
    if not all(math.isfinite(t) and t >= 0 for t in times) or abs(times[0]-times[1]) > .03:
        raise ValueError("RGB/depth pair out of sync (>30 ms)")
    k = metadata["intrinsics"]
    if k.get("distortion_model") != "none_rectified":
        raise ValueError("rectified color intrinsics required; undistort before export")
    if not all(math.isfinite(k[name]) for name in ("fx", "fy", "cx", "cy")) or min(k["fx"], k["fy"]) <= 0:
        raise ValueError("invalid camera intrinsics")
    with np.load(Path(path), allow_pickle=False) as record:
        color, depth = record["color_bgr"], record["depth_u16"]
        if (color.dtype != np.uint8 or depth.dtype != np.uint16 or depth.ndim != 2
                or color.shape != (*depth.shape, 3) or depth.shape != (k["height"], k["width"])):
            raise ValueError("RGB-D encoding/resolution mismatch")
        if not (0 <= k["cx"] < k["width"] and 0 <= k["cy"] < k["height"]):
            raise ValueError("principal point outside image")
        return color.copy(), depth.copy()


def backproject_record(path, metadata, pixel):
    _, depth = validate_record(path, metadata)
    u, v = pixel
    if type(u) is not int or type(v) is not int or not (0 <= v < depth.shape[0] and 0 <= u < depth.shape[1]):
        raise ValueError("integer pixel outside saved image")
    z = float(depth[v, u])*metadata["depth_scale_m"]
    if not .05 <= z <= 3.:
        raise ValueError("invalid/unsupported depth at pixel")
    k = metadata["intrinsics"]
    return {"point_camera_optical_m": [(u-k["cx"])*z/k["fx"], (v-k["cy"])*z/k["fy"], z],
            "frame_id": metadata["frame_id"], "hardware_execution_permitted": False}
