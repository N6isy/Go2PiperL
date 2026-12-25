#!/usr/bin/env python3
"""Capture the wrist RGB-D and optionally reuse vision inference; no arm control."""
import argparse
import json
from pathlib import Path
import sys
import time

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
VISION = ROOT.parents[1] / 'vision'
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(VISION))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output', type=Path, required=True, help='new output directory')
    p.add_argument('--serial', default='')
    p.add_argument('--frames', type=int, default=90)
    p.add_argument('--infer', action='store_true')
    a = p.parse_args()
    if not 30 <= a.frames <= 300:
        p.error('frames must be in [30,300]')
    a.output.mkdir(parents=True, exist_ok=False)
    import pyrealsense2 as rs
    pipe, cfg = rs.pipeline(), rs.config()
    devices = list(rs.context().query_devices())
    if not a.serial and len(devices) != 1:
        raise RuntimeError('exactly one RealSense or an explicit serial required')
    serial = a.serial or devices[0].get_info(rs.camera_info.serial_number)
    cfg.enable_device(serial)
    cfg.enable_stream(rs.stream.color, 1280, 720, rs.format.bgr8, 30)
    cfg.enable_stream(rs.stream.depth, 848, 480, rs.format.z16, 30)
    profile = None
    try:
        profile = pipe.start(cfg)
        device = profile.get_device()
        identity = {key: device.get_info(getattr(rs.camera_info, key))
                    for key in ('name', 'serial_number', 'firmware_version', 'usb_type_descriptor')
                    if device.supports(getattr(rs.camera_info, key))}
        scale = float(device.first_depth_sensor().get_depth_scale())
        print('CAMERA', json.dumps(identity), flush=True)
        align = rs.align(rs.stream.color)
        for _ in range(20):
            pipe.wait_for_frames(5000)
        stamps, deltas = [], []
        started = time.monotonic()
        for _ in range(a.frames):
            frames = align.process(pipe.wait_for_frames(5000))
            color_frame, depth_frame = frames.get_color_frame(), frames.get_depth_frame()
            if not color_frame or not depth_frame:
                raise RuntimeError('missing aligned color/depth pair')
            if color_frame.get_frame_timestamp_domain() != depth_frame.get_frame_timestamp_domain():
                raise RuntimeError('timestamp domains differ')
            cs, ds = color_frame.get_timestamp()*.001, depth_frame.get_timestamp()*.001
            if stamps and cs <= stamps[-1]:
                raise RuntimeError('duplicate or regressed color timestamp')
            stamps.append(cs)
            deltas.append(abs(cs-ds))
        elapsed = time.monotonic()-started
        # Own copies before pipeline stop releases SDK frame buffers.
        color = np.asanyarray(color_frame.get_data()).copy()
        depth = np.asanyarray(depth_frame.get_data()).copy()
        intr = color_frame.profile.as_video_stream_profile().intrinsics
        coeffs = list(intr.coeffs)
        metadata = dict(schema_version=1, aligned_to='color', depth_encoding='uint16',
            frame_id='piper_l_camera_color_optical_frame', depth_scale_m=scale,
            color_stamp_s=cs, depth_stamp_s=ds, camera=identity,
            timestamp_domain=str(color_frame.get_frame_timestamp_domain()),
            original_distortion_model=str(intr.model), original_distortion_coefficients=coeffs,
            intrinsics=dict(width=intr.width, height=intr.height, fx=intr.fx, fy=intr.fy,
                            cx=intr.ppx, cy=intr.ppy,
                            distortion_model='none_rectified' if not any(coeffs) else str(intr.model)),
            frame_note='PiPER-L wrist camera; hand-eye transform not calibrated',
            hardware_execution_permitted=False)
        valid = depth > 0
        summary = dict(frames=len(stamps), elapsed_s=elapsed,
            received_fps=(len(stamps)-1)/(stamps[-1]-stamps[0]),
            max_pair_delta_s=max(deltas), max_color_gap_s=float(np.max(np.diff(stamps))),
            valid_depth_ratio=float(valid.mean()), hardware_execution_permitted=False)
        np.savez_compressed(a.output/'rgbd.npz', color_bgr=color, depth_u16=depth)
        (a.output/'metadata.json').write_text(json.dumps(metadata, indent=2)+'\n')
        (a.output/'capture_summary.json').write_text(json.dumps(summary, indent=2)+'\n')
        cv2.imwrite(str(a.output/'color.jpg'), color)
        cv2.imwrite(str(a.output/'depth_u16.png'), depth)
        depth_display = cv2.applyColorMap(cv2.convertScaleAbs(depth*scale, alpha=255/2.), cv2.COLORMAP_TURBO)
        depth_display[~valid] = 0
        cv2.imwrite(str(a.output/'depth_preview.jpg'), depth_display)
        print('CAPTURE', json.dumps(summary), flush=True)
    finally:
        if profile is not None:
            pipe.stop()
    # Images are saved even when their geometry cannot yet be accepted.
    from piper_l_task.rgbd_record import validate_record
    validate_record(a.output/'rgbd.npz', metadata)
    if max(deltas) > .03:
        raise RuntimeError('pair gap exceeded 30ms during capture; review before inference')
    if a.infer:
        from perception_runtime.runtime import PerceptionRuntime
        from perception_runtime.models import CameraIntrinsics
        from perception_runtime.visualization import draw_overlay
        runtime = PerceptionRuntime(VISION/'configs/runtime.yaml', profile='arm')
        k = metadata['intrinsics']
        camera_k = CameraIntrinsics(**{key: k[key] for key in ('fx','fy','cx','cy','width','height')})
        detections = runtime.process(color, depth.astype(np.float32)*scale, camera_k)
        rows = [d.to_dict() for d in detections]
        (a.output/'detections.json').write_text(json.dumps(rows, ensure_ascii=False, indent=2)+'\n')
        overlay = draw_overlay(color, detections, runtime.profile_name, 0., True)
        cv2.imwrite(str(a.output/'detections.jpg'), overlay)
        print('DETECTIONS', json.dumps(rows, ensure_ascii=False), flush=True)
    print('SAVED', str(a.output), flush=True)


if __name__ == '__main__':
    main()
