#!/usr/bin/env python3
"""Capture or replay stationary camera-only board evidence. Never opens CAN."""
import argparse
import io
import json
from pathlib import Path
import sys
import time
import urllib.request
import cv2
import numpy as np
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from piper_l_task.board_depth_audit import audit
from piper_l_task.chessboard_geometry import load as load_board


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--recordings', nargs='+', type=Path)
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--board-profile',type=Path)
    a = p.parse_args()
    board=load_board(a.board_profile)
    a.output.mkdir(exist_ok=False)
    rows = []
    for i in range(len(a.recordings) if a.recordings else 3):
        if a.recordings:
            data = a.recordings[i].read_bytes()
        else:
            with urllib.request.urlopen('http://127.0.0.1:8766/api/snapshot.npz', timeout=3) as response:
                data = response.read(10_000_001)
            if len(data) > 10_000_000:
                raise ValueError('oversized camera record')
        recording = np.load(io.BytesIO(data), allow_pickle=False)
        meta = json.loads(str(recording['metadata_json']))
        if not a.recordings and not 0 <= time.time()-meta['frame_stamp_s'] <= .5:
            raise ValueError('camera record stale')
        # Keep rejected evidence too, so a quality failure remains replayable.
        (a.output/f'frame_{i}.npz').write_bytes(data)
        cv2.imwrite(str(a.output/f'color_{i}.png'),recording['color_bgr'])
        try:
            row, overlay = audit(recording['color_bgr'], recording['depth_u16'], meta,board=board)
        except Exception as exc:
            (a.output/'audit_failure.json').write_text(json.dumps(dict(
                frame=i,reason=str(exc),board=board,hardware_control_sent=False,
                calibration_modified=False),indent=2)+'\n')
            raise
        if rows and row['stamp'] <= rows[-1]['stamp']:
            raise ValueError('camera exposure did not advance')
        (a.output/f'frame_{i}.npz').write_bytes(data)
        cv2.imwrite(str(a.output/f'corners_{i}.png'), overlay)
        rows.append(row)
        if not a.recordings:
            time.sleep(.25)
    result = dict(status='METRIC_COMPARISON_ONLY_NOT_A_CALIBRATION', frames=rows,
                  hardware_control_sent=False, calibration_modified=False,
                  median_depth_minus_rgb_m=float(np.median([r['z_difference_median_m'] for r in rows])))
    (a.output/'result.json').write_text(json.dumps(result, indent=2)+'\n')
    print(json.dumps(result, ensure_ascii=False), flush=True)


if __name__ == '__main__':
    main()
