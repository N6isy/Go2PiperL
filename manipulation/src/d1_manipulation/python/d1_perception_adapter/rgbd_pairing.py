"""ROS-independent selection of fresh RGB-D frame pairs.

The RealSense aligned-depth filter can publish color and depth messages from
the same composite frameset with sensor timestamps separated by one camera
period.  At a stationary perception pose, callback arrival time and a repeated,
stable signed phase offset provide a second safe pairing signal.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Generic, Sequence, TypeVar


Payload = TypeVar("Payload")


@dataclass(frozen=True)
class TimedFrame(Generic[Payload]):
    arrival_s: float
    stamp_s: float
    payload: Payload


@dataclass(frozen=True)
class PairSelection(Generic[Payload]):
    color: Payload
    depth: Payload
    mode: str
    stamp_delta_s: float
    arrival_delta_s: float
    phase_pair_count: int


def select_fresh_rgbd_pair(
    color_frames: Sequence[TimedFrame[Payload]],
    depth_frames: Sequence[TimedFrame[Payload]],
    *,
    started_s: float,
    strict_tolerance_s: float,
    phase_tolerance_s: float,
    arrival_tolerance_s: float,
    minimum_phase_pairs: int,
    phase_consistency_s: float,
) -> PairSelection[Payload] | None:
    """Select a strict timestamp pair or a repeatedly verified phase pair.

    Phase fallback is deliberately conservative: frames must be fresh, match
    closely by local callback arrival, share the same signed timestamp phase,
    and repeat at least ``minimum_phase_pairs`` times.  The caller only uses
    this while the arm is settled at a perception pose.
    """

    colors = sorted(
        (frame for frame in color_frames if frame.arrival_s >= started_s),
        key=lambda frame: frame.arrival_s,
    )
    depths = sorted(
        (frame for frame in depth_frames if frame.arrival_s >= started_s),
        key=lambda frame: frame.arrival_s,
    )

    strict = []
    for color in colors:
        for depth in depths:
            stamp_delta = abs(color.stamp_s - depth.stamp_s)
            if stamp_delta <= strict_tolerance_s:
                strict.append((stamp_delta, -max(color.arrival_s, depth.arrival_s), color, depth))
    if strict:
        stamp_delta, _, color, depth = min(strict, key=lambda item: (item[0], item[1]))
        return PairSelection(
            color.payload,
            depth.payload,
            "strict_stamp",
            stamp_delta,
            abs(color.arrival_s - depth.arrival_s),
            0,
        )

    # Greedily form one-to-one pairs by callback arrival.  Aligned color/depth
    # publications from the same frameset arrive together even if their sensor
    # header clocks are one 6 Hz period apart.
    matches = []
    unused_depths = set(range(len(depths)))
    for color in colors:
        options = []
        for index in unused_depths:
            depth = depths[index]
            arrival_delta = abs(color.arrival_s - depth.arrival_s)
            signed_phase = color.stamp_s - depth.stamp_s
            if arrival_delta > arrival_tolerance_s:
                continue
            if abs(signed_phase) <= strict_tolerance_s:
                continue
            if abs(signed_phase) > phase_tolerance_s:
                continue
            options.append((arrival_delta, index, depth, signed_phase))
        if not options:
            continue
        arrival_delta, index, depth, signed_phase = min(options)
        unused_depths.remove(index)
        matches.append((color, depth, signed_phase, arrival_delta))

    required = max(2, int(minimum_phase_pairs))
    for sign in (-1, 1):
        same_sign = [
            match for match in matches
            if (match[2] < 0.0 and sign < 0) or (match[2] > 0.0 and sign > 0)
        ]
        if len(same_sign) < required:
            continue
        same_sign.sort(key=lambda match: max(match[0].arrival_s, match[1].arrival_s))
        recent = same_sign[-required:]
        phases = [match[2] for match in recent]
        if max(phases) - min(phases) > phase_consistency_s:
            continue
        color, depth, signed_phase, arrival_delta = recent[-1]
        return PairSelection(
            color.payload,
            depth.payload,
            "stable_phase",
            abs(signed_phase),
            arrival_delta,
            len(recent),
        )
    return None
