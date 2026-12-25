"""Overlap independent, read-only first-view inference with next CAN/RGB-D capture.

All required observations are still separately captured and analyzed, in order.
Never accesses SDK, CAN, the camera, or a motion controller directly.  The
caller retains all synchronization, agreement, collision, and motion guards.
"""
from concurrent.futures import ThreadPoolExecutor
import time


def collect_and_analyze(labels, collect, analyze, *, overlap, on_timing=None):
    labels = tuple(labels)
    if len(labels) < 2 or len(set(labels)) != len(labels):
        raise ValueError('distinct reference/current observations required')
    if labels[0] != 'reference' or labels[-1] != 'current':
        raise ValueError('reference/current acquisition order required')
    timings = {label: {'label': label} for label in labels}
    started = time.monotonic()

    def timed_analyze(label):
        a = time.monotonic()
        try:
            return analyze(label)
        finally:
            timings[label]['analysis_s'] = round(time.monotonic() - a, 3)

    # One background worker, and ONLY for the first saved image.  During the
    # background inference the main thread can capture the next independent
    # image.  Never run two neural inferences simultaneously on the same GPU.
    with ThreadPoolExecutor(max_workers=1, thread_name_prefix='finetune-vision') as pool:
        pending = None
        for label in labels:
            c = time.monotonic()
            try:
                collect(label)
            finally:
                timings[label]['capture_s'] = round(time.monotonic() - c, 3)
            if label == 'reference' and overlap:
                pending = pool.submit(timed_analyze, label)
                continue
            if pending is not None:
                pending.result()  # reference failure still blocks any motion
                pending = None
            timed_analyze(label)
        if pending is not None:
            pending.result()

    summary = dict(
        observations=len(labels),
        reference_inference_capture_overlap=bool(overlap),
        views=[timings[label] for label in labels],
        total_s=round(time.monotonic() - started, 3),
    )
    if on_timing is not None:
        on_timing(summary)
    return summary
