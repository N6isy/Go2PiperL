"""Anchor feedback time BEFORE socket creation can queue its first CAN frame."""
import time
from .feedback import FeedbackStore


def clock_pair():
    """Bracket the wall-clock read; quantify rather than guess mapping error."""
    best=None
    for _ in range(3):
        before=time.monotonic();wall=time.time();after=time.monotonic()
        if after<before:raise ValueError('monotonic clock regressed during capture')
        pair=(wall,(before+after)/2,(after-before)/2)
        if best is None or pair[2]<best[2]:best=pair
        if pair[2]<=.000005:break
    if best[2]>.0001:raise ValueError('host clock pairing delayed; no reliable feedback timing')
    return best


def open_feedback_capture(bus_factory, **bus_kwargs):
    # Opening the socket first creates a race: a frame can already be queued
    # before the subsequent anchor, and valid data then appears pre-capture.
    wall,mono,uncertainty=clock_pair()
    store = FeedbackStore(started_mono=mono, started_wall=wall,clock_uncertainty_s=uncertainty)
    bus = bus_factory(**bus_kwargs)
    from .can_transport import gs_usb_recovery_probe
    store.can_recovery_probe=gs_usb_recovery_probe(bus_kwargs.get('interface'),bus_kwargs.get('channel'))
    return bus, store
