"""Slow evidence checks belong before the live control watchdog is armed.

No SDK or hardware operations. One-shot markers retain their original semantics.
After this returns the executor must still obtain fresh live preflight feedback.
"""
import json
import time
from pathlib import Path


def prepare(stage,latch_path,*,emit,clock=time.monotonic):
    if stage not in ('protected-first-grasp','protected-carry-return'):return None
    started=clock()
    emit('CONTACT_HANDOFF_EVIDENCE_CHECK_STARTED_NO_CONTROL',dict(stage=stage))
    if stage=='protected-carry-return':
        from .carry_session import consume
        grant=json.loads(Path(latch_path).read_text()).get('supervised_carry_return_session',{})
    else:
        from .first_contact_session import consume
        grant=None
    consume(latch_path)
    emit('CONTACT_HANDOFF_EVIDENCE_CHECK_FINISHED_NO_CONTROL',dict(
        stage=stage,duration_s=clock()-started,fresh_live_preflight_required=True))
    return grant
