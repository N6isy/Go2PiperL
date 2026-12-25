"""One PiPER-L carry/ready endpoint (forward-balanced candidate 2); no fallback pose selection."""
import json,math
from pathlib import Path

EXPECTED_DEG=(0.0, 61.0, -6.0, 0.0, -50.0, 0.0)
EXPECTED_RAD=tuple(math.radians(x) for x in EXPECTED_DEG)


def goal(root=None):
    root=Path(root) if root else Path(__file__).resolve().parents[1]
    p=json.loads((root/'config/fixed_carry.json').read_text())
    q=p['joints_rad']
    if (p['kind']!='PIPER_L_SINGLE_FIXED_CARRY'
        or p.get('selection')!='USER_REQUESTED_FORWARD_BALANCED_CARRY'
        or len(q)!=6 or not all(math.isfinite(v) for v in q)
        or any(abs(a-b)>1e-5 for a,b in zip(q,EXPECTED_RAD))):
        raise ValueError('single selected forward-balanced carry/ready endpoint required')
    from .lifecycle import bounded
    bounded(q)
    # Requested joint goal; each object/start still needs loaded screening.
    return list(q)
