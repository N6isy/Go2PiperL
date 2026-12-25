"""Pure interpolation of ALREADY PLANNED joints for visual-only playback."""
from dataclasses import dataclass
import numpy as np
from .model import PiperLModel
from .offline_scene import MOCK_JOINTS


@dataclass(frozen=True)
class Segment:
    start_s: float
    end_s: float
    start: np.ndarray
    end: np.ndarray
    label: str


class PreviewTimeline:
    def __init__(self, cycles, speed_rad_s=.45):
        if not .05 <= speed_rad_s <= 1.:
            raise ValueError('invalid preview speed')
        if not isinstance(cycles,list) or len(cycles)!=3:
            raise ValueError('three planned class previews required')
        self.segments=[]
        current=np.array(MOCK_JOINTS)
        model=PiperLModel(flange_from_tcp=np.eye(4))
        elapsed=0.
        total_points=0
        for cycle in cycles:
            if cycle.get('execution_sent') is not False or cycle.get('class_name') not in ('bowl','yellow_cube','zucchini'):
                raise ValueError('only explicitly non-executed class plans accepted')
            for stage in cycle['plans']:
                names=stage['joint_names']
                if len(set(names))!=len(names) or not set(model.names)<=set(names):
                    raise ValueError('invalid trajectory joints')
                for values in stage['positions_rad']:
                    total_points+=1
                    if total_points>5000 or len(values)!=len(names):
                        raise ValueError('oversized/malformed preview')
                    q=model.validate([values[names.index(name)] for name in model.names])
                    duration=max(.04,float(np.max(np.abs(q-current)))/speed_rad_s)
                    label=cycle['class_name']+' / '+stage['phase']
                    self.segments.append(Segment(elapsed,elapsed+duration,current.copy(),q.copy(),label))
                    elapsed+=duration
                    current=q
                self.segments.append(Segment(elapsed,elapsed+.6,current.copy(),current.copy(),label))
                elapsed+=.6
        if not self.segments:
            raise ValueError('empty preview')
        # Loop must not snap back to the first pose without a planned return.
        if np.max(np.abs(current-np.array(MOCK_JOINTS)))>.003:
            raise ValueError('preview lacks planned return to start')
        self.duration=elapsed

    def sample(self, seconds):
        if not np.isfinite(seconds) or seconds<0:
            raise ValueError('invalid playback time')
        t=seconds % self.duration
        for segment in self.segments:
            if t<=segment.end_s:
                fraction=np.clip((t-segment.start_s)/(segment.end_s-segment.start_s),0.,1.)
                return segment.start+(segment.end-segment.start)*fraction,segment.label
        raise AssertionError('timeline lookup failed')
