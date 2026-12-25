"""One bounded right/left/centre sweep after map arrival; never translate."""
import math
from basket_alignment_policy import BasketAlignmentDecision


class BasketYawSearch:
    def __init__(self):
        self.origin = None
        self.start = None
        self.xy = None
        self.leg = 0
        self.missing = 0
        self.completed = False

    def update(self, observation, yaw, xy, clearance, now, partial_rejected=False):
        if observation is not None and not partial_rejected:
            # Stop once at perception handover, then let the normal policy
            # validate/track full or partial basket observations.
            if self.origin is not None and not self.completed:
                self.completed = True
                return self._decision("basket reacquired; handing over to visual servo")
            self.missing = 0
            return None
        if self.completed:
            return None
        self.missing += 1
        if self.missing < 3:
            return self._decision("confirming missing or unusable basket edge")
        if not all(math.isfinite(v) for v in (yaw, *xy, now)):
            return self._decision("search requires finite live Sport pose")
        if self.origin is None:
            self.origin, self.xy, self.start = yaw, xy, now
        delta = math.atan2(math.sin(yaw-self.origin), math.cos(yaw-self.origin))
        if (now-self.start > 25 or math.dist(xy, self.xy) > 0.06
                or abs(delta) > math.radians(28)):
            self.completed = True
            return self._decision("bounded search ended without basket")
        if clearance is None or not math.isfinite(clearance) or clearance < 0.30:
            return self._decision("waiting for fresh clear turn scan")
        targets = (-20, 20, 0)
        error = math.radians(targets[self.leg])-delta
        if abs(error) < math.radians(2):
            self.leg += 1
            if self.leg == len(targets):
                self.completed = True
            return self._decision("search leg complete")
        return self._decision("bounded right-left basket search", math.copysign(0.15, error))

    @staticmethod
    def _decision(reason, yaw_rate=0.0):
        return BasketAlignmentDecision("yaw_search", 0.0, yaw_rate, 0, False, reason)
