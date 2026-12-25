"""Robot-specific, bounded compatibility for the LATERAL ACCEPTANCE ONLY.

Not a generic meaning/whitelist for Sport error_code=2. Evidence is the
2026-10-15 operator-confirmed, passive handheld-control trace. A (2,1) sample
can only pause new commands in a bounded startup episode. It must recover
code=0; after a deliberate stop, healthy balance (1) is the expected endpoint,
not walking (3). Other nonzero states remain faults. No commands are sent here.
"""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class SportTransitionDecision:
    action: str  # ready, observe (no new Move), transitional, fault
    reason: str | None = None


class AttendedSportTransition:
    MODE_LAG_S = .20
    ONSET_WINDOW_S = .30
    NONZERO_TIMEOUT_S = 2.0
    STOP_RECOVERY_S = 1.0

    def __init__(self):
        self.motion_active = False
        self.motion_started = None
        self.last_healthy = None
        self.nonzero_started = None
        self.mode_lag_started = None
        self.seen_walk_in_episode = False
        self.failure = None
        self.last_checked = None
        self.stopped_at = None

    def motion_request(self, now):
        if not self.motion_active:
            self.motion_started = now
            self.stopped_at = None
        self.motion_active = True

    def stop_request(self, now=None):
        if self.motion_active or self.stopped_at is None:
            self.stopped_at = self.last_checked if now is None else now
        self.motion_active = False
        # Deliberately retain episode timers: StopMove must not clear faults.

    def _fault(self, reason):
        self.failure = reason
        return SportTransitionDecision('fault', reason)

    def check(self, now, code, mode, age_s, rpy, quaternion, position, speed_mps):
        if self.failure:
            return SportTransitionDecision('fault', self.failure)
        values=(now,age_s,speed_mps,*rpy,*quaternion,*position)
        if (len(rpy)!=3 or len(quaternion)!=4 or len(position)!=3
                or not all(math.isfinite(v) for v in values)
                or age_s<0 or age_s>.5 or speed_mps<0
                or abs(rpy[0])>=.25 or abs(rpy[1])>=.25
                or abs(sum(v*v for v in quaternion)-1.)>.05):
            return self._fault('feedback_stale_invalid_or_tilted')
        if mode not in (1,3):
            return self._fault('unexpected_sport_mode')
        self.last_checked=now
        if (self.nonzero_started is not None
                and now-self.nonzero_started>self.NONZERO_TIMEOUT_S):
            return self._fault('startup_code2_timeout')
        if code==0 and mode==1 and not self.motion_active:
            # A deliberate StopMove legitimately resolves to healthy BALANCE,
            # not WALK. The segmented controller independently verifies its
            # speed/gyro settling window before any next movement is allowed.
            self.last_healthy=now
            self.nonzero_started=None
            self.mode_lag_started=None
            self.seen_walk_in_episode=False
            return SportTransitionDecision('ready')
        if code==2 and mode==1 and not self.motion_active:
            # Stop recovery is observation only, NEVER permission to move
            # under a nonzero code. Waiting for WALK after asking to stop is
            # incorrect. Both this window and the whole episode stay finite.
            if self.stopped_at is None or now-self.stopped_at>self.STOP_RECOVERY_S:
                return self._fault('stop_recovery_timeout')
            self.mode_lag_started=None
            return SportTransitionDecision('observe')
        if self.mode_lag_started is not None:
            # The replayed mode=1 interval was 0.091s. Do not accept a jump
            # straight back to balance as proof of a completed start.
            if mode==3:
                if now-self.mode_lag_started>self.MODE_LAG_S:
                    return self._fault('startup_mode_lag_timeout')
                self.mode_lag_started=None
            elif now-self.mode_lag_started>self.MODE_LAG_S:
                return self._fault('startup_mode_lag_timeout')
            else:
                limit=.10 if self.seen_walk_in_episode else .03
                if code not in (0,2) or speed_mps>limit:
                    return self._fault('unsafe_mode_lag_state')
                return SportTransitionDecision('observe')
        if code==0:
            self.last_healthy=now
            self.nonzero_started=None
            self.seen_walk_in_episode=False
            return SportTransitionDecision('ready')
        if code!=2:
            return self._fault('nonzero_sport_error')
        if self.nonzero_started is None:
            if (self.last_healthy is None or now-self.last_healthy>.5
                    or self.motion_started is None
                    or not 0<=now-self.motion_started<=self.ONSET_WINDOW_S):
                return self._fault('code2_without_recent_healthy_motion_onset')
            self.nonzero_started=now
        if mode==1:
            # The audited OFF comparison also showed a 52ms (2,1) blip
            # INSIDE an already-observed (2,3) startup episode, before its
            # first code=0 recovery. It is not a new indefinite exception.
            onset=(self.motion_started is not None
                   and 0<=now-self.motion_started<=self.ONSET_WINDOW_S)
            limit=.10 if self.seen_walk_in_episode else .03
            if (not (onset or self.seen_walk_in_episode) or speed_mps>limit):
                return self._fault('code2_balance_outside_onset_window')
            self.mode_lag_started=now
            return SportTransitionDecision('observe')
        self.seen_walk_in_episode=True
        return SportTransitionDecision('transitional')
