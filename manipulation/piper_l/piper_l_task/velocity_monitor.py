"""Versioned feedback plausibility monitor; never filters/replaces raw feedback.

Engineering limits derive from the checked reference and existing position
corridors, NOT a manufacturer's certified speed limit. Candidate policy needs
hardware validation. No online learning from spikes and no automatic retry.
"""
from collections import deque
import math

VERSION='piper-feedback-velocity-v4-reference-motion'
MOTOR_PERIOD_S=.010  #100Hz observed raw0x251..256 feedback, not host polling.
PERSISTENCE_S=.030
DISAGREEMENT_TIMEOUT_S=.200  # Same bounded duration as existing hold evidence.
POSITION_WINDOW_S=.050
LEAD_DEG=.25
CORRIDOR_DEG=.5
ENCODER_BIN_DEG=math.degrees(.001)


class VelocityMonitor:
    def __init__(self):
        self.last=[None]*6
        self.high_since=[None]*6
        self.high_range=[None]*6
        self.disagreement_reported=[False]*6
        self.history=[deque() for _ in range(6)]

    def observe(self,s,now,*,reference_rate_deg_s):
        rate=reference_rate_deg_s
        if not math.isfinite(rate) or not 0<=rate<=40:
            raise ValueError('versioned reference rate in0..40deg/s required')
        if len(s.source_times)!=16 or any(len(x)!=6 for x in (s.motors,s.velocities,s.joints)):
            raise ValueError('complete feedback required for speed monitor')
        if any(not math.isfinite(v) for values in (s.source_times,s.motors,s.velocities,s.joints) for v in values):
            raise ValueError('finite feedback required for speed monitor')
        # Budget for one feedback interval versus sustained50ms motion. The
        # hard bound is never increased by observed noise or a delayed packet.
        hard=rate+CORRIDOR_DEG/MOTOR_PERIOD_S
        soft=rate+(LEAD_DEG+2*ENCODER_BIN_DEG)/POSITION_WINDOW_S
        events=[];pending=False
        for i in range(6):
            stamp=s.source_times[4+i]
            speed=abs(math.degrees(s.velocities[i]));position=math.degrees(s.motors[i])
            if (not all(math.isfinite(v) for v in (stamp,speed,position,now))
                    or not -1e-6<=now-stamp<=.3):
                raise ValueError('invalid/stale motor feedback for speed monitor')
            if speed>hard:
                return dict(verdict='stop',reason='instantaneous displacement-budget speed',
                            joint=i+1,raw_speed_deg_s=speed,limit_deg_s=hard)
            previous=self.last[i]
            if previous is not None and stamp<previous:
                raise ValueError('motor source time regressed')
            if previous==stamp:
                # Polling the same frame cannot count as more high samples.
                if self.high_since[i] is not None:
                    if now-stamp>PERSISTENCE_S:
                        return dict(verdict='stop',reason='pending speed source stopped updating',joint=i+1)
                    pending=True
                continue
            if previous is not None and self.high_since[i] is not None and stamp-previous>PERSISTENCE_S:
                evidence=s.motor_interval_max_s
                if (len(evidence)!=6 or not math.isfinite(evidence[i])
                        or not 0<evidence[i]<=PERSISTENCE_S):
                    return dict(verdict='stop',reason='pending motor feedback gap unverified by receiver',joint=i+1)
                events.append(dict(event='MONITOR_POLL_DELAY_CAN_CONTINUOUS',joint=i+1,
                    poll_source_span_s=stamp-previous,maximum_raw_interval_s=evidence[i]))
            self.last[i]=stamp
            h=self.history[i];h.append((stamp,position))
            while len(h)>1 and stamp-h[1][0]>=POSITION_WINDOW_S:h.popleft()
            if h and stamp-h[0][0]>=POSITION_WINDOW_S-MOTOR_PERIOD_S/2:
                elapsed=stamp-h[0][0]
                budget=rate*elapsed+LEAD_DEG+2*ENCODER_BIN_DEG
                displacement=abs(position-h[0][1])
                if displacement>budget:
                    return dict(verdict='stop',reason='encoder motion exceeds reference/lead budget',
                                joint=i+1,displacement_deg=displacement,budget_deg=budget,span_s=elapsed)
            if speed>soft:
                controller_stamp=s.source_times[1+i//2]
                controller_position=math.degrees(s.joints[i])
                if not -1e-6<=now-controller_stamp<=PERSISTENCE_S:
                    return dict(verdict='stop',reason='controller position unavailable for speed corroboration',joint=i+1)
                if self.high_since[i] is None:
                    self.high_since[i]=stamp
                    self.high_range[i]=[position,position,controller_position,controller_position]
                    events.append(dict(event='SPEED_SAMPLE_PENDING',joint=i+1,raw_speed_deg_s=speed))
                spread=self.high_range[i]
                spread[:]=[min(spread[0],position),max(spread[1],position),
                           min(spread[2],controller_position),max(spread[3],controller_position)]
                if stamp-self.high_since[i]>=PERSISTENCE_S-1e-9:
                    span=stamp-self.high_since[i]
                    quiet_range=2*ENCODER_BIN_DEG+.002  # two motor/controller quantization bins
                    measured_range=max(spread[1]-spread[0],spread[3]-spread[2])
                    # During a trajectory, position change is expected. The
                    # former quiet-only test mistook normal 8deg/s travel for
                    # corroborated overspeed. Hold (rate=0) stays unchanged.
                    motion_budget=rate*span+quiet_range
                    if measured_range>motion_budget:
                        return dict(verdict='stop',reason='persistent reported speed with position change',joint=i+1,
                                    raw_speed_deg_s=speed,limit_deg_s=soft,span_s=span,
                                    position_range_deg=measured_range,quiet_range_deg=quiet_range,
                                    reference_motion_budget_deg=motion_budget,reference_rate_deg_s=rate)
                    if span>=DISAGREEMENT_TIMEOUT_S-1e-9:
                        return dict(verdict='stop',reason='velocity/position disagreement timeout',joint=i+1,
                                    raw_speed_deg_s=speed,span_s=span)
                    if not self.disagreement_reported[i]:
                        events.append(dict(event='SPEED_POSITION_DISAGREEMENT_PENDING',joint=i+1,
                            position_range_deg=measured_range,timeout_s=DISAGREEMENT_TIMEOUT_S))
                        self.disagreement_reported[i]=True
                pending=True
            elif self.high_since[i] is not None:
                events.append(dict(event='ISOLATED_SPEED_SAMPLE_RESOLVED',joint=i+1,
                                   span_s=stamp-self.high_since[i]))
                self.high_since[i]=None
                self.high_range[i]=None
                self.disagreement_reported[i]=False
        return dict(verdict='pending' if pending else 'ok',version=VERSION,
                    reference_rate_deg_s=rate,soft_limit_deg_s=soft,hard_limit_deg_s=hard,events=events)


def check_task_speed(policy,s,*,reference_rate_deg_s=None):
    from .bench_failure import ReportedSpeedLimitExceeded
    # Existing supported1% recovery/commissioning stays unchanged. This policy
    # adapts the normal5% task, not old recovery or injected-fault experiments.
    if policy.speed_percent!=5:
        if max(abs(v) for v in s.velocities)>math.radians(25):
            policy.emit('REPORTED_SPEED_LIMIT_EXCEEDED',s)
            axis=max(range(6),key=lambda i:abs(s.velocities[i]))
            raise ReportedSpeedLimitExceeded(f'J{axis+1} reported speed {math.degrees(s.velocities[axis]):.3f}deg/s exceeded25deg/s legacy1% envelope')
        return True
    if not hasattr(policy,'_velocity_monitor'):policy._velocity_monitor=VelocityMonitor()
    if reference_rate_deg_s is None:
        from .motion_speed import limits
        reference_rate_deg_s=limits(5,getattr(policy,'stream_phase','transit'))['rate_deg_s']
    result=policy._velocity_monitor.observe(s,policy.clock(),reference_rate_deg_s=reference_rate_deg_s)
    for event in result.get('events',[]):policy.emit(event['event'],dict(event,monitor_version=VERSION))
    if result['verdict']=='stop':
        policy.emit('VELOCITY_MONITOR_STOP',result);policy.emit('REPORTED_SPEED_LIMIT_EXCEEDED',s)
        axis=result['joint']-1
        raise ReportedSpeedLimitExceeded(f'J{axis+1} reported speed {math.degrees(s.velocities[axis]):.3f}deg/s; adaptive velocity monitor: '+result['reason'])
    return result['verdict']=='ok'
