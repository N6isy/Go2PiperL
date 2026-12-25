"""Compare controller/motor increments with explicit measurement uncertainty.

No offset calibration, feedback replacement or hardware I/O. The0.25degree
budget stays fixed. Borderline observations freeze reference advancement and
cannot silently rebase the anchor; conclusive or unresolved errors stop.
"""
import math

class IncrementalAgreement:
    budget_deg=.25
    hard_deg=.5
    maximum_skew_s=.020
    pending_timeout_s=.200
    quantum_delta_deg=math.degrees(.001)+.001  # two rounded endpoint differences

    def __init__(self,s,q,now,rate_deg_s):
        self.anchor=s;self.q=tuple(q);self.at=now;self.rate=rate_deg_s
        self.pending_since=None

    def observe(self,s,q,now):
        if (not math.isfinite(now) or now<self.at or len(s.source_times)!=16
                or any(len(v)!=6 for v in (q,s.motors,self.q,self.anchor.motors))
                or any(not math.isfinite(v) for values in (q,s.motors,s.source_times) for v in values)):
            raise ValueError('finite chronological complete incremental feedback required')
        details=[];pending=False
        for i in range(6):
            raw=abs(math.degrees((q[i]-self.q[i])-(s.motors[i]-self.anchor.motors[i])))
            skew=abs(s.source_times[1+i//2]-s.source_times[4+i])
            old_skew=abs(self.anchor.source_times[1+i//2]-self.anchor.source_times[4+i])
            uncertainty=self.quantum_delta_deg+self.rate*(skew+old_skew)
            d=dict(joint=i+1,error_deg=raw,budget_deg=self.budget_deg,
                measurement_uncertainty_deg=uncertainty,current_skew_s=skew,anchor_skew_s=old_skew)
            if raw>self.hard_deg:
                return dict(verdict='stop',reason='large incremental disagreement',**d)
            if skew>self.maximum_skew_s or old_skew>self.maximum_skew_s:
                pending=True;details.append(d);continue
            if raw>self.budget_deg:
                if raw-uncertainty>self.budget_deg:
                    return dict(verdict='stop',reason='incremental disagreement exceeds measurement uncertainty',**d)
                pending=True;details.append(d)
        if pending:
            first=self.pending_since is None
            if first:self.pending_since=now
            if now-self.pending_since>=self.pending_timeout_s:
                return dict(verdict='stop',reason='incremental agreement not established within200ms',axes=details)
            return dict(verdict='pending',first=first,axes=details)
        resolved=self.pending_since is not None;self.pending_since=None
        if now-self.at>=.2:self.anchor=s;self.q=tuple(q);self.at=now
        return dict(verdict='ok',resolved=resolved)
