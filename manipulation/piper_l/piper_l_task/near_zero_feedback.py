"""Motor corroboration for the observed controller-zero small-angle reports.

Only the reported-zero neighbourhood is handled. Other joints retain their
controller position and per-step motor checks; no general sensor override.
"""
import math


class NearZeroReference:
    # Motor positions arrive in 0.001rad steps. A difference between two
    # rounded readings has up to one step of error, plus controller rounding.
    delta_quantization_rad = .001 + math.radians(.001)

    def endpoint_errors(self, snapshot, target):
        """Keep the 0.15deg goal budget, accounting for zero-report resolution.

        Only exact zero goals with a raw zero controller report qualify. This
        does not rebase encoders, alter path feedback or accept nonzero goals.
        Freshness, agreement, speed and subsequent stationary hold still apply.
        """
        inferred=self.estimate(snapshot)
        return tuple(max(0.,abs(q-t)-self.delta_quantization_rad)
            if abs(t)<1e-12 and abs(raw)<=math.radians(.0005)
            else abs(q-t)
            for q,t,raw in zip(inferred,target,snapshot.joints))

    def __init__(self,snapshot):
        self.q=list(snapshot.joints);self.m=list(snapshot.motors)

    def estimate(self,snapshot):
        result=[]
        for q,m,q0,m0 in zip(snapshot.joints,snapshot.motors,self.q,self.m):
            inferred=q0+m-m0
            if abs(q)<=math.radians(.0005) and abs(inferred)<=math.radians(1.5):
                result.append(inferred)
            else:result.append(q)
        return tuple(result)

    def corroborated_zero(self,snapshot,index,target):
        q=snapshot.joints[index]
        inferred=self.q[index]+snapshot.motors[index]-self.m[index]
        return (abs(q)<=math.radians(.0005) and abs(target)<=math.radians(1)
            and abs(inferred)<=math.radians(1.5) and abs(inferred-target)<=math.radians(.15))

    def rebase_nonzero(self,snapshot):
        # Do not continually re-anchor reported-zero axes: repeated tiny
        # encoder movements must not accumulate into undetected large drift.
        for i,q in enumerate(snapshot.joints):
            if abs(q)>math.radians(.0005):self.q[i],self.m[i]=q,snapshot.motors[i]
