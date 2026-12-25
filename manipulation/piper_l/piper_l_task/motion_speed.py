"""Versioned Linux speed profiles; SDK percentage != joint degrees/second.

Normal requests 5% at SDK; reference velocity is phase limited and acceleration
is checked on the complete versioned command schedule. Recovery stays at 1%.
"""
import math

VERSION='piper-linux-normal-v5-sdk-fast-100hz'

def limits(percent,phase='transit'):
    if percent not in (1,5):raise ValueError('only debug 1% or candidate normal 5% profiles')
    if percent==1:return dict(version=VERSION,sdk_percent=1,period_s=.05,rate_deg_s=1.,accel_deg_s2=2.,settle_s=5.)
    rate=10. if phase in ('fine','descent','replace') else 16. if phase=='lift' else 28. if phase in ('carry','return_to_lift','retreat') else 38.
    return dict(version=VERSION,sdk_percent=5,period_s=.01,rate_deg_s=rate,accel_deg_s2=min(60.,2*rate),settle_s=.5)


def reference(start,goals,percent,phase='transit',dt=None):
    """Piecewise checked path, quintic arc clock, exact discrete v/a bounds.

    Returns no point outside the input polyline. Retiming never modifies IK or
    collision geometry. Corners may slow the WHOLE segment; no one-degree dwell.
    """
    config=limits(percent,phase);points=[tuple(start)]+[tuple(q) for q in goals]
    if dt is None:dt=config['period_s']
    if dt!=config['period_s']:raise ValueError('reference period must match the versioned speed profile')
    lengths=[max(abs(y-x) for x,y in zip(a,b)) for a,b in zip(points,points[1:])]
    # Retain motion through fine planner samples. Stop only at an actual
    # sharp corner/reversal; smoothing it would leave the collision-checked path.
    previous=None;cuts=[]
    for i,(a,b,length) in enumerate(zip(points,points[1:],lengths)):
        if length<1e-12:continue
        direction=[(y-x)/length for x,y in zip(a,b)]
        if previous is not None:
            cosine=sum(x*y for x,y in zip(previous,direction))/math.sqrt(sum(x*x for x in previous)*sum(x*x for x in direction))
            if cosine<math.cos(math.radians(10)):cuts.append(i)
        previous=direction
    if cuts:
        result=[];begin=0;metrics=[]
        for end in cuts+[len(points)-1]:
            part,info=reference(points[begin],points[begin+1:end+1],percent,phase,dt)
            result.extend(part);metrics.append(info);begin=end
        return result,dict(config,duration_s=len(result)*dt,
            nominal_peak_rate_deg_s=max(x.get('nominal_peak_rate_deg_s',0) for x in metrics),
            nominal_peak_accel_deg_s2=max(x.get('nominal_peak_accel_deg_s2',0) for x in metrics))
    total=sum(lengths)
    if total<1e-12:return [tuple(goals[-1])],config
    rate=math.radians(config['rate_deg_s']);acc=math.radians(config['accel_deg_s2'])
    duration=max(dt,1.875*total/rate,math.sqrt(5.78*total/acc))
    for _ in range(16):
        steps=math.ceil(duration/dt);schedule=[];index=0;begin=0.
        for k in range(1,steps+1):
            u=k/steps;s=total*(10*u**3-15*u**4+6*u**5)
            while index<len(lengths)-1 and s>begin+lengths[index]:begin+=lengths[index];index+=1
            f=min(1.,max(0.,(s-begin)/lengths[index])) if lengths[index]>1e-12 else 1.
            schedule.append(tuple(x+f*(y-x) for x,y in zip(points[index],points[index+1])))
        previous=tuple(start);vprev=(0.,)*6;peakv=peaka=0.
        for q in schedule+[schedule[-1]]:
            v=tuple((x-y)/dt for x,y in zip(q,previous))
            peakv=max(peakv,max(abs(x) for x in v));peaka=max(peaka,max(abs(x-y)/dt for x,y in zip(v,vprev)))
            previous=q;vprev=v
        if peakv<=rate+1e-9 and peaka<=acc+1e-9:
            return schedule,dict(config,duration_s=steps*dt,nominal_peak_rate_deg_s=math.degrees(peakv),nominal_peak_accel_deg_s2=math.degrees(peaka))
        duration*=max(1.02,peakv/rate,math.sqrt(peaka/acc))*1.02
    raise ValueError('trajectory retiming failed velocity/acceleration checks')
