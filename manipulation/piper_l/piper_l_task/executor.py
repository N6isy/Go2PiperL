"""Feedback-closed execution core with injected transport and bounded waits.

Ships with a deterministic simulated driver only. No ROS/CAN initialization,
driver enable or hardware escape hatch. A commissioned transport is a separate
arrival deliverable; an action ACK alone never means physical completion.
"""
from dataclasses import dataclass
import math
import numpy as np

from .execution_checks import EndpointMonitor, JointSample, validate_trajectory
from .interface_contract import JOINT_NAMES, ordered_joint_feedback, gripper_command_payload


class ExecutionFault(RuntimeError):
    pass


@dataclass(frozen=True)
class GripperSample:
    sequence: int
    source_time_s: float
    received_time_s: float
    gap_m: float
    payload: str  # held/empty/unknown, independent evidence, not gap alone
    fault: bool = False


class CheckedExecutor:
    def __init__(self, transport, *, timeout_s=15., poll_s=.02):
        if transport.simulation is not True:
            raise ExecutionFault('live transport not commissioned in this release')
        if not (0 < poll_s <= .1 and .2 <= timeout_s <= 120):
            raise ValueError('bounded executor timing required')
        self.transport, self.timeout_s, self.poll_s = transport, timeout_s, poll_s
        self.faulted = False
        self.events = []

    def _fault(self, exc, handle=None):
        self.faulted = True
        for name, args in (('cancel', (handle,)), ('stop', ())):
            try:
                if name != 'cancel' or handle is not None:getattr(self.transport,name)(*args)
            except Exception as cleanup:
                self.events.append({'cleanup_failed':name,'detail':str(cleanup)})
        raise ExecutionFault(str(exc)) from exc

    def _ready(self):
        if self.faulted:raise ExecutionFault('fault latched; no automatic retry')

    def trajectory(self, message):
        self._ready();handle=None
        try:
            validate_trajectory(message)
            current=self.transport.joints()
            initial=ordered_joint_feedback(message['joint_names'],message['points'][0]['positions'])
            measured=ordered_joint_feedback(current.names,current.positions)
            monitor=EndpointMonitor(initial)
            monitor.update(current,self.transport.now())
            if np.max(np.abs(np.array(initial)-measured)) > .035:
                raise ExecutionFault('trajectory start does not match measured joints')
            goal=ordered_joint_feedback(message['joint_names'],message['points'][-1]['positions'])
            monitor=EndpointMonitor(goal)
            duration=message['points'][-1]['time_from_start_s']
            if duration+self.poll_s >= self.timeout_s:
                raise ExecutionFault('trajectory duration exceeds execution budget')
            handle=self.transport.send_trajectory(message)
            if handle is None:raise ExecutionFault('goal rejected')
            deadline=self.transport.now()+self.timeout_s
            while self.transport.now() < deadline:
                self.transport.advance(self.poll_s)
                status=self.transport.status(handle)
                if status not in ('accepted','executing','succeeded'):
                    raise ExecutionFault('action ended without success: '+str(status))
                endpoint=monitor.update(self.transport.joints(),self.transport.now())
                if status=='succeeded' and endpoint:
                    self.events.append({'operation':'trajectory','measured_endpoint':True})
                    return {'simulation':True,'action_succeeded':True,'measured_endpoint':True,
                            'physical_hardware_verified':False}
            raise ExecutionFault('execution/endpoint timeout')
        except Exception as exc:self._fault(exc,handle)

    def gripper(self, opening_m, effort_n=1.):
        self._ready();handle=None
        try:
            payload=gripper_command_payload(opening_m,effort_n)
            handle=self.transport.send_gripper(payload)
            if handle is None:raise ExecutionFault('gripper rejected')
            previous, previous_stamp, inside = -1, -math.inf, None
            deadline=self.transport.now()+self.timeout_s
            while self.transport.now() < deadline:
                self.transport.advance(self.poll_s)
                status=self.transport.status(handle);sample=self.transport.gripper()
                now=self.transport.now()
                if (sample.fault or type(sample.sequence) is not int or sample.sequence <= previous
                        or not all(math.isfinite(v) for v in (sample.source_time_s,sample.received_time_s,sample.gap_m))
                        or sample.source_time_s <= previous_stamp
                        or not 0 <= now-sample.source_time_s <= .5
                        or not 0 <= now-sample.received_time_s <= .5 or not 0 <= sample.gap_m <= .1):
                    raise ExecutionFault('invalid/stale gripper feedback')
                if sample.source_time_s-previous_stamp > .5:inside=None
                previous,previous_stamp=sample.sequence,sample.source_time_s
                if status not in ('accepted','executing','succeeded'):
                    raise ExecutionFault('gripper action fault: '+str(status))
                # A held object can prevent full closure. Never infer held from
                # blocked fingers: require independent payload evidence.
                close=opening_m==0
                at_goal=abs(sample.gap_m-opening_m) <= .002 or (close and sample.payload=='held')
                if not at_goal:inside=None
                elif inside is None:inside=sample.source_time_s
                if status=='succeeded' and inside is not None and sample.source_time_s-inside >= .2:
                    if sample.payload not in ('held','empty'):raise ExecutionFault('payload unknown')
                    if not close and sample.payload!='empty':raise ExecutionFault('release not verified empty')
                    return {'simulation':True,'gap_m':sample.gap_m,'payload':sample.payload,
                            'physical_hardware_verified':False}
            raise ExecutionFault('gripper endpoint timeout')
        except Exception as exc:self._fault(exc,handle)


class SimulatedTransport:
    """Clocked driver double, not a physics simulator or real payload sensor."""
    simulation=True
    def __init__(self, joints=(0.,1.,-1.,0.,.2,0.), fault=None):
        self.q=np.array(joints,float);self.t=1.;self.sequence=1;self.gap=.08
        self.payload='empty';self.fault=fault;self.active=None;self.counter=0;self.calls=[]

    def now(self):return self.t
    def joints(self):
        return JointSample(self.sequence,self.t if self.fault!='stale' else 0.,self.t,
                           JOINT_NAMES,tuple(self.q),self.fault=='controller')
    def gripper(self):
        return GripperSample(self.sequence,self.t,self.t,self.gap,self.payload,self.fault=='gripper')
    def send_trajectory(self,message):
        self.calls.append('trajectory')
        if self.fault=='rejected':return None
        self.counter+=1;self.active=(self.counter,'arm',message,self.t,self.q.copy())
        return self.counter
    def send_gripper(self,payload):
        self.calls.append('gripper');self.counter+=1
        self.active=(self.counter,'gripper',payload,self.t,None);return self.counter
    def status(self,handle):
        if self.active is None or handle!=self.active[0]:return 'unknown'
        if self.fault=='aborted':return 'aborted'
        duration=self.active[2]['points'][-1]['time_from_start_s'] if self.active[1]=='arm' else .5
        return 'succeeded' if self.t-self.active[3]>=duration else 'executing'
    def advance(self,dt):
        self.t+=dt
        if self.fault!='repeated':self.sequence+=1
        if self.active is None or self.fault in ('stuck','aborted'):return
        _,kind,message,start,initial=self.active
        if kind=='arm':
            points=message['points'];elapsed=self.t-start
            for i in range(1,len(points)):
                if elapsed <= points[i]['time_from_start_s']:
                    a,b=points[i-1],points[i]
                    u=(elapsed-a['time_from_start_s'])/(b['time_from_start_s']-a['time_from_start_s'])
                    self.q=(1-u)*np.array(ordered_joint_feedback(message['joint_names'],a['positions']))+u*np.array(ordered_joint_feedback(message['joint_names'],b['positions']))
                    break
            else:self.q=np.array(ordered_joint_feedback(message['joint_names'],points[-1]['positions']))
        elif self.t-start >= .5:
            self.gap=message['position'][0]
            self.payload='held' if self.gap==0 and self.fault=='held' else 'empty'
    def cancel(self,handle):self.calls.append('cancel');self.active=None
    def stop(self):self.calls.append('stop');self.active=None
