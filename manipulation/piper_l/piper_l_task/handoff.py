"""Exclusive Go2/arm ownership protocol exercised with simulated feedback only.

This is NOT connected to /api/sport/request or the production D1 gateway.
"""
from contextlib import contextmanager
from dataclasses import dataclass
import math
import numpy as np

from .execution_checks import EndpointMonitor


@dataclass(frozen=True)
class BaseEvidence:
    sequence:int
    source_time_s:float
    received_time_s:float
    posture:str  # down / standing
    stationary:bool
    fault:bool=False
    simulation:bool=True


class HandoffFault(RuntimeError):pass


class HandoffCoordinator:
    def __init__(self,folded_joints, *, simulation=True):
        if simulation is not True:raise HandoffFault('hardware Go2 bridge not commissioned')
        self.monitor=EndpointMonitor(folded_joints)
        self.owner='idle';self.faulted=False;self.base_sequence=-1;self.events=[]

    def base_fresh(self,evidence,now):
        if (evidence.simulation is not True or evidence.fault or evidence.stationary is not True
                or type(evidence.sequence) is not int or evidence.sequence<=self.base_sequence
                or not all(math.isfinite(v) for v in (now,evidence.source_time_s,evidence.received_time_s))
                or not 0 <= now-evidence.source_time_s <= .5
                or not 0 <= now-evidence.received_time_s <= .5):
            raise HandoffFault('base evidence invalid/stale/repeated/not stationary')
        self.base_sequence=evidence.sequence

    @contextmanager
    def lease(self,owner,base,now,*,arm=None,payload=None,payload_source_time_s=None):
        try:
            if self.faulted or self.owner!='idle':raise HandoffFault('faulted or ownership conflict')
            self.base_fresh(base,now)
            if owner=='arm':
                if base.posture not in ('down','standing'):raise HandoffFault('unknown base posture')
            elif owner=='base':
                if arm is None or payload not in ('held','empty') or payload_source_time_s is None:
                    raise HandoffFault('folded joint and independent payload evidence required')
                if not math.isfinite(payload_source_time_s) or not 0 <= now-payload_source_time_s <= .5:
                    raise HandoffFault('stale payload evidence')
                # Source must have dwelled folded in update_folded before lease.
                if not self.monitor.update(arm,now):raise HandoffFault('folded dwell not verified')
            else:raise HandoffFault('unknown owner')
            self.owner=owner;self.events.append('grant_'+owner)
            yield
            self.events.append('release_'+owner)
        except Exception:
            self.faulted=True;self.events.append('STOP_REQUIRED');raise
        finally:self.owner='idle'

    def update_folded(self,arm,now):
        if self.faulted:raise HandoffFault('fault latched')
        try:return self.monitor.update(arm,now)
        except Exception:
            self.faulted=True;self.events.append('STOP_REQUIRED');raise

    def validate_arm_phase(self,phase,base):
        if self.owner!='arm' or self.faulted:raise HandoffFault('no arm ownership')
        if phase in ('observe','pregrasp','descend','close','lift') and base.posture!='down':
            self.faulted=True;raise HandoffFault('pickup requires Go2 down')
        if phase=='release' and base.posture!='standing':
            self.faulted=True;raise HandoffFault('basket release requires stationary standing')
