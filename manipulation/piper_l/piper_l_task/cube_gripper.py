"""PiPER-L replacement for D1 commandGripper/verifyHeldObject.

Inject the installed SDK effector and fresh passive feedback. Does not import
SDK/CAN, enable the arm, set zeros, reset, release on error or infer payload
from an API acknowledgement. Width+force is contact evidence, not lift evidence.
"""
import math
from .gripper_bench import check_status


class CubeGripper:
    def __init__(self,effector,read,guard,*,clock,sleep,force_n=1.,emit=lambda *_:None,contact_ready=lambda:True):
        if not math.isfinite(force_n) or not 0<force_n<=1.:raise ValueError('commissioning force <=1N required')
        self.effector,self.read,self.guard=effector,read,guard
        self.clock,self.sleep,self.force,self.emit=clock,sleep,force_n,emit
        self.contact_ready=contact_ready
        self.failed=False;self.last=-math.inf

    def sample(self,allow_disabled=False):
        # A pending velocity sample must resolve BEFORE a new jaw write.
        # Legacy guards return None on success; explicit False means pending.
        from .velocity_monitor import DISAGREEMENT_TIMEOUT_S,MOTOR_PERIOD_S
        deadline=self.clock()+DISAGREEMENT_TIMEOUT_S+2*MOTOR_PERIOD_S
        while self.guard() is False:
            if self.clock()>=deadline:raise RuntimeError('arm velocity pending during jaw control')
            self.sleep(.01)
        fresh_deadline=self.clock()+.3
        while True:
            s=self.read();mode,width,force,flags=s.values
            now=self.clock()
            if (not math.isfinite(s.timestamp) or not 0<=now-s.timestamp<=.3
                or not math.isfinite(force)):
                raise RuntimeError('stale/repeated/invalid gripper feedback')
            if s.timestamp>self.last:
                break
            if now>=fresh_deadline:
                raise RuntimeError('stale/repeated/invalid gripper feedback')
            self.sleep(.01)
            guard_deadline=self.clock()+DISAGREEMENT_TIMEOUT_S+2*MOTOR_PERIOD_S
            while self.guard() is False:
                if self.clock()>=guard_deadline:raise RuntimeError('arm velocity pending during jaw control')
                self.sleep(.01)
        self.last=s.timestamp
        if type(flags) is not int or flags&0xBF:raise RuntimeError('gripper protection or homing')
        if allow_disabled:
            if mode!='width' or not math.isfinite(width) or not 0<=width<=.105:
                raise RuntimeError('width-mode stock gripper required')
        else:check_status(mode,width,flags)
        if abs(force)>max(self.force+.5,2.2):raise RuntimeError('gripper reported force exceeds limit')
        return s

    def _run(self,target,*,contact_width=None,contact_bounds=None,enable=False,empty_opening=False,
             checked_opening_range=None):
        if self.failed:raise RuntimeError('gripper fault latched; no automatic replay')
        try:
            if not math.isfinite(target) or not 0<=target<=.1:raise ValueError('bounded jaw target required')
            before=self.sample(allow_disabled=enable or empty_opening)
            if contact_width is not None:
                if contact_bounds is None:contact_bounds=(contact_width-.003,contact_width+.003)
                lo,hi=contact_bounds
                if not all(math.isfinite(v) for v in contact_bounds) or not 0<=lo<=hi<=.1:
                    raise ValueError('bounded physical contact-width range required')
                self.emit('GRIPPER_CONTACT_EXPECTATION',dict(target_width_m=target,
                    nominal_width_m=contact_width,contact_width_range_m=list(contact_bounds),force_limit_n=self.force))
            if empty_opening:
                # Explicit EMPTY pregrasp preparation, not a hold-only enable.
                # Plausible feedback slightly above100mm does not authorize an
                # above-range target or a zero/range rewrite. Request a normal
                # near-open target, no more than15mm from the measured opening.
                safe_width=(.09<=before.values[1]<=.105 and abs(target-before.values[1])<=.015+1e-9)
                if checked_opening_range is not None:
                    lo,hi=checked_opening_range
                    safe_width=0<=lo<=min(target,before.values[1]) and max(target,before.values[1])<=hi<=.105
                if enable or contact_width is not None or not .09<=target<=.1 or not safe_width:
                    raise ValueError('empty preparation requires near-open bounded jaws')
            # This SDK's move_gripper_m(status_code=1) also enables the jaws.
            # Initial enable must target the measured current width.
            if enable and abs(target-before.values[1])>.0005:raise ValueError('enable must retain current jaw width')
            reuse=(empty_opening and before.values[3]==64 and abs(before.values[1]-target)<=.001)
            at=self.clock()
            if reuse:
                self.emit('GRIPPER_ALREADY_OPEN_VERIFY_ONLY',dict(width_m=before.values[1],target_width_m=target,
                    gripper_command_sent=False))
            else:
                self.effector.move_gripper_m(value=target,force=self.force)
            deadline=at+5.;since=None;anchor=None
            _,width,force,flags=before.values
            while self.clock()<deadline:
                self.sleep(.02);s=self.sample(allow_disabled=enable or empty_opening)
                _,width,force,flags=s.values
                if checked_opening_range is not None and not lo<=width<=hi:
                    raise RuntimeError('gripper left the collision-checked width range')
                enabled=bool(flags&0x40)
                reached=enabled and abs(width-target)<=.001
                if contact_width is not None:
                    reached=(enabled and contact_bounds[0]<=width<=contact_bounds[1] and width+1e-9>=target+.0005
                             and .05<=abs(force)<=max(self.force+.5,2.2))
                if s.timestamp<=at or not reached:since=anchor=None;continue
                if anchor is None or abs(width-anchor)>.0005:since=self.clock();anchor=width
                elif self.clock()-since>=.5 and (contact_width is None or self.contact_ready()):
                    result=dict(width_m=width,reported_force_n=force,flags=flags,
                        contact_candidate=contact_width is not None,object_lift_verified=False)
                    if contact_width is not None:result['contact_width_range_m']=list(contact_bounds)
                    self.emit('GRIPPER_CONTACT_CANDIDATE' if contact_width is not None else 'GRIPPER_WIDTH_VERIFIED',result)
                    return result
            self.emit('GRIPPER_CONTACT_NOT_VERIFIED',dict(actual_width_m=width,
                reported_force_n=force,flags=flags,target_width_m=target,contact_width_range_m=contact_bounds,
                classification='no stable combination of width, force and enable; no lift'))
            raise TimeoutError('jaw endpoint/contact not verified; no lift or retry')
        except Exception:
            self.failed=True
            # Preserve arm and jaw commands; do not automatically drop a payload.
            raise

    def enable_hold(self):
        current=self.sample(allow_disabled=True)
        self.sleep(.02)
        return self._run(current.values[1],enable=True)

    def open(self,width):return self._run(width)

    def prepare_open_empty(self,width=.095,*,checked_opening_range=None):
        return self._run(width,empty_opening=True,checked_opening_range=checked_opening_range)

    def close(self,object_width,compression=.002,*,target_class='yellow_cube'):
        from .object_profiles import CLASSES
        if target_class in ('zucchini','bowl'):
            from .object_profiles import profiles
            fixed=profiles()[target_class]
            return self._run(fixed['gripper_close_width_m'],contact_width=fixed.get('width_m',object_width),
                contact_bounds=(fixed['gripper_contact_min_width_m'],fixed['gripper_contact_max_width_m']))
        minimum=.003 if target_class=='bowl' else .03
        if target_class not in CLASSES or not minimum<=object_width<=.08 or not .0005<=compression<=min(.003,object_width*.5):
            raise ValueError('measured cube width and bounded compression required')
        # A square's projected opposing-jaw width varies from its edge length
        # to its diagonal with in-plane yaw. Fixed closure stays below the edge
        # length; contact feedback is NOT required to equal the command target.
        # Existing3mm allowance remains; other object classes keep their bands.
        bounds=((max(0.,object_width-.003),min(.1,math.sqrt(2)*object_width+.003))
                if target_class=='yellow_cube' else None)
        return self._run(object_width-compression,contact_width=object_width,contact_bounds=bounds)
