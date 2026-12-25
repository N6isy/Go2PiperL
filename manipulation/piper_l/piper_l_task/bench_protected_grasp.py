"""Protected first grasp: open -> approach -> insert -> close -> hold. No lift."""
import math
from .bench_tabletop_descent import BenchTabletopDescent, sdk_grasp_feedback, sdk_grasp_hold_sample
from .bench_home import healthy
from .bench_failure import TrackingDeviation
from .hold_evidence import HoldEvidence
from .cube_gripper import CubeGripper

_GRASP_HOLD_LIMIT = math.radians(.25)
_CLOSURE_JOINT_LIMIT = math.radians(3.0)
_CLOSURE_TCP_DISPLACEMENT_M = .002
_CLOSURE_TCP_ROTATION_RAD = math.radians(1)
_CLOSURE_SETTLE_DEADLINE_S = 3.0
_CLOSURE_DWELL_S = .25
_CLOSURE_FRESH_GAP_S = .3


class BowlJawSettling:
    """Allow bounded contact deflection while preserving the pre-close pose limit."""

    def __init__(self, policy, anchor, model, bowl):
        import numpy as np
        from .finger_contact_geometry import finger_surfaces
        self.policy = policy
        self.anchor = anchor.joints + anchor.motors
        self.model = model
        self.tcp = model.fk(anchor.joints)
        self.support_normal = np.asarray(bowl['normal'])
        self.support_offset = bowl['table_offset_m']
        # Jaw transforms are affine in aperture. Both extremes bound the
        # entire closing motion, so the stock vertices are computed once.
        self.finger_points = np.concatenate([
            finger_surfaces(gap,index,model.flange_from_tcp)[0].reshape(-1,3)
            for gap in (0.,.1) for index in (1,2)
        ])
        self.sent_at = None
        self.stable_since = None
        self.stable_pose = None
        self.last_times = anchor.source_times
        self.ready = False

    def check_envelope(self, sample):
        import numpy as np
        from .cube_grasp import MINIMUM_FINGER_SUPPORT_CLEARANCE_M
        if max(abs(a-b) for a,b in zip(sample.joints,self.anchor[:6])) > _CLOSURE_JOINT_LIMIT:
            raise TrackingDeviation('bowl closure exceeded joint corridor')
        tcp=self.model.fk(sample.joints)
        plane_normal_tcp=tcp[:3,:3].T@self.support_normal
        clearance=float(tcp[:3,3]@self.support_normal+self.support_offset
                        +np.min(self.finger_points@plane_normal_tcp))
        if clearance<MINIMUM_FINGER_SUPPORT_CLEARANCE_M:
            raise TrackingDeviation(f'bowl closure finger clearance {clearance*1000:.2f} mm')

    def check(self, sample):
        if self.sent_at is None:
            return sdk_grasp_hold_sample(self.policy,sample,self.anchor,label='jaw_hold')
        sdk_grasp_feedback(self.policy,sample,label='jaw_hold')
        self.check_envelope(sample)
        now = self.policy.clock()
        if self.stable_pose is not None and max(abs(a-b) for a,b in zip(sample.joints, self.stable_pose[:6])) > math.radians(.5):
            self.stable_since = self.stable_pose = None
            self.ready = False
        if self.stable_pose is None:
            self.stable_pose = sample.joints+sample.motors
            self.stable_since = now
        self.ready = now-self.stable_since>=_CLOSURE_DWELL_S
        if now-self.sent_at>_CLOSURE_SETTLE_DEADLINE_S and not self.ready:
            raise TrackingDeviation('bowl closure joint feedback did not settle')
        return True

def continuous_descent_plan(proposal):
 stages=proposal['stages'][1:4]
 if [s['phase'] for s in stages]!=['approach_clearance','approach_gate','insert_to_side_grasp']:
  raise ValueError('reviewed D1 descent phase order required')
 last=stages[0]['from_joints_rad'];start=list(last);commands=[]
 for stage in stages:
  if list(stage['from_joints_rad'])!=list(last):raise ValueError('descent stage chain mismatch')
  path=stage['command_joints_rad']
  if not path or list(path[-1])!=list(stage['goal_joints_rad']):raise ValueError('descent endpoint mismatch')
  commands.extend(path);last=stage['goal_joints_rad']
 return dict(start_joints_rad=start,goal_joints_rad=list(last),
             command_joints_rad=commands,execution_mode='timed_stream')

class BenchProtectedGrasp(BenchTabletopDescent):
 def first_contact(self,proposal,read_gripper):
  self.expected_jaw_width=None
  if self.speed_percent not in (1,5):raise ValueError('1% protected commissioning only')
  initial=self.read('protected_grasp_preflight');healthy(initial)
  sdk=bool(getattr(self,'use_sdk_checked_waypoints',False))
  if sdk:self.emit('SDK_PROTECTED_GRASP_ROUTE_SELECTED',dict(
   backend='sdk_checked_waypoints',phases=['approach_clearance','approach_gate','insert_to_side_grasp'],
   contact_guard=True,release_permitted=False))
  if not all(initial.enabled) or (initial.ctrl_mode,initial.motion_mode)!=(1,1):raise ValueError('ready enabled CAN/J required')
  start_tol = math.radians(1.0) if sdk else math.radians(.15)
  if max(abs(a-b) for a,b in zip(initial.joints,proposal['start_joints_rad']))>start_tol:raise ValueError('actual start changed')
  outer=self
  def jaws(settling=None):
   anchor=self.read('jaw_hold_anchor') if settling is None else None
   evidence=(None if sdk else HoldEvidence(anchor,goal=anchor.joints,adaptive_velocity=self.speed_percent==5))
   class Effector:
    def move_gripper_m(self,**kw):
     outer.wrote=True;outer.emit('command',dict(api='move_gripper_m',args=kw));outer.port.move_gripper_m(**kw)
     if settling is not None:settling.sent_at=outer.clock()
   def guard():
    s=self.read('jaw_hold_guard')
    self.emit('jaw_hold_guard',s)
    if settling is not None:
     return settling.check(s)
    if sdk:
     return sdk_grasp_hold_sample(self,s,anchor.joints+anchor.motors,label='jaw_hold')
    speed_ready=self.check_speed(s,reference_rate_deg_s=0.)
    hold_ready=evidence.check(s,self.clock())
    return speed_ready and hold_ready
   return CubeGripper(Effector(),read_gripper,guard,clock=self.clock,sleep=self.sleep,force_n=1.,emit=self.emit,
                      contact_ready=lambda:settling is None or settling.ready)
  self.phase='protected_gripper_prepare';jaws().enable_hold()
  self.phase='protected_pregrasp_width'
  current_width=read_gripper().values[1]
  target_width=proposal['stages'][0]['target_width_m']
  fixed_zucchini=proposal.get('target_class')=='zucchini' and abs(target_width-.060)<1e-9
  if target_width<current_width-.0005 and not fixed_zucchini:
   raise ValueError('pregrasp must preserve or widen the current opening; replan collision geometry')
  if abs(target_width-current_width)>.0005:
   jaws().open(target_width)
  else:
   self.emit('PREGRASP_OPENING_RETAINED',dict(width_m=current_width))
  self.expected_jaw_width=proposal['stages'][0]['target_width_m']
  plan=continuous_descent_plan(proposal)
  self.follow_no_contact(plan,maximum_commands=200,completed_phase='PROTECTED_CONTINUOUS_DESCENT_HELD')
  self.phase='protected_close_on_cube'
  self.expected_jaw_width=None
  opening=proposal['stages'][0]['target_width_m'];target=proposal['stages'][4]['target_width_m']
  compression=proposal.get('grasp_parameters',{}).get('compression_m',.002)
  target_class=proposal.get('target_class','yellow_cube')
  nominal=proposal.get('grasp_parameters',{}).get('width_m',target+compression)
  settling=(BowlJawSettling(self,self.read('jaw_hold_anchor'),self.bowl_closure_model,proposal['cube'])
            if sdk and target_class=='bowl' else None)
  result=jaws(settling).close(nominal,compression=compression,target_class=target_class)
  if result.get('contact_candidate') is not True:raise RuntimeError('no contact candidate; no lift')
  if settling is not None:
   self.emit('BOWL_CLOSURE_POSITION_SETTLED',dict(tcp_displacement_limit_mm=_CLOSURE_TCP_DISPLACEMENT_M*1000,
       elapsed_s=self.clock()-settling.sent_at))
  self.phase='protected_grasp_hold';anchor=self.read(self.phase);until=self.clock()+(.5 if sdk else 3.)
  width_tol=.004 if sdk else .001
  while self.clock()<until:
   s=self.read(self.phase);healthy(s)
   if not all(s.enabled) or (s.ctrl_mode,s.motion_mode)!=(1,1):raise RuntimeError('hold mode lost')
   if settling is not None:settling.check_envelope(s)
   if not sdk and max(abs(a-b) for a,b in zip(s.joints+s.motors,anchor.joints+anchor.motors))>_GRASP_HOLD_LIMIT:raise RuntimeError('grasp hold drift')
   grip=read_gripper();mode,width,force,flags=grip.values
   if mode!='width' or flags!=64 or abs(width-result['width_m'])>width_tol:raise RuntimeError('grip hold feedback changed')
   if sdk:
    sdk_grasp_hold_sample(self,s,anchor.joints+anchor.motors,label='grasp_hold')
   else:
    self.check_speed(s,reference_rate_deg_s=0.)
   self.sleep(.02)
  if settling is not None:
   self.emit('BOWL_POST_CLOSE_HOLD_POSE',s)
  self.emit('PROTECTED_GRIP_CONTACT_HELD_NO_LIFT',dict(**result,target_class=target_class,arm_enabled=True,lift_executed=False,physical_grasp_verified=False))
  return result
