"""D1 cube pick sequencing with injected PiPER-L perception/planning/execution.

Same stop-and-look FINETUNE and live confirmDescent boundaries as the original
YellowCubePickStrategy/PickObject server. No CAN/SDK import or automatic recovery.
The runtime owns commissioned, checked paths and measured execution evidence.
"""
import math


class D1CubeTask:
    def __init__(self,runtime,*,max_corrections=6,max_total_m=.060,target_class='yellow_cube'):
        if type(max_corrections) is not int or not 1<=max_corrections<=8 or not 0<max_total_m<=.060:
            raise ValueError('bounded FINETUNE budget required')
        from .object_profiles import CLASSES
        if target_class not in CLASSES:raise ValueError('unsupported target class')
        self.target_class=target_class
        self.runtime=runtime;self.max_corrections=max_corrections;self.max_total=max_total_m
        self.last_stamp=-math.inf;self.events=[];self.failed=False

    def observe(self,stage):
        obs=self.runtime.observe(stage)
        stamp=obs['sample']['camera_stamp_s']
        # The live RGB-D collector validates frame freshness against the
        # camera-server receipt time *at acquisition*, before YOLO/geometry
        # inference. Do not reject a valid frame merely because inference
        # takes longer than five seconds. Injected/legacy runtimes without
        # acquisition evidence retain their original bounded-age check.
        receipt=obs.get('capture_checked_at_time_s')
        stamp_valid=isinstance(stamp,(int,float)) and math.isfinite(stamp)
        if not stamp_valid:
            age_valid=False
        elif receipt is None:
            age_valid=0 <= self.runtime.now()-stamp <= 5.
        else:
            age_valid=(isinstance(receipt,(int,float)) and math.isfinite(receipt)
                       and -.05 <= receipt-stamp <= .5)
        if (not isinstance(stamp,(int,float)) or not math.isfinite(stamp)
            or not age_valid or stamp<=self.last_stamp
            or obs['report']['status']!='GEOMETRY_PROPOSAL_ONLY'
            or obs['report']['target_class']!=self.target_class
            or obs['report']['actual_start_joints_rad']!=obs['sample']['joints_rad']):
            raise RuntimeError('new synchronized live cube/robot observation required')
        self.last_stamp=stamp;self.events.append(stage);return obs

    def move(self,phase,plan):
        evidence=self.runtime.execute_checked(phase,plan)
        if not isinstance(evidence,dict) or evidence.get('measured_endpoint') is not True:
            raise RuntimeError('execution acknowledgement is not measured arrival: '+phase)
        self.events.append(phase)

    def _measure_finetune(self, stage, previous):
        obs = self.observe(stage)
        local = self.runtime.plan_finetune(obs)
        error = local['error_m']
        if not math.isfinite(error) or not 0 <= error <= .060:
            raise RuntimeError('invalid local visual error')
        if previous is not None and error > previous + .003:
            raise RuntimeError('FINETUNE diverged; no next correction')
        return obs, local, error

    def fine_tune(self):
        previous=None;total=0.
        reobserved = False
        for index in range(self.max_corrections+1):
            obs, local, error = self._measure_finetune('FINETUNE_GRASP', previous)
            if (local.get('aligned') is not True and previous is not None
                    and previous-error < .001 and index < self.max_corrections and not reobserved):
                print(f'FINETUNE_REOBSERVE_WITHOUT_MOTION previous_mm={previous*1000:.2f} '
                      f'current_mm={error*1000:.2f}', flush=True)
                reobserved = True
                obs, local, error = self._measure_finetune('FINETUNE_REOBSERVE', previous)
            if local.get('aligned') is True:
                if error>.004:raise RuntimeError('false FINETUNE alignment claim')
                return obs
            distance=local['correction_distance_m']
            if not math.isfinite(distance) or not 0<distance<=.012+1e-9:
                raise RuntimeError('FINETUNE step exceeds reviewed12mm')
            if index==self.max_corrections or total+distance>self.max_total+1e-9:
                raise RuntimeError('FINETUNE budget exhausted; hold current position')
            if previous is not None and previous-error<.001:
                raise RuntimeError('FINETUNE not converging; hold current position')
            self.move('FINETUNE_CORRECTION',local)
            previous=error;total+=distance
        raise AssertionError('bounded loop')

    def run(self):
        if self.failed:raise RuntimeError('task fault latched; no automatic retry')
        try:
            coarse=self.observe('COARSE')
            pregrasp=self.runtime.prepare_pick(coarse)  # Existing four-way candidate+MoveIt checks.
            self.runtime.open_checked(pregrasp['opening_m'])
            self.move('MOVE_PREGRASP',pregrasp)
            aligned=self.fine_tune()
            # Fresh close-range geometry + actual joints; never a saved descent.
            plan=self.runtime.confirm_descent_and_escape(aligned)
            if plan.get('all_phases_collision_checked') is not True:
                raise RuntimeError('loaded escape and replace path must be checked before grasp')
            self.move('DESCEND',plan)
            contact=self.runtime.close_checked(plan['object_width_m'])
            if contact.get('contact_candidate') is not True:
                raise RuntimeError('jaw command alone is not contact evidence')
            self.runtime.attach_estimated_object(plan)
            self.move('LIFT',plan)
            if self.runtime.verify_object_follows(plan) is not True:
                raise RuntimeError('payload follow/slip verification failed; hold, do not release automatically')
            self.move('REPLACE',plan)
            if self.runtime.verify_support(plan) is not True:raise RuntimeError('support not verified; do not release')
            self.runtime.release_checked(plan['opening_m'])
            self.runtime.detach_estimated_object(plan)
            self.move('RETREAT',plan)
            return dict(outcome='cube_pick_lift_replace_verified',events=self.events,
                        hardware_execution=not self.runtime.simulation)
        except Exception as exc:
            self.failed=True
            self.runtime.fail_hold(str(exc))  # Existing monitored hold/fault policy; no blind reset.
            raise
