"""PiPER-L tabletop *offline proposal* for a complete pick-return sequence.

This module NEVER connects to CAN/SDK, never enables motors and never authorizes
hardware movement. Every commanded waypoint still needs independent phase-aware
MoveIt checks, including permissible gripper-cube contact and held-object geometry.
"""
from __future__ import annotations
import math
from dataclasses import dataclass
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
from piper_l_task.hover_commands import sampled_path
from .cube_grasp import CubeGraspParameters
from .object_grasp import parameters as grasp_parameters


@dataclass(frozen=True)
class Phase:
    name: str
    clearance_m: float | None
    gripper_target_m: float | None = None
    permitted_contact: bool = False


def build_proposal(model, q0, top, normal, *, cube_width_m, initial_opening_m, cube=None, profile=CubeGraspParameters(), carry_only=False):
    """Return review-only multi-phase joint proposals or fail closed.

    IK keeps the currently verified orientation. Gripper width/force commands
    are *proposals*, not executable commands. No contact force is asserted.
    """
    q = np.array(model.validate(q0), dtype=float)
    top = np.asarray(top, dtype=float)
    n = np.asarray(normal, dtype=float)
    if top.shape != (3,) or n.shape != (3,) or not np.isfinite(top).all() or not np.isfinite(n).all():
        raise ValueError('finite 3-D cube top and normal required')
    if not .95 <= np.linalg.norm(n) <= 1.05: raise ValueError('invalid plane normal')
    n = n / np.linalg.norm(n)
    if n[2] < .9: raise ValueError('expected upward tabletop normal')
    if not .003 <= cube_width_m <= .20: raise ValueError('cube not near expected 50mm')
    if not .030 <= initial_opening_m <= .10: raise ValueError('unexpected starting gripper width')
    start = model.fk(q)
    r0 = start[:3,:3].copy()
    center = start[:3,3].copy()
    offset = float(np.dot(center-top,n))
    lateral_offset = (center-top) - offset*n
    lateral = float(np.linalg.norm(lateral_offset))
    if not .055 <= offset <= .150: raise ValueError(f'not at a live hover: {offset:.6f}m')
    if lateral > .004: raise ValueError(f'not within current 4mm visual alignment: {lateral:.6f}m')
    if float(np.dot(r0[:,2], -n)) < math.cos(math.radians(10)):
        raise ValueError('TCP approach is not downward')

    if cube is None:
        raise ValueError('measured cube box geometry required; historical width alone is insufficient')
    # A few mm of accepted hover error can be wider than the bowl wall.
    # Remove it during the high, open-jaw approach, before entering the rim.
    bowl_correction = np.zeros(3)
    if cube.get('class_name')=='bowl':
        bowl_correction = center-offset*n-np.asarray(cube['grasp_target_base_m'])
    params=grasp_parameters(cube,start,profile)
    insertion=params['insertion_m'];height=cube['dimensions_m'][2]
    # D1 confirmDescent semantics: build from THIS measured aligned pose.
    # Heights are strategy parameters relative to the newly measured object.
    # Preserve a sufficiently open starting jaw gap during approach. Only
    # widen if object geometry requires it; closure belongs at the grasp pose.
    approach_opening=max(initial_opening_m,params['opening_m'])
    if cube.get('class_name')=='zucchini':approach_opening=params['opening_m']
    phases=(Phase('set_pregrasp_width',None,approach_opening),
        Phase('approach_clearance',min(offset,.9*height)),
        Phase('approach_gate',min(offset,.36*height)),
        Phase('insert_to_side_grasp',-insertion),
        Phase('close_on_cube',None,params['close_target_m'],True),
        Phase('lift',profile.lift_distance_m-insertion,permitted_contact=True),
        Phase('replace',-insertion,permitted_contact=True),
        Phase('open_release',None,approach_opening,True),
        Phase('retreat',profile.retreat_clearance_m))
    if carry_only:
        phases=phases[:5]  # The first-contact runner stops at a measured clamp, NO lift/release.

    # Match the previous local IK convention: J4 near one degree is frozen.
    free = np.array([i for i in range(6) if i != 3 or abs(q[3]) > math.radians(1.1)], dtype=int)
    if len(free)<4: raise ValueError('insufficient free axes for constrained descent')
    commands_total = 0
    stages = []
    initial_q = q.copy()
    previous_center = center.copy()
    for phase in phases:
        if phase.gripper_target_m is not None:
            stages.append(dict(phase=phase.name, type='GRIPPER_PROPOSAL',
                target_width_m=phase.gripper_target_m, force_n=None,
                contact_permitted=phase.permitted_contact,
                note='Target only; NO driver enable, verified force or contact evidence'))
            continue
        goal_clearance = float(phase.clearance_m)
        goal_center = center+(goal_clearance-offset)*n-bowl_correction
        distance = float(np.linalg.norm(goal_center-previous_center))
        steps = max(1, int(math.ceil(distance/.002)))
        segment=[]
        begin=q.copy()
        for idx in range(1,steps+1):
            desired_pos = previous_center+(goal_center-previous_center)*idx/steps
            anchor=q.copy()
            lower=np.maximum(np.asarray(model.lower)[free],q[free]-math.radians(8))
            upper=np.minimum(np.asarray(model.upper)[free],q[free]+math.radians(8))
            if np.any(lower>=upper):raise ValueError('local IK bounds collapsed')
            def residual(x):
                j=anchor.copy();j[free]=x
                pose=model.fk(j)
                rot=Rotation.from_matrix(r0.T@pose[:3,:3]).as_rotvec()
                return np.r_[pose[:3,3]-desired_pos, .08*rot]
            fit=least_squares(residual,anchor[free],bounds=(lower,upper),max_nfev=150)
            goal=anchor.copy();goal[free]=fit.x
            path=sampled_path(q,[goal])
            if not path: raise ValueError('canonical path produced zero points')
            for point in path:
                q_new=np.asarray(model.validate(point))
                pose=model.fk(q_new)
                d=pose[:3,3]-desired_pos
                deviation=float(np.linalg.norm(d))
                orientation=float(Rotation.from_matrix(r0.T@pose[:3,:3]).magnitude())
                # For intermediate quantized waypoints, pose can differ from target;
                # enforce stage corridor and overall invariants separately below.
                step_error=pose[:3,3]-desired_pos
                lateral_now=float(np.linalg.norm(step_error-(step_error@n)*n))
                if lateral_now>.002 or orientation>math.radians(1):
                    raise ValueError(f'phase {phase.name}: lateral/orientation drift')
                if max(abs(q_new-q))>math.radians(1)+1e-8:
                    raise ValueError(f'phase {phase.name}: joint step >1deg')
                segment.append(q_new.tolist());q=q_new
                commands_total+=1
                if commands_total>profile.maximum_commands:raise ValueError('full grasp proposal path budget exceeded')
            pose=model.fk(q)
            pos_error=float(np.linalg.norm(pose[:3,3]-desired_pos))
            if pos_error>.001:
                raise ValueError(f'phase {phase.name}: IK position residual {pos_error:.4f}m')
        actual_clearance=float(np.dot(model.fk(q)[:3,3]-top,n))
        if abs(actual_clearance-goal_clearance)>.001:
            raise ValueError(f'phase {phase.name}: actual clearance does not match target')
        stages.append(dict(phase=phase.name, type='ARM_JOINT_PROPOSAL',
            from_joints_rad=begin.tolist(),command_joints_rad=segment,
            goal_joints_rad=q.tolist(),target_tcp_clearance_m=goal_clearance,
            achieved_tcp_clearance_m=actual_clearance,
            contact_permitted=phase.permitted_contact,
            collision_checked=False))
        previous_center=goal_center
    return dict(kind='PIPER_L_FULL_GRASP_OFFLINE_PROPOSAL',
        schema_version=2,units='m_rad',task_mode='pick-carry-held' if carry_only else 'legacy-pick-place',
        start_joints_rad=initial_q.tolist(),
        cube=cube,target_class=cube.get('class_name','yellow_cube'),grasp_parameters=params,source_strategy='D1 class strategy: FINETUNE -> confirmDescent -> GRASP -> attach -> LIFT',
        cube_width_m=cube_width_m,initial_gripper_width_m=initial_opening_m,
        initial_tcp_clearance_m=offset,initial_lateral_error_m=lateral,
        stage_count=len(stages),command_count=commands_total,stages=stages,
        gripper_hardware_ready=False,force_calibrated=False,
        permitted_contacts_implemented=False,held_object_collision_checked=False,
        full_trajectory_collision_checked=False,physical_tcp_accuracy_verified=False,
        hardware_execution_permitted=False,
        authorization='NONE: REVIEW AND COMMISSION FIRST; NOT AN EXECUTION MANIFEST')
