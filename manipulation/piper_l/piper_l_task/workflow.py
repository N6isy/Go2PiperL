"""Transport-independent pickup/return/drop workflow and explicit mock backend.

Offline validation of sequencing, NOT a physics simulator or collision planner.
The backend boundary owns planning, fresh measured feedback and execution ACKs.
No ROS publisher, CAN connection or subprocess is created in this module.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Protocol

from .strategies import CLASSES, ObjectGeometry, candidates
from .geometry import transform


class TaskFault(RuntimeError):
    pass


@dataclass(frozen=True)
class Feedback:
    source_sequence: int
    source_stamp_s: float
    received_s: float
    arm_fault: bool = False
    folded_verified: bool = False


def require_fresh(feedback, now, previous_sequence=-1, max_age_s=.5):
    if (type(feedback.source_sequence) is not int
            or feedback.source_sequence <= previous_sequence
            or not all(math.isfinite(v) for v in
                       (now, feedback.source_stamp_s, feedback.received_s, max_age_s))
            or not 0 < max_age_s <= 1.
            or not 0 <= now-feedback.received_s <= max_age_s
            or not 0 <= now-feedback.source_stamp_s <= max_age_s):
        raise TaskFault("stale/repeated/future source feedback; no next motion")
    if feedback.arm_fault:
        raise TaskFault("arm controller fault; not a safe empty grasp")


class ArmBackend(Protocol):
    simulation: bool
    now: float
    def feedback(self) -> Feedback: ...
    def plan_chain(self, selected, release_pose) -> object:
        """Plan complete approach/descent/lift/carry/drop/recovery with full scene."""
        ...
    def move(self, phase: str, plans: object) -> bool:
        """Only true after accepted execution AND measured endpoint validation."""
        ...
    def grip(self, opening_m: float) -> bool:
        """Boolean means independent object-secured evidence on close."""
        ...
    def base(self, phase: str) -> bool: ...
    def stop(self) -> None: ...


class MockBackend:
    simulation = True
    def __init__(self, *, miss_class=None, fault_phase=None):
        self.now = 0.
        self.sequence = 0
        self.events = []
        self.miss_class, self.fault_phase = miss_class, fault_phase
        self.current_class = None
        self.folded = True

    def feedback(self):
        self.now += .01
        self.sequence += 1
        return Feedback(self.sequence, self.now, self.now, folded_verified=self.folded)

    def plan_chain(self, selected, release_pose):
        self.current_class = selected.class_name
        self.events.append(("mock_plan_chain", self.current_class))
        if self.fault_phase == "plan":
            raise TaskFault("injected planning failure")
        return {"candidate": selected, "release": release_pose, "mock_only": True}

    def move(self, phase, plans):
        self.events.append((phase, self.current_class))
        if self.fault_phase == phase:
            raise TaskFault("injected execution fault at "+phase)
        self.folded = phase in ("carry", "stow")
        self.now += 1.
        return True

    def grip(self, opening_m):
        self.events.append(("open" if opening_m > 0 else "close", self.current_class))
        if self.fault_phase == "gripper":
            raise TaskFault("injected gripper fault")
        return opening_m > 0 or self.current_class != self.miss_class

    def base(self, phase):
        if not self.folded:
            raise TaskFault("base motion refused: arm not folded")
        self.events.append((phase, self.current_class))
        if self.fault_phase == phase:
            raise TaskFault("injected base handoff fault")
        self.now += 1.
        return True

    def stop(self):
        self.events.append(("stop", self.current_class))


class TaskRunner:
    def __init__(self, backend):
        if backend.simulation is not True:
            raise TaskFault("real executor not commissioned; offline release only")
        self.backend = backend
        self.last_sequence = -1
        self.completed = []
        self.results = []

    def check(self, folded=False):
        feedback = self.backend.feedback()
        require_fresh(feedback, self.backend.now, self.last_sequence)
        self.last_sequence = feedback.source_sequence
        if folded and not feedback.folded_verified:
            raise TaskFault("folded endpoint not verified")

    def move(self, phase, plans):
        self.check()
        if self.backend.move(phase, plans) is not True:
            raise TaskFault("execution/endpoint not confirmed: "+phase)
        self.check(folded=phase in ("carry", "stow"))

    def cycle(self, obj: ObjectGeometry, release_pose):
        if obj.class_name in self.completed:
            raise TaskFault("class already processed")
        try:
            release_pose = transform(release_pose)
            self.check(folded=True)
            options = candidates(obj, obj.class_name)
            # A production backend must rank IK and validate downstream descent
            # before accepting a chain. Mock picks index 0, never calls MoveIt.
            plans = self.backend.plan_chain(options[0], release_pose)
            if plans is None:
                raise TaskFault("complete plan required before approach")
            self.move("observe", plans)
            self.check()
            if self.backend.grip(options[0].opening_m) is not True:
                raise TaskFault("gripper opening not confirmed")
            self.move("pregrasp", plans)
            self.move("descend", plans)
            self.check()
            secured = self.backend.grip(0.)
            if type(secured) is not bool:
                raise TaskFault("grasp evidence unavailable")
            self.move("lift", plans)
            self.move("carry", plans)
            self.check(folded=True)
            if self.backend.base("stand_return_dock") is not True:
                raise TaskFault("return/dock not verified")
            self.check(folded=True)
            self.move("release_approach", plans)
            self.check()
            if self.backend.grip(options[0].opening_m) is not True:
                raise TaskFault("gripper release opening not confirmed")
            self.move("stow", plans)
            result = {"class_name": obj.class_name, "simulation": True,
                      "outcome": "simulated_grasp" if secured else "simulated_safe_empty_fallback",
                      "real_pickup_claimed": False, "collision_checked": False,
                      "folded_verified": True, "return_dock_simulated": True,
                      "drop_simulated": True}
            self.completed.append(obj.class_name)
            self.results.append(result)
            return result
        except Exception:
            self.backend.stop()
            raise

    def three_cycles(self, discovered, release_pose):
        if len(discovered) != 3 or {o.class_name for o in discovered} != set(CLASSES):
            raise TaskFault("one object of each class required")
        try:
            for index, obj in enumerate(discovered):
                if index:
                    self.check(folded=True)
                    if self.backend.base("patrol_next") is not True:
                        raise TaskFault("patrol handoff failed")
                self.cycle(obj, release_pose)
        except Exception:
            # Includes failures BETWEEN cycles, not only inside arm pickup.
            self.backend.stop()
            raise
        return {"mode": "offline_mock_NOT_robot_or_physics_sim", "completed": list(self.completed),
                "final_stop": "basket", "cycles": list(self.results)}
