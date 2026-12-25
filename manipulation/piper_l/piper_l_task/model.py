"""Official PiPER-L URDF FK/IK. Kinematic feasibility is NOT collision clearance."""
from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from .geometry import transform, vector, xyz_rpy


@dataclass(frozen=True)
class IKResult:
    joints_rad: tuple[float, ...]
    position_error_m: float
    rotation_error_rad: float
    collision_checked: bool = False


class PiperLModel:
    def __init__(self, urdf=None, flange_from_tcp=None):
        if flange_from_tcp is None:
            raise ValueError("explicit flange_from_tcp required; no inherited D1 TCP")
        self.flange_from_tcp = transform(flange_from_tcp)
        self.urdf = Path(urdf or Path(__file__).parents[1] / "vendor/piper_l_description.urdf")
        root = ET.parse(self.urdf).getroot()
        if root.get("name") != "piper_l":
            raise ValueError("PiPER-L model required, not generic PiPER")
        self.names = tuple(f"joint{i}" for i in range(1, 7))
        self.origins, self.axes, self.lower, self.upper, self.velocities = [], [], [], [], []
        for name in self.names:
            j = root.find(f"joint[@name='{name}']")
            if j is None or j.get("type") != "revolute":
                raise ValueError(f"missing revolute {name}")
            origin, limit = j.find("origin"), j.find("limit")
            self.origins.append(xyz_rpy(list(map(float, origin.get("xyz").split())),
                                        list(map(float, origin.get("rpy").split()))))
            self.axes.append(vector(list(map(float, j.find("axis").get("xyz").split()))))
            self.lower.append(float(limit.get("lower")))
            self.upper.append(float(limit.get("upper")))
            self.velocities.append(float(limit.get("velocity")))
        self.lower, self.upper = np.array(self.lower), np.array(self.upper)

    def validate(self, joints):
        q = vector(joints, 6)
        if np.any(q < self.lower) or np.any(q > self.upper):
            raise ValueError("joint state outside official PiPER-L limits")
        return q

    def fk(self, joints):
        q = self.validate(joints)
        t = np.eye(4)
        for origin, axis, angle in zip(self.origins, self.axes, q):
            turn = np.eye(4)
            turn[:3, :3] = Rotation.from_rotvec(axis * angle).as_matrix()
            t = t @ origin @ turn
        return t @ self.flange_from_tcp

    def ik(self, target, seed, attempts=8):
        target, seed = transform(target), self.validate(seed)
        if not 1 <= attempts <= 64:
            raise ValueError("bounded IK attempts required")
        def residual(q):
            actual = self.fk(q)
            return np.r_[actual[:3, 3] - target[:3, 3],
                         .2 * Rotation.from_matrix(target[:3, :3].T @ actual[:3, :3]).as_rotvec()]
        rng = np.random.default_rng(16)
        best = None
        for index in range(attempts):
            start = seed if index == 0 else rng.uniform(self.lower, self.upper)
            fit = least_squares(residual, start, bounds=(self.lower, self.upper), max_nfev=180)
            actual = self.fk(fit.x)
            p = float(np.linalg.norm(actual[:3, 3] - target[:3, 3]))
            r = float(Rotation.from_matrix(target[:3, :3].T @ actual[:3, :3]).magnitude())
            if p <= .002 and r <= np.deg2rad(1.):
                candidate = IKResult(tuple(fit.x), p, r)
                if best is None or np.linalg.norm(fit.x-seed) < np.linalg.norm(np.array(best.joints_rad)-seed):
                    best = candidate
        if best is None:
            raise ValueError("no kinematically feasible endpoint; reposition, do not clamp target")
        return best
