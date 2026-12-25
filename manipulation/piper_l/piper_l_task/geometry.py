"""Explicit SI/frame conventions; no D1 joint-angle conversion."""
from __future__ import annotations

import numpy as np
from scipy.spatial.transform import Rotation


def vector(value, size=3):
    a = np.asarray(value, dtype=float)
    if a.shape != (size,) or not np.isfinite(a).all():
        raise ValueError(f"expected {size} finite values")
    return a


def unit(value):
    a = vector(value)
    if np.linalg.norm(a) < 1e-9:
        raise ValueError("zero direction")
    return a / np.linalg.norm(a)


def transform(value):
    a = np.asarray(value, dtype=float)
    if a.shape != (4, 4) or not np.isfinite(a).all():
        raise ValueError("expected finite 4x4 transform")
    if (not np.allclose(a[3], [0, 0, 0, 1], atol=1e-8)
            or not np.allclose(a[:3, :3].T @ a[:3, :3], np.eye(3), atol=1e-7)
            or not np.isclose(np.linalg.det(a[:3, :3]), 1., atol=1e-7)):
        raise ValueError("transform is not rigid/right-handed")
    return a.copy()


def xyz_rpy(xyz, rpy):
    t = np.eye(4)
    t[:3, 3] = vector(xyz)
    t[:3, :3] = Rotation.from_euler("xyz", vector(rpy)).as_matrix()
    return t


def point_in_frame(t, point):
    return (transform(t) @ np.r_[vector(point), 1.])[:3]


def downward_pose(position, closing_axis, gravity_up):
    """Task TCP +Y closes fingers, +Z approaches object; rotate via TCP calibration."""
    z = -unit(gravity_up)
    y = vector(closing_axis) - np.dot(closing_axis, z) * z
    y = unit(y)
    t = np.eye(4)
    t[:3, :3] = np.column_stack((unit(np.cross(y, z)), y, z))
    t[:3, 3] = vector(position)
    return transform(t)


def rotation_from_up(normal):
    """Minimum rotation taking +Z to a unit normal, without ambiguous yaw fit."""
    n=unit(normal);cross=np.cross([0.,0.,1.],n);size=np.linalg.norm(cross)
    if size<1e-10:
        return np.eye(3) if n[2]>0 else Rotation.from_rotvec([np.pi,0.,0.]).as_matrix()
    return Rotation.from_rotvec(cross*(np.arctan2(size,n[2])/size)).as_matrix()
