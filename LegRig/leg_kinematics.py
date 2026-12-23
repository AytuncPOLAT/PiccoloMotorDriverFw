"""Kinematics of a 3-DOF quadruped leg (hip abduction, hip flexion, knee).

Leg frame (right-handed, millimetres, origin at the hip centre):
    +x forward, +y to the left, +z up.

Joints:
    q1  hip abduction/adduction about +x.
    q2  hip flexion about the abducted +y axis.
    q3  knee about the same +y axis.

All angles zero = leg hanging straight down. With a "spherical" hip the abduction
and flexion axes intersect, i.e. hip_offset == 0.
"""

import math
from dataclasses import dataclass

import numpy as np

ENCODER_COUNTS_PER_REV = 16384


@dataclass
class LegGeometry:
    hip_offset: float = 0.0     # lateral distance from abduction axis to the thigh plane (0 = spherical hip)
    thigh: float = 150.0
    shank: float = 150.0
    knee_backward: bool = True  # knee points to -x (typical quadruped "dog" configuration)

    @property
    def max_reach(self) -> float:
        return self.thigh + self.shank

    @property
    def min_reach(self) -> float:
        return abs(self.thigh - self.shank)


def rot_x(angle: float) -> np.ndarray:
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])


def forward_kinematics(q, geometry: LegGeometry):
    """Return dict of world points: hip, hip_plane (thigh plane origin), knee, foot."""
    q1, q2, q3 = q
    rx = rot_x(q1)
    hip_plane = np.array([0.0, geometry.hip_offset, 0.0])
    knee_local = hip_plane + geometry.thigh * np.array([-math.sin(q2), 0.0, -math.cos(q2)])
    foot_local = knee_local + geometry.shank * np.array([-math.sin(q2 + q3), 0.0, -math.cos(q2 + q3)])
    return {
        "hip": np.zeros(3),
        "hip_plane": rx @ hip_plane,
        "knee": rx @ knee_local,
        "foot": rx @ foot_local,
    }


@dataclass
class IkResult:
    q: tuple
    foot: np.ndarray      # the foot position actually achieved (target clamped to the workspace)
    reachable: bool       # False when the requested target had to be clamped


def inverse_kinematics(target, geometry: LegGeometry) -> IkResult:
    x, y, z = (float(v) for v in target)
    d, l1, l2 = geometry.hip_offset, geometry.thigh, geometry.shank
    reachable = True

    # Abduction: in the y-z plane the foot lies at distance d along the thigh-plane normal.
    r_yz_sq = y * y + z * z
    if r_yz_sq < d * d + 1e-9:
        reachable = False
        r_yz_sq = d * d + 1e-6
    z_plane = -math.sqrt(r_yz_sq - d * d)
    q1 = math.atan2(z, y) - math.atan2(z_plane, d) if y * y + z * z > 1e-12 else 0.0
    q1 = math.atan2(math.sin(q1), math.cos(q1))

    # Planar two-link problem in the thigh plane.
    u, v = -x, -z_plane
    dist = math.hypot(u, v)
    lo, hi = geometry.min_reach + 1e-6, geometry.max_reach - 1e-6
    if dist > hi or dist < lo:
        reachable = False
        if dist > 1e-9:
            scale = (hi if dist > hi else lo) / dist
            u, v = u * scale, v * scale
        else:
            u, v = 0.0, lo
    cos_knee = (u * u + v * v - l1 * l1 - l2 * l2) / (2.0 * l1 * l2)
    q3 = math.acos(max(-1.0, min(1.0, cos_knee)))
    if geometry.knee_backward:
        q3 = -q3
    q2 = math.atan2(u, v) - math.atan2(l2 * math.sin(q3), l1 + l2 * math.cos(q3))

    q = (q1, q2, q3)
    foot = forward_kinematics(q, geometry)["foot"]
    if reachable and np.linalg.norm(foot - np.array([x, y, z])) > 1e-3:
        reachable = False
    return IkResult(q, foot, reachable)


def jacobian(q, geometry: LegGeometry, eps: float = 1e-6) -> np.ndarray:
    """3x3 foot Jacobian d(foot)/d(q) in mm/rad (central differences)."""
    jac = np.zeros((3, 3))
    for i in range(3):
        dq = np.zeros(3)
        dq[i] = eps
        plus = forward_kinematics(np.asarray(q) + dq, geometry)["foot"]
        minus = forward_kinematics(np.asarray(q) - dq, geometry)["foot"]
        jac[:, i] = (plus - minus) / (2.0 * eps)
    return jac


def static_joint_torques(q, geometry: LegGeometry, foot_force_n) -> np.ndarray:
    """Joint torques (Nm) for the foot to push with `foot_force_n` (N, leg frame): tau = J^T F."""
    return jacobian(q, geometry).T @ np.asarray(foot_force_n, dtype=float) / 1000.0


def joint_to_actuator_torques(tau, knee_coupled: bool) -> np.ndarray:
    """Map joint torques to actuator torques (power conserving: tau_a = T^-T tau_q with a = T q)."""
    t1, t2, t3 = tau
    return np.array([t1, t2 - t3, t3]) if knee_coupled else np.array([t1, t2, t3])


# ---------------------------------------------------------------------------
# Joint <-> motor mapping
# ---------------------------------------------------------------------------

def joint_to_actuator_angles(q, knee_coupled: bool):
    """Angles seen by the actuators. A knee motor mounted at the hip (belt/linkage drive)
    measures the shank angle relative to the abduction frame, i.e. q2 + q3."""
    q1, q2, q3 = q
    return (q1, q2, q2 + q3) if knee_coupled else (q1, q2, q3)


def actuator_to_joint_angles(a, knee_coupled: bool):
    a1, a2, a3 = a
    return (a1, a2, a3 - a2) if knee_coupled else (a1, a2, a3)


def angle_to_counts(angle: float, reference_angle: float, zero_counts: int, gear_ratio: float,
                    direction: int) -> int:
    return int(round(zero_counts + direction * gear_ratio * (angle - reference_angle)
                     * ENCODER_COUNTS_PER_REV / (2.0 * math.pi)))


def counts_to_angle(counts: int, reference_angle: float, zero_counts: int, gear_ratio: float,
                    direction: int) -> float:
    return reference_angle + (counts - zero_counts) * 2.0 * math.pi / (
        ENCODER_COUNTS_PER_REV * gear_ratio * direction)
