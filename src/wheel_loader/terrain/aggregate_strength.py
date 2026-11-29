"""Reduced failure-plane Mohr-Coulomb projection, not a full stress solver.

A single active aggregate slides against a stationary bank. Normal load is the
projection of aggregate weight on the failure-plane normal (quasi-static closure).
Only tangential COM momentum is projected; internal relative motion is retained.
This is a rate-independent plastic impulse, with no viscous damping parameter.
"""

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class StrengthResult:
    delta_velocity: np.ndarray
    force: np.ndarray
    normal_load_N: float
    normal_stress_Pa: float
    shear_strength_Pa: float
    shear_limit_N: float
    kinetic_change_J: float
    slip_speed_m_s: float


def project_aggregate(
    mass, velocity, area, angle, dt, friction_deg=32.0, cohesion_pa=0.0
):
    """Return a common velocity increment; callers apply it once to every member.

    Sum m_i*dv gives the external bank impulse. Redistribution preserves relative
    velocity. Its exact kinetic change is M*(v_COM.dv + |dv|²/2) <= 0.
    Tool reaction is NOT this bank force: it must be measured at native contacts.
    """
    velocity = np.asarray(velocity, float)
    if velocity.shape != (3,) or not np.isfinite(velocity).all():
        raise ValueError("Finite COM velocity required")
    if (
        not np.isfinite([mass, area, angle, dt, friction_deg, cohesion_pa]).all()
        or mass < 0
        or area < 0
        or dt <= 0
        or not 0 <= friction_deg < 89
        or cohesion_pa < 0
    ):
        raise ValueError("Invalid strength input")
    normal = np.array([-np.sin(angle), 0.0, np.cos(angle)])
    tangent = velocity - normal * np.dot(velocity, normal)
    speed = float(np.linalg.norm(tangent))
    load = mass * 9.81 * max(normal[2], 0.0)
    stress = load / area if area > 0 else 0.0
    strength = (
        cohesion_pa + stress * np.tan(np.deg2rad(friction_deg)) if area > 0 else 0.0
    )
    limit = strength * area
    impulse = min(limit * dt, mass * speed)
    dv = -(impulse / mass) * tangent / speed if mass > 0 and speed > 0 else np.zeros(3)
    change = float(mass * (velocity @ dv + 0.5 * dv @ dv))
    assert change <= 1e-10, "Plastic projection must not create kinetic energy"
    return StrengthResult(
        dv, mass * dv / dt, load, stress, strength, limit, change, speed
    )


def contact_wrench(forces, normals, points, reference, torques=None):
    """World-frame forces ON bucket; normal vectors follow each force's sign.

    Include native rolling/torsional contact torques, not only r cross F.
    """
    f = np.asarray(forces, float).reshape(-1, 3)
    n = np.asarray(normals, float).reshape(-1, 3)
    p = np.asarray(points, float).reshape(-1, 3)
    if f.shape != n.shape or f.shape != p.shape:
        raise ValueError("Contact arrays must match")
    normal = n * np.sum(f * n, axis=1)[:, None]
    moment = np.cross(p - np.asarray(reference), f).sum(0)
    if torques is not None:
        moment += np.asarray(torques).reshape(-1, 3).sum(0)
    return {
        "force": f.sum(0),
        "normal": normal.sum(0),
        "shear": (f - normal).sum(0),
        "moment": moment,
        "resultant_N": float(np.linalg.norm(f.sum(0))),
        "sum_magnitudes_N": float(np.linalg.norm(f, axis=1).sum()),
        "count": len(f),
    }
