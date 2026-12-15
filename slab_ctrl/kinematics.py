"""Exact planar kinematics, static-CoM equilibrium solver, and balanced motion primitives."""

from __future__ import annotations

import math
from dataclasses import dataclass
from enum import IntEnum

import numpy as np

from slab_sim.robot_params import RobotSpec, URDF_SPEC


class SlabMode(IntEnum):
    """High-level configuration / maneuver modes for SlabRobot."""

    COMPACT = 0          # Folded flat slab (front below body, back above body at -pi, -pi)
    QUAD_TALL = 1        # 4-wheel tall U-stance
    QUAD_LOW = 2         # 4-wheel low / wide stance
    QUAD_INVERTED = 3    # 4-wheel tall U-stance upside-down (pitch = pi)
    BALANCE_FRONT = 4    # 2-wheel upright balance on front wheels
    BALANCE_BACK = 5     # 2-wheel upright balance on back wheels
    SOMERSAULT_FWD = 6
    SOMERSAULT_BWD = 7


def wrap_angle(a: float) -> float:
    """Wrap angle to (-pi, pi]."""
    return float((a + math.pi) % (2.0 * math.pi) - math.pi)


def quintic(x: float) -> float:
    """C^2 smoothstep (zero velocity and zero acceleration at x=0 and x=1)."""
    x = float(np.clip(x, 0.0, 1.0))
    return x * x * x * (10.0 + x * (-15.0 + 6.0 * x))


def quat_to_rotmat(q: np.ndarray) -> np.ndarray:
    """Convert MuJoCo quaternion [w, x, y, z] to 3x3 rotation matrix."""
    w, x, y, z = (float(q[i]) for i in range(4))
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ], dtype=np.float64)


def quat_to_pitch_roll_yaw(q: np.ndarray) -> tuple[float, float, float]:
    """Extract singularity-free sagittal pitch in (-pi, pi], roll, and yaw from [w, x, y, z].

    pitch = 0 (upright), +pi/2 (nose down on front wheels), -pi/2 (nose up on back wheels), +-pi (inverted).
    """
    R = quat_to_rotmat(q)
    return (
        math.atan2(-R[2, 0], R[2, 2]),
        math.atan2(R[2, 1], math.hypot(R[2, 0], R[2, 2])),
        math.atan2(R[1, 0], R[0, 0]),
    )


def projected_gravity(q: np.ndarray) -> np.ndarray:
    """Unit gravity vector in body frame: R^T @ [0, 0, -1]."""
    w, x, y, z = (float(q[i]) for i in range(4))
    return np.array([-2.0 * (x * z - w * y), -2.0 * (y * z + w * x), -(1.0 - 2.0 * (x * x + y * y))], dtype=np.float32)


def planar_kinematics(pitch: float, q_f: float, q_b: float, spec: RobotSpec = URDF_SPEC) -> dict[str, np.ndarray]:
    """Compute world sagittal (x, z) positions of hips, axles, and total CoM relative to body center.

    Sign convention (matches slab.xml):
      pitch > 0 pitches +X nose DOWN; front_leg q_f=-pi/2 points DOWN; back_leg q_b=+pi/2 points DOWN.
    """
    L, l = spec.half_body_length, spec.leg_length
    lcx, _, lcz = spec.leg_com_offset
    c_p, s_p = math.cos(pitch), math.sin(pitch)
    b2w = lambda bx, bz: np.array([c_p * bx + s_p * bz, -s_p * bx + c_p * bz], dtype=np.float64)

    cf, sf = math.cos(q_f), math.sin(q_f)
    cb, sb = math.cos(q_b), math.sin(q_b)
    f_axle = b2w(L + l * cf, l * sf)
    b_axle = b2w(-L - l * cb, -l * sb)
    f_lcom = b2w(L + lcx * cf - lcz * sf, lcx * sf + lcz * cf)
    b_lcom = b2w(-L - lcx * cb + lcz * sb, -lcx * sb - lcz * cb)

    m_l, m_w2 = spec.leg_mass, 2.0 * spec.wheel_mass
    com = (m_l * f_lcom + m_w2 * f_axle + m_l * b_lcom + m_w2 * b_axle) / spec.total_mass
    return {
        "body": np.zeros(2), "front_hip": b2w(L, 0.0), "back_hip": b2w(-L, 0.0),
        "front_axle": f_axle, "back_axle": b_axle, "com": com,
    }


def equilibrium_support_leg_angle(
    pitch: float, upper_leg_q: float, support: str = "front", spec: RobotSpec = URDF_SPEC
) -> float:
    """Solve for support leg angle q_sup placing total CoM directly above the grounded support axle."""
    is_front = support == "front"
    best_q = -math.pi / 2 if is_front else math.pi / 2
    best_err = 1e9
    candidates: list[tuple[float, float]] = []

    def _com_overhang(q: float) -> tuple[float, float, float, float]:
        qf, qb = (q, upper_leg_q) if is_front else (upper_leg_q, q)
        kin = planar_kinematics(pitch, qf, qb, spec)
        axle = kin["front_axle"] if is_front else kin["back_axle"]
        other = kin["back_axle"] if is_front else kin["front_axle"]
        return float(kin["com"][0] - axle[0]), float(axle[1]), float(other[1]), float(kin["com"][1])

    # Coarse scan over valid grounded branch (support wheel below both CoM and non-support wheel)
    for q in np.linspace(spec.min_leg_pos + 0.05, spec.max_leg_pos - 0.05, 73):
        dx, az, oz, cz = _com_overhang(float(q))
        if az < cz - 0.05 and az <= oz + 0.05:
            candidates.append((float(q), dx))
            if abs(dx) < best_err:
                best_err, best_q = abs(dx), float(q)

    # Refine sign change via 18-step bisection (<0.001 rad accuracy)
    for (q0, e0), (q1, e1) in zip(candidates, candidates[1:]):
        if e0 * e1 <= 0.0:
            lo, hi = q0, q1
            for _ in range(18):
                mid = 0.5 * (lo + hi)
                em = _com_overhang(mid)[0]
                if e0 * em <= 0.0:
                    hi, e1 = mid, em
                else:
                    lo, e0 = mid, em
            return 0.5 * (lo + hi)
    return best_q


@dataclass
class ReferencePose:
    """Target command tuple fed to the whole-body base + residual RL controller."""

    pitch: float
    q_f: float
    q_b: float
    vx: float = 0.0
    wz: float = 0.0
    balance_mode: float = 0.0  # 0.0 = 4-wheel grounded, 1.0 = 2-wheel dynamic balance


def preset_pose(mode: SlabMode, spec: RobotSpec = URDF_SPEC) -> ReferencePose:
    """Canonical configuration presets within [-pi, +3pi/4] limits and CAD symmetry."""
    if mode == SlabMode.COMPACT:
        # True CAD symmetric fold: front leg flush below body, back leg flush above body
        return ReferencePose(0.0, spec.min_leg_pos, spec.min_leg_pos)
    if mode == SlabMode.QUAD_LOW:
        return ReferencePose(0.0, -0.30, 0.30)
    if mode == SlabMode.QUAD_INVERTED:
        return ReferencePose(math.pi, math.pi / 2, -math.pi / 2)
    if mode == SlabMode.BALANCE_FRONT:
        qf = equilibrium_support_leg_angle(1.25, 1.98, support="front", spec=spec)
        return ReferencePose(1.25, qf, 1.98, balance_mode=1.0)
    if mode == SlabMode.BALANCE_BACK:
        qb = equilibrium_support_leg_angle(-1.25, -1.98, support="back", spec=spec)
        return ReferencePose(-1.25, -1.98, qb, balance_mode=1.0)
    return ReferencePose(0.0, -math.pi / 2, math.pi / 2)


def fold_to_compact_reference(phase: float, spec: RobotSpec = URDF_SPEC, inverted_start: bool = False) -> ReferencePose:
    """Collision-free C^2 quintic fold trajectory (run u: 1->0 for QUAD_TALL -> COMPACT)."""
    u = float(np.clip(phase, 0.0, 1.0))
    q_min, p_peak = spec.min_leg_pos, 1.18
    if u <= 0.36:
        p_can = p_peak * quintic(min(1.0, u / 0.14))
        q_trail = q_min
        q_sup_eq = equilibrium_support_leg_angle(p_can, q_trail, support="front", spec=spec)
        w = quintic(min(1.0, u / 0.21))
        q_sup = (1.0 - w) * q_min + w * q_sup_eq
        bal = quintic(min(1.0, u / 0.11))
    elif u <= 0.68:
        t = quintic((u - 0.36) / 0.32)
        p_can = p_peak
        q_trail = (1.0 - t) * q_min + t * (math.pi / 2)
        q_sup = equilibrium_support_leg_angle(p_can, q_trail, support="front", spec=spec)
        bal = 1.0
    else:
        t = quintic((u - 0.68) / 0.32)
        p_can = p_peak * (1.0 - t)
        q_trail = math.pi / 2
        q_sup_eq = equilibrium_support_leg_angle(p_can, q_trail, support="front", spec=spec)
        w_end = quintic(max(0.0, (t - 0.65) / 0.35))
        q_sup = (1.0 - w_end) * q_sup_eq + w_end * (-math.pi / 2)
        bal = 1.0 - quintic(max(0.0, (t - 0.76) / 0.24))
    if not inverted_start:
        return ReferencePose(wrap_angle(p_can), q_sup, q_trail, balance_mode=bal)
    return ReferencePose(wrap_angle(math.pi + p_can), q_trail, q_sup, balance_mode=bal)


def unfold_from_compact_reference(phase: float, spec: RobotSpec = URDF_SPEC, inverted_start: bool = False) -> ReferencePose:
    """Slow, low-torque counterweight unfold COMPACT (-pi, -pi) -> QUAD_TALL (-pi/2, +pi/2).

    Sweeps back_leg over the top first so total CoM crosses directly above front_axle before opening,
    eliminating high-torque wheelies and forward lurching. Mirrors C99 `ref_unfold_cw()`.
    """
    u = float(np.clip(phase, 0.0, 1.0))
    q_min = spec.min_leg_pos
    u_lift, u_sweep = 75.0 / 370.0, 210.0 / 370.0
    q_mid, q_land, p_lift, bal_max = -0.60, 0.35, 0.20, 0.55
    if u <= u_lift:
        r = quintic(u / u_lift)
        q_trail = (1.0 - r) * q_min + r * q_mid
        p_can = p_lift * r
        q_eq_lift = equilibrium_support_leg_angle(p_lift, q_mid, support="front", spec=spec)
        q_sup = (1.0 - r) * q_min + r * q_eq_lift
        bal = bal_max * r
    elif u <= u_sweep:
        r = quintic((u - u_lift) / (u_sweep - u_lift))
        q_trail = (1.0 - r) * q_mid + r * q_land
        p_can = p_lift * (1.0 - r)
        q_sup = equilibrium_support_leg_angle(p_can, q_trail, support="front", spec=spec)
        bal = bal_max * (1.0 - quintic(max(0.0, (r - 0.72) / 0.28)))
    else:
        r = quintic((u - u_sweep) / (1.0 - u_sweep))
        q_eq_land = equilibrium_support_leg_angle(0.0, q_land, support="front", spec=spec)
        q_sup = (1.0 - r) * q_eq_land + r * (-math.pi / 2)
        rb = quintic(min(1.0, r / 0.80))
        q_trail = (1.0 - rb) * q_land + rb * (math.pi / 2)
        p_can, bal = 0.0, 0.0
    if not inverted_start:
        return ReferencePose(wrap_angle(p_can), q_sup, q_trail, balance_mode=bal)
    return ReferencePose(wrap_angle(math.pi + p_can), q_trail, q_sup, balance_mode=bal)


def standup_reference(
    phase: float, support: str = "front", spec: RobotSpec = URDF_SPEC, inverted_start: bool = False
) -> ReferencePose:
    """Statically-balanced C^2 quintic 4-wheel -> 2-wheel upright transition (zero self-collision).

    Delays trailing-leg tuck until u > 0.16 and caps at +-1.98 rad (inside [-pi, +3pi/4]).
    """
    u = float(np.clip(phase, 0.0, 1.0))
    s = quintic(u)
    t_tuck = quintic((u - 0.16) / 0.84) if u > 0.16 else 0.0
    w_eq = bal = quintic(min(1.0, u / 0.24))
    sgn = 1.0 if support == "front" else -1.0
    p_can = sgn * s * 1.30
    q_trail = (1.0 - t_tuck) * (sgn * math.pi / 2) + t_tuck * (sgn * 1.98)
    q_sup_eq = equilibrium_support_leg_angle(p_can, q_trail, support=support, spec=spec)
    q_sup = (1.0 - w_eq) * (-sgn * math.pi / 2) + w_eq * q_sup_eq
    qf, qb = (q_sup, q_trail) if support == "front" else (q_trail, q_sup)
    if not inverted_start:
        return ReferencePose(p_can, qf, qb, balance_mode=bal)
    return ReferencePose(wrap_angle(math.pi + p_can), qb, qf, balance_mode=bal)


def somersault_reference(
    phase: float,
    direction: int = 1,
    inverted_start: bool = False,
    step_height_target: float = 0.0,
    spec: RobotSpec = URDF_SPEC,
    q_mid: float = -0.45,
    q_land_override: float | None = None,
) -> ReferencePose:
    """Smooth unclamped-equilibrium C^2 quintic 180-deg somersault reference for phase in [0, 1].

    Keeps support leg near true static equilibrium up to 2.24 rad (< max_leg_pos) to minimize wheel
    torque (~11.8 Nm) and touchdown velocity, mirroring C99 `ref_somersault_ex()`.
    """
    u = float(np.clip(phase, 0.0, 1.0))
    step_tuck = float(np.clip(step_height_target / max(spec.leg_length, 0.1), 0.0, 0.70)) * 0.65
    q_land = (-math.pi / 2 + step_tuck) if q_land_override is None else float(q_land_override)
    bal = quintic(u / 0.14) if u < 0.14 else (1.0 - quintic((u - 0.90) / 0.10) if u > 0.90 else 1.0)

    # Canonical forward right-side-up flip (pitch: 0 -> +pi, pivoting on front wheels)
    if u <= 0.45:
        p_can = 0.5 * math.pi * quintic(u / 0.45)
        t_tuck = quintic((u - 0.15) / 0.30) if u > 0.15 else 0.0
        q_trail = (1.0 - t_tuck) * (math.pi / 2) + t_tuck * 1.98
        q_sup_eq = equilibrium_support_leg_angle(p_can, q_trail, support="front", spec=spec)
        w = quintic(min(1.0, u / 0.15))
        q_sup = (1.0 - w) * (-math.pi / 2) + w * q_sup_eq
    elif u <= 0.80:
        t = quintic((u - 0.45) / 0.35)
        p_can = 0.5 * math.pi + 0.35 * math.pi * t
        q_trail = (1.0 - t) * 1.98 + t * q_mid
        q_sup = min(equilibrium_support_leg_angle(p_can, q_trail, support="front", spec=spec), 2.24)
    else:
        t = quintic((u - 0.80) / 0.20)
        p_can = 0.85 * math.pi + 0.15 * math.pi * t
        q_trail = (1.0 - t) * q_mid + t * q_land
        q_eq = min(equilibrium_support_leg_angle(p_can, q_trail, support="front", spec=spec), 2.24)
        w_end = quintic(max(0.0, (t - 0.35) / 0.65))
        q_sup = (1.0 - w_end) * q_eq + w_end * (math.pi / 2)

    # Exact symmetry map to all 4 flip variants (forward/backward x upright/inverted)
    if not inverted_start and direction >= 0:
        pitch, qf, qb = p_can, q_sup, q_trail
    elif inverted_start and direction >= 0:
        pitch, qf, qb = math.pi + p_can, q_trail, q_sup
    elif not inverted_start and direction < 0:
        pitch, qf, qb = -p_can, -q_trail, -q_sup
    else:
        pitch, qf, qb = math.pi - p_can, -q_sup, -q_trail

    return ReferencePose(
        pitch=wrap_angle(pitch),
        q_f=float(np.clip(qf, spec.min_leg_pos, spec.max_leg_pos)),
        q_b=float(np.clip(qb, spec.min_leg_pos, spec.max_leg_pos)),
        balance_mode=bal,
    )


def vault_hurdle_reference(
    phase: float, q_land_start: float = -0.50, spec: RobotSpec = URDF_SPEC, inverted_start: bool = False
) -> ReferencePose:
    """Balanced 2-wheel hurdle step-over lifting the trailing leg cleanly over an obstacle."""
    u = float(np.clip(phase, 0.0, 1.0))
    bell = max(0.0, math.sin(math.pi * u)) ** 1.3
    p_can = 1.05 * bell
    q_trail = (math.pi / 2 + (1.95 - math.pi / 2) * math.sin(math.pi * (u - 0.14) / 0.72)) if 0.14 < u < 0.86 else (math.pi / 2)
    q_eq = equilibrium_support_leg_angle(p_can, q_trail, support="front", spec=spec)
    if u < 0.18:
        w = quintic(u / 0.18)
        q_lead = (1.0 - w) * q_land_start + w * q_eq
    elif u > 0.82:
        w = quintic((u - 0.82) / 0.18)
        q_lead = (1.0 - w) * q_eq + w * (-math.pi / 2)
    else:
        q_lead = q_eq
    bal = min(1.0, 1.8 * bell)
    if not inverted_start:
        return ReferencePose(wrap_angle(p_can), q_lead, q_trail, balance_mode=bal)
    return ReferencePose(wrap_angle(math.pi + p_can), q_trail, q_lead, balance_mode=bal)
