"""Whole-Body CoM/LQR Base Controller for Residual Adaptive RL & ESP32 C99 parity."""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from slab_ctrl.kinematics import ReferencePose, planar_kinematics, wrap_angle
from slab_sim.robot_params import RobotSpec, URDF_SPEC


@dataclass
class WbcGains:
    kp_pitch: float = 42.0   # Nm / rad
    kd_pitch: float = 7.5    # Nm / (rad/s)
    k_com_dx: float = 22.0   # Nm / m (CoM overhang feedforward)
    kv_lean: float = 0.22    # rad / (m/s) (outer velocity-to-lean loop)
    kv_quad: float = 14.0    # Nm / (m/s) (4-wheel drive speed regulator)
    kp_leg: float = 175.0    # Nm / rad (ODrive geared leg PD)
    kd_leg: float = 17.0     # Nm / (rad/s)
    kp_yaw: float = 6.0      # Nm / (rad/s)


class WholeBodyBaseController:
    """Analytical whole-body balance & configuration base controller (mirrored in C99)."""

    def __init__(self, spec: RobotSpec = URDF_SPEC, gains: WbcGains | None = None):
        self.spec = spec
        self.g = gains or WbcGains()

    def compute_base_torques(
        self,
        g_b: np.ndarray,
        gyro: np.ndarray,
        qf: float,
        qb: float,
        qdf: float,
        qdb: float,
        wf: float,
        wb: float,
        cmd: ReferencePose,
        pitch_dot_ref: float = 0.0,
        pivot_hint: int = 0,
        residual_leg_dq: tuple[float, float] = (0.0, 0.0),
        residual_wheel_tau: tuple[float, float] = (0.0, 0.0),
        wheel_gain: float = 1.0,
    ) -> tuple[np.ndarray, tuple[float, float]]:
        """Compute 6D motor torques [fl_leg, bl_leg, w_fl, w_fr, w_bl, w_br] and target leg angles.

        Uses only body-frame projected gravity g_b, gyro, and encoders (100% identical to ESP32 C99).
        """
        spec, g = self.spec, self.g
        pitch = math.atan2(float(g_b[0]), -float(g_b[2]))
        pitch_dot = float(gyro[1])

        kin = planar_kinematics(pitch, qf, qb, spec)
        fz, bz = float(kin["front_axle"][1]), float(kin["back_axle"][1])
        front_low, back_low = fz < bz - 0.04, bz < fz - 0.04

        if pivot_hint == 1 or (pivot_hint == 0 and front_low):
            use_front, v_est = True, wf * spec.wheel_radius
        elif pivot_hint == -1 or (pivot_hint == 0 and back_low):
            use_front, v_est = False, wb * spec.wheel_radius
        else:
            use_front, v_est = True, 0.5 * (wf + wb) * spec.wheel_radius

        # Leg PD with balance-gated residual RL offset (zero in pure 4W mode to prevent wiggle);
        # at folded -pi stop, zero residual + apply -0.25 rad end-stop preload
        b = float(np.clip(cmd.balance_mode, 0.0, 1.0))
        flat_low = b < 0.05 and abs(cmd.q_f) < 0.8 and abs(cmd.q_b) < 0.8
        res_gate = 0.0 if flat_low else 1.0
        kd_eff = min(g.kd_leg, 10.0) if flat_low else g.kd_leg
        f_stop = cmd.q_f <= spec.min_leg_pos + 0.02
        b_stop = cmd.q_b <= spec.min_leg_pos + 0.02
        qf_des = float(np.clip(cmd.q_f + (0.0 if f_stop else res_gate * residual_leg_dq[0]), spec.min_leg_pos, spec.max_leg_pos))
        qb_des = float(np.clip(cmd.q_b + (0.0 if b_stop else res_gate * residual_leg_dq[1]), spec.min_leg_pos, spec.max_leg_pos))
        qf_pd, qb_pd = qf_des - (0.25 if f_stop else 0.0), qb_des - (0.25 if b_stop else 0.0)
        tau_fl = float(np.clip(g.kp_leg * (qf_pd - qf) - kd_eff * qdf, -spec.leg_max_torque, spec.leg_max_torque))
        tau_bl = float(np.clip(g.kp_leg * (qb_pd - qb) - kd_eff * qdb, -spec.leg_max_torque, spec.leg_max_torque))

        # 4-wheel speed regulator + active anti-endo pitch stabilization (only when purely 4-wheel grounded)
        quad_lim = 2.8 if abs(cmd.vx) < 0.25 else 14.0
        tau_quad = float(np.clip(g.kv_quad * (cmd.vx - v_est), -quad_lim, quad_lim))
        quad_perr = wrap_angle(pitch - cmd.pitch)
        if b < 0.15 and abs(quad_perr) > 0.12 and abs(cmd.vx) < 0.25:
            tau_quad = float(np.clip(tau_quad + 22.0 * quad_perr + 4.5 * pitch_dot, -spec.wheel_max_torque, spec.wheel_max_torque))

        # 2-wheel LQR inverted-pendulum balance torque
        lean_off = float(np.clip(g.kv_lean * (cmd.vx - v_est), -0.22, 0.22))
        com_dx = float(kin["com"][0]) - float(kin["front_axle" if use_front else "back_axle"][0])
        tau_bal = float(np.clip(
            g.kp_pitch * wrap_angle(pitch - (cmd.pitch + lean_off)) + g.kd_pitch * (pitch_dot - pitch_dot_ref) + g.k_com_dx * com_dx,
            -spec.wheel_max_torque, spec.wheel_max_torque,
        ))

        if b > 0.15:
            if pivot_hint == 1 or (pivot_hint == 0 and front_low):
                tau_wf, tau_wb = b * tau_bal + (1.0 - b) * tau_quad, (1.0 - b) * tau_quad - b * 0.4 * wb
            elif pivot_hint == -1 or (pivot_hint == 0 and back_low):
                tau_wf, tau_wb = (1.0 - b) * tau_quad - b * 0.4 * wf, b * tau_bal + (1.0 - b) * tau_quad
            else:
                tau_wf = tau_wb = b * tau_bal + (1.0 - b) * tau_quad
        else:
            tau_wf = tau_wb = tau_quad

        # Learned residual wheel torque + slow online gain trim + sign-invariant yaw rate control
        tau_wf = (tau_wf + residual_wheel_tau[0]) * wheel_gain
        tau_wb = (tau_wb + residual_wheel_tau[1]) * wheel_gain
        yaw_sign = -1.0 if float(g_b[2]) > 0.0 else 1.0
        tau_yaw = float(np.clip(g.kp_yaw * (cmd.wz - yaw_sign * float(gyro[2])), -8.0, 8.0))
        wlim = spec.wheel_max_torque
        ctrl = np.array([
            tau_fl, tau_bl,
            np.clip(tau_wf - tau_yaw, -wlim, wlim), np.clip(tau_wf + tau_yaw, -wlim, wlim),
            np.clip(tau_wb - tau_yaw, -wlim, wlim), np.clip(tau_wb + tau_yaw, -wlim, wlim),
        ], dtype=np.float64)
        return ctrl, (qf_des, qb_des)
