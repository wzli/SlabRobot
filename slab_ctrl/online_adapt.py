"""Slow bounded online self-tuning observer for real-hardware sim-to-real adaptation.

Complements the fast (<0.2 s) RMA/DreamWaQ history encoder by slowly identifying and canceling
persistent hardware calibration mismatches (mirrored identically in libslab/src/slab_ai_ctrl.c):
  1. Static IMU pitch mounting offset / off-center CoM payload bias (pitch_trim)
  2. Persistent wheel torque scaling / battery voltage sag (wheel_gain)
  3. Stationary 4-wheel leg gravity-droop bias (leg_trim_f, leg_trim_b)
"""

from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass
class OnlineTrimState:
    pitch_trim: float = 0.0   # rad, subtracts static IMU/CoM equilibrium bias
    wheel_gain: float = 1.0   # wheel torque multiplier [0.75, 1.40]
    leg_trim_f: float = 0.0   # rad, stationary front-leg droop trim
    leg_trim_b: float = 0.0   # rad, stationary back-leg droop trim
    vel_lpf: float = 0.0
    effort_lpf: float = 0.0


class OnlineTrimAdapter:
    """Bounded 100 Hz recursive self-tuner (persistable to ESP32 NVS flash)."""

    def __init__(
        self, dt: float = 0.01, pitch_lr: float = 0.045, gain_lr: float = 0.05,
        leg_lr: float = 0.08, max_pitch_trim: float = math.radians(10.0),
    ):
        self.dt, self.pitch_lr, self.gain_lr, self.leg_lr = dt, pitch_lr, gain_lr, leg_lr
        self.max_pitch_trim = max_pitch_trim
        self.state = OnlineTrimState()

    def reset(self) -> None:
        self.state = OnlineTrimState()

    def update(
        self, balance_active: bool, cmd_vx: float, est_vx: float, wheel_effort: float,
        pitch_err: float, q_f_err: float, q_b_err: float, gyro_y: float, cmd_pitch_dot: float = 0.0,
    ) -> OnlineTrimState:
        """Update static calibration trims during quasi-static equilibrium (frozen during agile flips)."""
        s = self.state
        s.vel_lpf += 0.05 * ((est_vx - cmd_vx) - s.vel_lpf)
        s.effort_lpf += 0.05 * (wheel_effort - s.effort_lpf)
        quasi_static = abs(cmd_pitch_dot) < 0.10 and abs(cmd_vx) < 0.30

        if quasi_static and balance_active and abs(gyro_y) < 0.45 and abs(pitch_err) < 0.22 and abs(est_vx - cmd_vx) < 1.8:
            # Velocity-drift residual with Lyapunov deadzone (+/-0.05 m/s) prevents parameter wander
            res = max(-0.45, min(0.45, s.vel_lpf))
            if abs(res) > 0.05:
                eff_res = res - (0.05 if res > 0.0 else -0.05)
                s.pitch_trim = max(-self.max_pitch_trim, min(self.max_pitch_trim, s.pitch_trim - self.pitch_lr * eff_res * self.dt))
            if abs(pitch_err) > 0.04 and abs(wheel_effort) > 0.15:
                grad = min(1.0, abs(pitch_err) * 2.5) - 0.35
                s.wheel_gain = max(0.75, min(1.40, s.wheel_gain + self.gain_lr * grad * self.dt))

        if quasi_static and not balance_active and abs(gyro_y) < 0.5 and abs(est_vx) < 0.15:
            s.leg_trim_f = max(-0.18, min(0.18, s.leg_trim_f + self.leg_lr * q_f_err * self.dt))
            s.leg_trim_b = max(-0.18, min(0.18, s.leg_trim_b + self.leg_lr * q_b_err * self.dt))
        return s
