"""Single source of truth for SlabRobot physical parameters and ODrive actuator limits."""

from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class RobotSpec:
    """Physical geometry, inertias, and ODrive actuator limits for SlabRobot."""

    name: str
    # Geometry (m)
    body_length: float          # distance between front and back leg hip axes
    body_size_x: float          # full slab body length
    body_size_y: float          # full slab body width
    body_size_z: float          # full slab body thickness
    leg_length: float           # hip axis to wheel axle
    wheel_radius: float
    wheel_width: float
    wheel_track: float          # left-to-right wheel center distance (Y)
    # Masses (kg) and diagonal inertias (kg*m^2)
    body_mass: float
    leg_mass: float             # per leg H-frame (excluding 2 wheels)
    wheel_mass: float           # per hub wheel
    body_inertia: tuple[float, float, float]
    leg_inertia: tuple[float, float, float]
    wheel_inertia: tuple[float, float, float]
    leg_com_offset: tuple[float, float, float]  # (along leg, lateral, normal)
    # Mechanical leg joint stops (rad) and ODrive actuator limits
    min_leg_pos: float
    max_leg_pos: float
    leg_gear_ratio: float
    leg_max_torque: float       # Nm at leg output shaft (26:1 BDUAV6384)
    leg_max_vel: float          # rad/s at leg output shaft
    leg_armature: float         # reflected rotor inertia (kg*m^2)
    leg_damping: float
    leg_frictionloss: float
    wheel_max_torque: float     # Nm per hub wheel (hoverboard motor)
    wheel_max_vel: float        # rad/s
    wheel_armature: float
    wheel_damping: float
    wheel_frictionloss: float
    # Control (100 Hz, matches ESP32 + MPU6050) and physics (200 Hz, 2 substeps)
    control_dt: float = 0.01
    physics_dt: float = 0.005

    @property
    def total_mass(self) -> float:
        return self.body_mass + 2.0 * self.leg_mass + 4.0 * self.wheel_mass

    @property
    def half_body_length(self) -> float:
        return 0.5 * self.body_length

    @property
    def half_wheel_track(self) -> float:
        return 0.5 * self.wheel_track

    @property
    def max_wheel_linear_speed(self) -> float:
        return self.wheel_max_vel * self.wheel_radius


# Matches urdf/robot.urdf CAD assembly with realistic ODrive v3.6 actuator limits
URDF_SPEC = RobotSpec(
    name="urdf_concept",
    body_length=0.40, body_size_x=0.48, body_size_y=0.30, body_size_z=0.08,
    leg_length=0.346667, wheel_radius=0.0825, wheel_width=0.05, wheel_track=0.40,
    body_mass=7.2202, leg_mass=1.4620, wheel_mass=1.8175,
    body_inertia=(0.05787, 0.13318, 0.18361),
    leg_inertia=(0.02535, 0.03619, 0.06037),
    wheel_inertia=(0.00347, 0.00619, 0.00347),
    leg_com_offset=(0.1500, 0.0, 0.0195),
    min_leg_pos=-math.pi, max_leg_pos=math.pi * 0.75,
    leg_gear_ratio=26.0, leg_max_torque=110.0, leg_max_vel=10.0,
    leg_armature=0.04, leg_damping=0.5, leg_frictionloss=0.3,
    wheel_max_torque=18.0, wheel_max_vel=40.0,
    wheel_armature=0.003, wheel_damping=0.08, wheel_frictionloss=0.05,
)

# Matches firmware/esp32_app/main/main.c SLAB_CONFIG hardware dimensions
REAL_HW_SPEC = RobotSpec(
    name="real_hardware",
    body_length=0.380, body_size_x=0.46, body_size_y=0.32, body_size_z=0.08,
    leg_length=0.294, wheel_radius=0.0825, wheel_width=0.05, wheel_track=0.425,
    body_mass=7.8, leg_mass=1.55, wheel_mass=1.90,
    body_inertia=(0.062, 0.135, 0.190),
    leg_inertia=(0.024, 0.032, 0.055),
    wheel_inertia=(0.0036, 0.0065, 0.0036),
    leg_com_offset=(0.135, 0.0, 0.015),
    min_leg_pos=-math.pi, max_leg_pos=math.pi * 0.75,
    leg_gear_ratio=26.0, leg_max_torque=100.0, leg_max_vel=10.0,
    leg_armature=0.045, leg_damping=0.6, leg_frictionloss=0.4,
    wheel_max_torque=18.0, wheel_max_vel=50.0,
    wheel_armature=0.003, wheel_damping=0.1, wheel_frictionloss=0.08,
)
