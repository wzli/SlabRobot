"""Parametric MuJoCo MJCF model builder, terrain generator, sensor helpers, and domain randomizer."""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path
from typing import Literal

import mujoco
import numpy as np

from slab_sim.robot_params import RobotSpec, URDF_SPEC

ASSETS_DIR = Path(__file__).resolve().parent / "assets"
TerrainType = Literal["flat", "step", "obstacle", "stairs", "slope", "rough", "demo_course"]
WHEEL_NAMES = ("front_left_wheel", "front_right_wheel", "back_left_wheel", "back_right_wheel")


@dataclass
class TerrainConfig:
    """Configurable terrain geometry placed along +X in front of the robot."""

    kind: TerrainType = "flat"
    start_x: float = 0.85           # distance ahead of origin where feature begins (m)
    step_height: float = 0.20       # height of step or obstacle (m)
    step_length: float = 6.00       # length of upper plateau for step (m)
    obstacle_width: float = 0.18    # X-thickness of box obstacle (m)
    num_steps: int = 3
    stair_tread: float = 0.80
    slope_deg: float = 10.0
    friction: float = 1.0
    demo_obstacle_x: float = 6.20
    demo_step_x: float = 9.20
    demo_obstacle2_x: float = 0.0
    demo_obstacle2_height: float = 0.22
    demo_step2_x: float = 0.0
    demo_step2_height: float = 0.22


@dataclass
class DomainRandParams:
    """Realized physics parameters for a domain-randomized episode (also Critic/RMA extrinsics)."""

    mass_scale: float = 1.0
    com_offset_x: float = 0.0
    com_offset_z: float = 0.0
    friction: float = 1.0
    leg_torque_scale: float = 1.0
    wheel_torque_scale: float = 1.0
    leg_damping_scale: float = 1.0
    wheel_damping_scale: float = 1.0
    imu_pitch_bias: float = 0.0     # static IMU pitch mounting error (rad)
    imu_roll_bias: float = 0.0
    action_delay_steps: int = 1     # control latency in 10ms steps

    def to_privileged_vector(self) -> np.ndarray:
        """Normalized 9D privileged extrinsics vector for Critic & RMA encoder supervision."""
        return np.array([
            (self.mass_scale - 1.0) / 0.35, self.com_offset_x / 0.05, self.com_offset_z / 0.04,
            (self.friction - 1.0) / 0.6, (self.leg_torque_scale - 1.0) / 0.35,
            (self.wheel_torque_scale - 1.0) / 0.35, (self.leg_damping_scale - 1.0) / 0.6,
            self.imu_pitch_bias / 0.07, (self.action_delay_steps - 1.0) / 1.0,
        ], dtype=np.float32)


@dataclass(frozen=True)
class SimHandles:
    """Pre-resolved MuJoCo indices for SlabRobot joints, sites, wheel geoms, and sensors."""

    body_id: int
    j_fl: int
    j_bl: int
    v_fl: int
    v_bl: int
    v_wheels: tuple[int, int, int, int]
    site_front_axle: int
    site_back_axle: int
    fw_ids: frozenset[int]
    bw_ids: frozenset[int]
    s_quat: slice
    s_gyro: slice
    s_linvel: slice

    @classmethod
    def from_model(cls, model: mujoco.MjModel) -> SimHandles:
        def _s(name: str) -> slice:
            sid = model.sensor(name).id
            adr = int(model.sensor_adr[sid])
            return slice(adr, adr + int(model.sensor_dim[sid]))

        gid = lambda n: mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, n)
        return cls(
            body_id=mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "body"),
            j_fl=int(model.joint("front_leg").qposadr[0]),
            j_bl=int(model.joint("back_leg").qposadr[0]),
            v_fl=int(model.joint("front_leg").dofadr[0]),
            v_bl=int(model.joint("back_leg").dofadr[0]),
            v_wheels=tuple(int(model.joint(n).dofadr[0]) for n in WHEEL_NAMES),  # type: ignore[arg-type]
            site_front_axle=model.site("front_axle").id,
            site_back_axle=model.site("back_axle").id,
            fw_ids=frozenset((gid("front_left_wheel_col"), gid("front_right_wheel_col"))),
            bw_ids=frozenset((gid("back_left_wheel_col"), gid("back_right_wheel_col"))),
            s_quat=_s("imu_quat"), s_gyro=_s("imu_gyro"), s_linvel=_s("body_linvel"),
        )


def _box(name: str, pos: tuple[float, float, float], size: tuple[float, float, float],
         rgba: str, fr: str | None = None, euler: str = "") -> str:
    extra = f' friction="{fr}" contype="1" conaffinity="1"' if fr else ' contype="0" conaffinity="0"'
    eu = f' euler="{euler}"' if euler else ""
    return (f'    <geom name="{name}" type="box" pos="{pos[0]:.4f} {pos[1]:.4f} {pos[2]:.4f}"'
            f'{eu} size="{size[0]:.4f} {size[1]:.4f} {size[2]:.4f}" rgba="{rgba}"{extra}/>')


def _terrain_xml(t: TerrainConfig) -> str:
    fr = f"{t.friction:.3f} 0.015 0.002"
    h, w, lines = t.step_height, t.obstacle_width, []
    if t.kind == "step":
        lines.append(_box("terrain_step", (t.start_x + 0.5 * t.step_length, 0, 0.5 * h), (0.5 * t.step_length, 2.0, 0.5 * h), "0.45 0.52 0.60 1", fr))
        lines.append(_box("terrain_step_edge", (t.start_x + 0.015, 0, h - 0.008), (0.015, 2.0, 0.008), "0.95 0.62 0.15 1"))
    elif t.kind == "obstacle":
        lines.append(_box("terrain_obstacle", (t.start_x + 0.5 * w, 0, 0.5 * h), (0.5 * w, 1.8, 0.5 * h), "0.82 0.36 0.24 1", fr))
    elif t.kind == "stairs":
        for i in range(t.num_steps):
            sh, sx = h * (i + 1), t.start_x + i * t.stair_tread
            sl = t.stair_tread if i < t.num_steps - 1 else 2.5
            c = 0.42 + 0.08 * i
            lines.append(_box(f"stair_{i}", (sx + 0.5 * sl, 0, 0.5 * sh), (0.5 * sl, 2.0, 0.5 * sh), f"{c:.2f} {c+0.06:.2f} {c+0.12:.2f} 1", fr))
    elif t.kind == "slope":
        rad, rlen = math.radians(t.slope_deg), 2.4
        cx, cz = t.start_x + 0.5 * rlen * math.cos(rad), 0.5 * rlen * math.sin(rad) - 0.05 * math.cos(rad)
        lines.append(_box("terrain_slope", (cx, 0, cz), (0.5 * rlen, 2.0, 0.05), "0.50 0.56 0.48 1", fr, euler=f"0 {-rad:.5f} 0"))
    elif t.kind == "rough":
        rng = np.random.default_rng(42)
        for i in range(12):
            bh, bw = float(rng.uniform(0.03, 0.11)), float(rng.uniform(0.10, 0.22))
            lines.append(_box(f"bump_{i}", (t.start_x + i * 0.42, 0, 0.5 * bh), (0.5 * bw, 1.8, 0.5 * bh), "0.55 0.50 0.44 1", fr))
    elif t.kind == "demo_course":
        lines.append(_box("demo_obstacle", (t.demo_obstacle_x + 0.5 * w, 0, 0.5 * h), (0.5 * w, 10.0, 0.5 * h), "0.86 0.36 0.20 1", fr))
        if t.demo_obstacle2_x > 0.0:
            h2 = t.demo_obstacle2_height
            lines.append(_box("demo_obstacle_tall", (t.demo_obstacle2_x + 0.5 * w, 0, 0.5 * h2), (0.5 * w, 10.0, 0.5 * h2), "0.72 0.18 0.22 1", fr))
        step_len = (t.demo_step2_x - t.demo_step_x) if t.demo_step2_x > t.demo_step_x else 12.0
        lines.append(_box("demo_step", (t.demo_step_x + 0.5 * step_len, 0, 0.5 * h), (0.5 * step_len, 10.0, 0.5 * h), "0.44 0.52 0.62 1", fr))
        lines.append(_box("demo_step_edge", (t.demo_step_x + 0.015, 0, h - 0.008), (0.015, 10.0, 0.008), "0.96 0.65 0.12 1"))
        if t.demo_step2_x > t.demo_step_x:
            h_tot = h + t.demo_step2_height
            lines.append(_box("demo_step_tall", (t.demo_step2_x + 6.0, 0, 0.5 * h_tot), (6.0, 10.0, 0.5 * h_tot), "0.34 0.42 0.54 1", fr))
            lines.append(_box("demo_step_tall_edge", (t.demo_step2_x + 0.015, 0, h_tot - 0.008), (0.015, 10.0, 0.008), "0.95 0.32 0.20 1"))
    return "\n".join(lines)


def build_scene_xml(
    spec: RobotSpec = URDF_SPEC,
    terrain: TerrainConfig | None = None,
    init_pos: tuple[float, float, float] = (0.0, 0.0, 0.46),
    use_torque_actuators: bool = True,
) -> str:
    """Build a self-contained MuJoCo MJCF XML for SlabRobot with real self-collision enabled.

    REP-103 (+X fwd, +Y left, +Z up). Both legs hinge around -Y:
      front_leg: q=0 (+X), q=-pi/2 (-Z down), q=-pi (folded flush below body)
      back_leg:  q=0 (-X), q=+pi/2 (-Z down), q=-pi (folded flush above body)
    Collision bitmasks physically block front/back legs & wheels from ever passing through each other:
      bit 0 (1): environment | bit 1 (2): front assembly | bit 2 (4): back assembly | bit 3 (8): body
    """
    terrain = terrain or TerrainConfig()
    L, l, r, w_half, y_w = spec.half_body_length, spec.leg_length, spec.wheel_radius, 0.5 * spec.wheel_width, spec.half_wheel_track
    bx, by, bz = 0.5 * spec.body_size_x, 0.5 * spec.body_size_y, 0.5 * spec.body_size_z
    leg_bar_y, leg_bar_r = y_w - w_half - 0.013, 0.0115
    mu = terrain.friction
    fr_ground, fr_wheel, fr_body = f"{mu:.3f} 0.015 0.002", f"{mu:.3f} 0.012 0.002", "0.55 0.01 0.001"
    lx_c, ly_c, lz_c = spec.leg_com_offset

    def wheel_xml(name: str, x_off: float, y_off: float, ctype: int, caff: int) -> str:
        wi = spec.wheel_inertia
        return f"""
        <body name="{name}_body" pos="{x_off:.5f} {y_off:.5f} 0">
          <inertial pos="0 0 0" mass="{spec.wheel_mass:.4f}" diaginertia="{wi[0]:.5f} {wi[1]:.5f} {wi[2]:.5f}"/>
          <joint name="{name}" type="hinge" axis="0 1 0" armature="{spec.wheel_armature:.4f}" damping="{spec.wheel_damping:.4f}" frictionloss="{spec.wheel_frictionloss:.4f}"/>
          <geom name="{name}_col" type="cylinder" size="{r:.5f} {w_half:.5f}" euler="1.5707963 0 0" friction="{fr_wheel}" solref="0.008 1.0" solimp="0.92 0.98 0.001" rgba="0.16 0.17 0.19 1" contype="{ctype}" conaffinity="{caff}"/>
          <geom name="{name}_rim" type="cylinder" size="{r*0.66:.5f} {w_half+0.001:.5f}" euler="1.5707963 0 0" rgba="0.82 0.84 0.88 1" contype="0" conaffinity="0"/>
          <geom name="{name}_spoke1" type="box" size="{r*0.58:.5f} {w_half+0.002:.5f} 0.007" rgba="0.22 0.25 0.30 1" contype="0" conaffinity="0"/>
          <geom name="{name}_spoke2" type="box" size="0.007 {w_half+0.002:.5f} {r*0.58:.5f}" rgba="0.95 0.45 0.12 1" contype="0" conaffinity="0"/>
        </body>"""

    def leg_xml(is_front: bool) -> str:
        s = 1.0 if is_front else -1.0
        pfx, jname, sname = ("fleg", "front_leg", "front") if is_front else ("bleg", "back_leg", "back")
        ctype, caff, caff_x = (2, 5, 13) if is_front else (4, 3, 11)
        hip_c, arm_c, crs_c, site_c = ("0.28 0.45 0.62 1", "0.48 0.52 0.56 1", "0.20 0.34 0.58 1", "0.9 0.5 0.1 0.5") if is_front else ("0.32 0.38 0.44 1", "0.42 0.46 0.50 1", "0.22 0.28 0.38 1", "0.1 0.7 0.9 0.5")
        li = spec.leg_inertia
        return f"""
      <body name="{jname}_body" pos="{s*L:.5f} 0 0">
        <inertial pos="{s*lx_c:.4f} {ly_c:.4f} {s*lz_c:.4f}" mass="{spec.leg_mass:.4f}" diaginertia="{li[0]:.5f} {li[1]:.5f} {li[2]:.5f}"/>
        <joint name="{jname}" type="hinge" axis="0 -1 0" limited="true" range="{spec.min_leg_pos:.5f} {spec.max_leg_pos:.5f}" armature="{spec.leg_armature:.4f}" damping="{spec.leg_damping:.4f}" frictionloss="{spec.leg_frictionloss:.4f}"/>
        <geom name="{pfx}_hip_l" type="cylinder" pos="0 {leg_bar_y:.4f} 0" size="0.042 0.022" euler="1.5707963 0 0" rgba="{hip_c}" contype="0" conaffinity="0"/>
        <geom name="{pfx}_hip_r" type="cylinder" pos="0 {-leg_bar_y:.4f} 0" size="0.042 0.022" euler="1.5707963 0 0" rgba="{hip_c}" contype="0" conaffinity="0"/>
        <geom name="{pfx}_arm_l" type="capsule" fromto="0 {leg_bar_y:.4f} {s*0.022:.3f} {s*l:.5f} {leg_bar_y:.4f} {s*0.022:.3f}" size="{leg_bar_r:.4f}" friction="{fr_body}" rgba="{arm_c}" contype="{ctype}" conaffinity="{caff}"/>
        <geom name="{pfx}_arm_r" type="capsule" fromto="0 {-leg_bar_y:.4f} {s*0.022:.3f} {s*l:.5f} {-leg_bar_y:.4f} {s*0.022:.3f}" size="{leg_bar_r:.4f}" friction="{fr_body}" rgba="{arm_c}" contype="{ctype}" conaffinity="{caff}"/>
        <geom name="{pfx}_cross" type="box" pos="{s*l*0.89:.4f} 0 {s*0.047:.3f}" size="0.015 {leg_bar_y:.4f} 0.005" friction="{fr_body}" rgba="{crs_c}" contype="{ctype}" conaffinity="{caff_x}"/>
        <site name="{sname}_axle" pos="{s*l:.5f} 0 0" size="0.01" rgba="{site_c}"/>
        {wheel_xml(f"{sname}_left_wheel", s * l, y_w, ctype, caff)}
        {wheel_xml(f"{sname}_right_wheel", s * l, -y_w, ctype, caff)}
      </body>"""

    act_specs = [("act_front_leg", "front_leg", spec.leg_max_torque, True), ("act_back_leg", "back_leg", spec.leg_max_torque, True)]
    act_specs += [(f"act_{k}_wheel", j, spec.wheel_max_torque, False) for k, j in zip(("fl", "fr", "bl", "br"), WHEEL_NAMES)]
    if use_torque_actuators:
        act_xml = "\n".join(f'    <motor name="{n}" joint="{j}" gear="1" ctrllimited="true" ctrlrange="{-lim:.2f} {lim:.2f}"/>' for n, j, lim, _ in act_specs)
    else:
        act_xml = "\n".join(
            f'    <position name="{n}" joint="{j}" kp="180" kv="18" forcerange="{-lim:.2f} {lim:.2f}"/>' if is_leg
            else f'    <velocity name="{n}" joint="{j}" kv="2.5" forcerange="{-lim:.2f} {lim:.2f}"/>'
            for n, j, lim, is_leg in act_specs
        )
    bi = spec.body_inertia
    return f"""<mujoco model="slab_robot_{spec.name}">
  <compiler angle="radian" autolimits="true"/>
  <option timestep="{spec.physics_dt:.5f}" gravity="0 0 -9.81" integrator="implicitfast" solver="Newton" iterations="30" cone="elliptic"/>
  <visual>
    <global offwidth="1280" offheight="720"/>
    <headlight diffuse="0.7 0.7 0.7" ambient="0.35 0.35 0.35" specular="0.2 0.2 0.2"/>
    <rgba haze="0.15 0.22 0.30 1"/>
  </visual>
  <asset>
    <texture type="skybox" builtin="gradient" rgb1="0.32 0.46 0.65" rgb2="0.08 0.12 0.18" width="512" height="3072"/>
    <texture type="2d" name="groundplane" builtin="checker" mark="edge" rgb1="0.86 0.89 0.92" rgb2="0.74 0.79 0.84" markrgb="0.45 0.50 0.56" width="300" height="300"/>
    <material name="groundplane" texture="groundplane" texuniform="true" texrepeat="5 5" reflectance="0.12"/>
  </asset>
  <worldbody>
    <light pos="0 -3 4" dir="0 0.5 -1" directional="true" castshadow="true"/>
    <light pos="3 3 5" dir="-0.4 -0.4 -1" directional="false" diffuse="0.4 0.4 0.4"/>
    <geom name="floor" type="plane" size="40 40 0.1" material="groundplane" friction="{fr_ground}" contype="1" conaffinity="15"/>
{_terrain_xml(terrain)}
    <body name="body" pos="{init_pos[0]:.4f} {init_pos[1]:.4f} {init_pos[2]:.4f}">
      <inertial pos="0 0 0" mass="{spec.body_mass:.4f}" diaginertia="{bi[0]:.5f} {bi[1]:.5f} {bi[2]:.5f}"/>
      <freejoint name="root"/>
      <site name="imu" pos="0 0 0" size="0.015" rgba="1 0.2 0.2 0.8"/>
      <geom name="body_col" type="box" size="{bx:.4f} {by:.4f} {bz:.4f}" friction="{fr_body}" rgba="0.38 0.68 0.86 1" contype="8" conaffinity="1"/>
      <geom name="body_front_bar" type="box" pos="{bx-0.018:.4f} 0 0" size="0.019 {by*0.92:.4f} {bz+0.002:.4f}" rgba="0.96 0.48 0.12 1" contype="0" conaffinity="0"/>
      <geom name="body_top_stripe" type="box" pos="0 0 {bz+0.001:.4f}" size="{bx*0.72:.4f} 0.03 0.002" rgba="0.14 0.22 0.32 1" contype="0" conaffinity="0"/>
      <geom name="body_rail_l" type="box" pos="0 {by-0.015:.4f} 0" size="{bx+0.002:.4f} 0.016 {bz+0.003:.4f}" rgba="0.72 0.76 0.80 1" contype="0" conaffinity="0"/>
      <geom name="body_rail_r" type="box" pos="0 {-by+0.015:.4f} 0" size="{bx+0.002:.4f} 0.016 {bz+0.003:.4f}" rgba="0.72 0.76 0.80 1" contype="0" conaffinity="0"/>
{leg_xml(True)}
{leg_xml(False)}
    </body>
  </worldbody>
  <actuator>
{act_xml}
  </actuator>
  <sensor>
    <framequat name="imu_quat" objtype="site" objname="imu"/>
    <gyro name="imu_gyro" site="imu"/>
    <framelinvel name="body_linvel" objtype="site" objname="imu"/>
  </sensor>
</mujoco>
"""


def load_model(
    spec: RobotSpec = URDF_SPEC,
    terrain: TerrainConfig | None = None,
    init_pos: tuple[float, float, float] = (0.0, 0.0, 0.46),
    use_torque_actuators: bool = True,
) -> tuple[mujoco.MjModel, mujoco.MjData]:
    """Compile and return (MjModel, MjData) for SlabRobot."""
    model = mujoco.MjModel.from_xml_string(build_scene_xml(spec, terrain, init_pos, use_torque_actuators))
    return model, mujoco.MjData(model)


def save_default_mjcf(path: Path | None = None) -> Path:
    out = path or (ASSETS_DIR / "slab.xml")
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(build_scene_xml())
    return out


class DomainRandomizer:
    """In-place MuJoCo model domain randomizer for sim-to-real robustness."""

    def __init__(self, base_model: mujoco.MjModel):
        self.base_body_mass = base_model.body_mass.copy()
        self.base_body_inertia = base_model.body_inertia.copy()
        self.base_body_ipos = base_model.body_ipos.copy()
        self.base_geom_friction = base_model.geom_friction.copy()
        self.base_dof_damping = base_model.dof_damping.copy()
        self.base_dof_frictionloss = base_model.dof_frictionloss.copy()
        self.base_actuator_ctrlrange = base_model.actuator_ctrlrange.copy()
        self.body_id = mujoco.mj_name2id(base_model, mujoco.mjtObj.mjOBJ_BODY, "body")
        self.leg_dof_ids = [base_model.joint("front_leg").dofadr[0], base_model.joint("back_leg").dofadr[0]]
        self.wheel_dof_ids = [base_model.joint(n).dofadr[0] for n in WHEEL_NAMES]

    def reset_nominal(self, model: mujoco.MjModel) -> DomainRandParams:
        model.body_mass[:] = self.base_body_mass
        model.body_inertia[:] = self.base_body_inertia
        model.body_ipos[:] = self.base_body_ipos
        model.geom_friction[:] = self.base_geom_friction
        model.dof_damping[:] = self.base_dof_damping
        model.dof_frictionloss[:] = self.base_dof_frictionloss
        model.actuator_ctrlrange[:] = self.base_actuator_ctrlrange
        mujoco.mj_setConst(model, mujoco.MjData(model))
        return DomainRandParams()

    def randomize(self, model: mujoco.MjModel, rng: np.random.Generator, strength: float = 1.0) -> DomainRandParams:
        s = float(np.clip(strength, 0.0, 1.5))
        params = DomainRandParams(
            mass_scale=float(rng.uniform(1.0 - 0.30 * s, 1.0 + 0.35 * s)),
            com_offset_x=float(rng.uniform(-0.04 * s, 0.04 * s)),
            com_offset_z=float(rng.uniform(-0.03 * s, 0.03 * s)),
            friction=float(rng.uniform(max(0.35, 1.0 - 0.60 * s), 1.0 + 0.50 * s)),
            leg_torque_scale=float(rng.uniform(max(0.60, 1.0 - 0.30 * s), 1.0 + 0.25 * s)),
            wheel_torque_scale=float(rng.uniform(max(0.60, 1.0 - 0.30 * s), 1.0 + 0.25 * s)),
            leg_damping_scale=float(rng.uniform(max(0.4, 1.0 - 0.5 * s), 1.0 + 0.8 * s)),
            wheel_damping_scale=float(rng.uniform(max(0.4, 1.0 - 0.5 * s), 1.0 + 0.8 * s)),
            imu_pitch_bias=float(rng.uniform(-0.055 * s, 0.055 * s)),
            imu_roll_bias=float(rng.uniform(-0.035 * s, 0.035 * s)),
            action_delay_steps=int(rng.integers(0, 3)) if s > 0.2 else 1,
        )
        self.apply(model, params)
        return params

    def apply(self, model: mujoco.MjModel, params: DomainRandParams) -> None:
        model.body_mass[:] = self.base_body_mass * params.mass_scale
        model.body_inertia[:] = self.base_body_inertia * params.mass_scale
        model.body_ipos[:] = self.base_body_ipos
        model.body_ipos[self.body_id, 0] += params.com_offset_x
        model.body_ipos[self.body_id, 2] += params.com_offset_z
        model.geom_friction[:] = self.base_geom_friction
        model.geom_friction[:, 0] = self.base_geom_friction[:, 0] * params.friction
        model.dof_damping[:] = self.base_dof_damping
        for d in self.leg_dof_ids:
            model.dof_damping[d] = self.base_dof_damping[d] * params.leg_damping_scale
        for d in self.wheel_dof_ids:
            model.dof_damping[d] = self.base_dof_damping[d] * params.wheel_damping_scale
        model.actuator_ctrlrange[:] = self.base_actuator_ctrlrange
        model.actuator_ctrlrange[:2] *= params.leg_torque_scale
        model.actuator_ctrlrange[2:] *= params.wheel_torque_scale


def read_forward_tof(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    handles: SimHandles,
    quat: np.ndarray,
    wheel_radius: float = URDF_SPEC.wheel_radius,
    max_range: float = 4.0,
) -> float:
    """Simulated horizontal forward ToF rangefinder distance from body center to nearest obstacle/step."""
    w, x, y, z = (float(quat[i]) for i in range(4))
    # Horizontal forward unit vector = body_Y x world_Z (invariant to 180-deg pitch inversion)
    by_wx, by_wy = 2.0 * (x * y - w * z), 1.0 - 2.0 * (x * x + z * z)
    norm = math.hypot(by_wy, -by_wx) + 1e-9
    fwd = np.array([by_wy / norm, -by_wx / norm, 0.0], dtype=np.float64)

    body_pos = data.xpos[handles.body_id]
    fa, ba = data.site_xpos[handles.site_front_axle], data.site_xpos[handles.site_back_axle]
    lead_off = max(float(np.dot(fa[:2] - body_pos[:2], fwd[:2])), float(np.dot(ba[:2] - body_pos[:2], fwd[:2]))) + wheel_radius + 0.01
    origin = np.array([body_pos[0] + fwd[0] * lead_off, body_pos[1] + fwd[1] * lead_off, min(float(fa[2]), float(ba[2])) + 0.01])

    geom_id = np.array([-1], dtype=np.int32)
    dist = float(mujoco.mj_ray(model, data, origin, fwd, None, 1, -1, geom_id))
    if dist < 0.0 or geom_id[0] < 0 or int(model.geom_bodyid[geom_id[0]]) != 0:
        return max_range
    return min(max_range, lead_off + dist)


def inspect_contacts(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    front_wheel_ids: set[int] | frozenset[int],
    back_wheel_ids: set[int] | frozenset[int],
) -> tuple[bool, bool, int, int, float]:
    """Classify active MuJoCo contacts via `geom_bodyid == 0` for world geoms.

    Returns (front_wheel_contact, back_wheel_contact, self_contacts, non_wheel_contacts, peak_force_N).
    """
    fc = bc = False
    self_contacts = non_wheel_contacts = 0
    peak_force = 0.0
    cf = np.zeros(6, dtype=np.float64)
    for i in range(data.ncon):
        con = data.contact[i]
        g1, g2 = int(con.geom1), int(con.geom2)
        b1, b2 = int(model.geom_bodyid[g1]), int(model.geom_bodyid[g2])
        mujoco.mj_contactForce(model, data, i, cf)
        peak_force = max(peak_force, abs(float(cf[0])))
        if b1 > 0 and b2 > 0:
            self_contacts += 1
        elif b1 == 0 or b2 == 0:
            rg = g2 if b1 == 0 else g1
            if rg in front_wheel_ids:
                fc = True
            elif rg in back_wheel_ids:
                bc = True
            else:
                non_wheel_contacts += 1
    return fc, bc, self_contacts, non_wheel_contacts, peak_force
