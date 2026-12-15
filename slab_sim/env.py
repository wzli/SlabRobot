"""Gymnasium MuJoCo environment for multi-skill adaptive SlabRobot training & evaluation."""

from __future__ import annotations

import math
from collections import deque
from typing import Any

import gymnasium as gym
import mujoco
import numpy as np

from slab_ctrl.kinematics import (
    ReferencePose,
    SlabMode,
    equilibrium_support_leg_angle,
    fold_to_compact_reference,
    planar_kinematics,
    preset_pose,
    projected_gravity,
    quat_to_pitch_roll_yaw,
    quintic,
    somersault_reference,
    standup_reference,
    unfold_from_compact_reference,
    vault_hurdle_reference,
    wrap_angle,
)
from slab_ctrl.wbc import WholeBodyBaseController
from slab_sim.model import (
    DomainRandParams,
    DomainRandomizer,
    SimHandles,
    TerrainConfig,
    inspect_contacts,
    load_model,
    read_forward_tof,
)
from slab_sim.robot_params import RobotSpec, URDF_SPEC

OBS_DIM = 24
PROPRIO_DIM = 16
HIST_LEN = 8
HIST_STRIDE = 2
ACT_DIM = 4
PRIV_EXTRA_DIM = 18  # linvel(3) + heights(3) + contacts(3) + dr_params(9)
CRITIC_OBS_DIM = OBS_DIM + PRIV_EXTRA_DIM  # 42
AUX_TARGET_DIM = 12  # vx(1) + contacts(2) + dr_params(9)


class SlabEnv(gym.Env):
    """Unified 100 Hz multi-skill MuJoCo environment for residual adaptive RL training & eval.

    4D action space in [-1, 1]: bounded residuals [dq_f, dq_b, tau_wf, tau_wb] on top of
    the analytical Whole-Body CoM/LQR Base Controller (mirrored identically in C99).
    """

    metadata = {"render_modes": ["rgb_array"], "render_fps": 30}

    def __init__(
        self,
        spec: RobotSpec = URDF_SPEC,
        task_mode: str = "multi",
        terrain: TerrainConfig | None = None,
        dr_strength: float = 0.0,
        curriculum_level: float = 0.0,
        episode_seconds: float = 9.0,
        add_sensor_noise: bool = True,
        external_command: bool = False,
        seed: int | None = None,
    ):
        super().__init__()
        self.spec, self.task_mode, self.fixed_terrain = spec, task_mode, terrain
        self.dr_strength, self.curriculum_level = float(dr_strength), float(curriculum_level)
        self.max_steps = int(round(episode_seconds / spec.control_dt))
        self.n_substeps = max(1, int(round(spec.control_dt / spec.physics_dt)))
        self.add_sensor_noise, self.external_command = add_sensor_noise, external_command
        self.rng = np.random.default_rng(seed)

        self.wbc = WholeBodyBaseController(spec=spec)
        self.leg_residual_scale, self.wheel_residual_scale = 0.25, 6.0
        self.cmd_pitch_dot_ref, self.cmd_pivot_hint = 0.0, 0
        self.observation_space = gym.spaces.Box(-np.inf, np.inf, shape=(OBS_DIM,), dtype=np.float32)
        self.action_space = gym.spaces.Box(-1.0, 1.0, shape=(ACT_DIM,), dtype=np.float32)

        self.active_terrain = terrain or TerrainConfig(kind="flat")
        self._build_model(self.active_terrain)

        self.step_count = self.airborne_steps = self.total_body_ground_hits = 0
        self._collapse_steps = self._four_wheel_cheat_steps = 0
        self.dr_params = DomainRandParams()
        self.prev_action = np.zeros(ACT_DIM, dtype=np.float32)
        self.filt_action = np.zeros(ACT_DIM, dtype=np.float32)
        self.action_queue: deque[np.ndarray] = deque(maxlen=4)
        self.proprio_ring: deque[np.ndarray] = deque(maxlen=HIST_LEN * HIST_STRIDE)
        self.cmd = ReferencePose(0.0, -math.pi / 2, math.pi / 2)
        self.current_task = "balance"
        self.unwrapped_pitch = self.last_raw_pitch = self.init_x = self.max_x = 0.0
        self._task_schedule: list[tuple[int, ReferencePose]] = []
        self._somersault_start_step = self._somersault_stage = self._transition_pivot = 0
        self._somersault_dur_steps, self._somersault_dir, self._somersault_step_h = 280, 1, 0.0
        self._push_step, self._push_force = -1, np.zeros(3)
        self.online_pitch_trim, self.online_wheel_gain, self.z2_sym = 0.0, 1.0, False

    def _build_model(self, terrain: TerrainConfig) -> None:
        self.active_terrain = terrain
        self.model, self.data = load_model(spec=self.spec, terrain=terrain, use_torque_actuators=True)
        self.randomizer = DomainRandomizer(self.model)
        self.h = SimHandles.from_model(self.model)
        # Keep flat attribute aliases used by external callers/tests
        self.body_id, self.j_fl, self.j_bl = self.h.body_id, self.h.j_fl, self.h.j_bl
        self.v_fl, self.v_bl, self.v_wheels = self.h.v_fl, self.h.v_bl, self.h.v_wheels
        self.site_front_axle, self.site_back_axle = self.h.site_front_axle, self.h.site_back_axle
        self.s_quat, self.s_gyro, self.s_linvel = self.h.s_quat, self.h.s_gyro, self.h.s_linvel

    def set_curriculum(self, dr_strength: float, curriculum_level: float) -> None:
        self.dr_strength, self.curriculum_level = float(dr_strength), float(curriculum_level)

    def set_command(self, ref: ReferencePose) -> None:
        self.cmd = ref

    def read_forward_tof(self, max_range: float = 4.0) -> float:
        return read_forward_tof(self.model, self.data, self.h, self.data.sensordata[self.s_quat], self.spec.wheel_radius, max_range)

    def inspect_contacts(self) -> tuple[bool, bool, int, int, float]:
        return inspect_contacts(self.model, self.data, self.h.fw_ids, self.h.bw_ids)

    def _set_robot_pose(self, pitch: float, q_f: float, q_b: float, x_center: float = 0.0, ground_z: float = 0.0, yaw: float = 0.0) -> None:
        mujoco.mj_resetData(self.model, self.data)
        kin = planar_kinematics(pitch, q_f, q_b, self.spec)
        body_z = ground_z + self.spec.wheel_radius - min(float(kin["front_axle"][1]), float(kin["back_axle"][1])) + 0.002
        cy, sy, cp, sp = math.cos(0.5 * yaw), math.sin(0.5 * yaw), math.cos(0.5 * pitch), math.sin(0.5 * pitch)
        self.data.qpos[0:3] = [x_center, 0.0, body_z]
        self.data.qpos[3:7] = [cy * cp, -sy * sp, cy * sp, sy * cp]
        self.data.qpos[self.j_fl], self.data.qpos[self.j_bl] = q_f, q_b
        self.data.qvel[:] = 0.0
        mujoco.mj_forward(self.model, self.data)

    def _sample_task(self) -> str:
        if self.task_mode == "foundation":
            return "balance" if self.rng.random() < 0.65 else "transition"
        if self.task_mode != "multi":
            return self.task_mode
        return str(self.rng.choice(["transform", "balance", "transition", "somersault_flat", "step", "obstacle"],
                                   p=[0.12, 0.22, 0.18, 0.18, 0.15, 0.15]))

    def _slew_cmd(self, target: ReferencePose, leg_rate: float, pitch_rate: float | None = None) -> ReferencePose:
        max_dq = leg_rate * self.spec.control_dt
        pitch = target.pitch
        if pitch_rate is not None:
            max_dp = pitch_rate * self.spec.control_dt
            pitch = wrap_angle(self.cmd.pitch + float(np.clip(wrap_angle(target.pitch - self.cmd.pitch), -max_dp, max_dp)))
        return ReferencePose(
            pitch=pitch,
            q_f=self.cmd.q_f + float(np.clip(target.q_f - self.cmd.q_f, -max_dq, max_dq)),
            q_b=self.cmd.q_b + float(np.clip(target.q_b - self.cmd.q_b, -max_dq, max_dq)),
            vx=target.vx, wz=target.wz, balance_mode=target.balance_mode,
        )

    def _schedule_target(self, t: int) -> ReferencePose:
        target = self.cmd
        for start_t, pose in self._task_schedule:
            if t >= start_t:
                target = pose
        return target

    def _update_task_command(self) -> None:
        if self.external_command:
            return
        t = self.step_count
        if self.current_task == "transform":
            self.z2_sym = False
            if self._somersault_stage == 1 and t >= 340:
                u = max(0.0, 1.0 - (t - 340) / 420.0)
                self.cmd = fold_to_compact_reference(u, spec=self.spec)
                r2 = fold_to_compact_reference(max(0.0, u - 0.01), spec=self.spec)
                self.cmd_pitch_dot_ref = wrap_angle(r2.pitch - self.cmd.pitch) / (0.01 * 420.0 * self.spec.control_dt) if u > 0.0 else 0.0
                self.cmd_pivot_hint = 1 if self.cmd.balance_mode > 0.05 else 0
            else:
                self.cmd_pivot_hint, self.cmd_pitch_dot_ref = 0, 0.0
                self.cmd = self._slew_cmd(self._schedule_target(t), leg_rate=2.2)
        elif self.current_task == "balance":
            self.cmd_pivot_hint = 1 if self.cmd.pitch >= 0.0 else -1
            self.cmd_pitch_dot_ref = 0.0
            self.cmd = self._slew_cmd(self._schedule_target(t), leg_rate=2.0, pitch_rate=1.6)
        elif self.current_task == "transition":
            self.cmd = self._schedule_target(t)
            self.cmd_pivot_hint = self._transition_pivot if self.cmd.balance_mode > 0.2 else 0
            self.cmd_pitch_dot_ref = 0.0
        elif self.current_task == "somersault_flat":
            dt_s, dur = t - self._somersault_start_step, self._somersault_dur_steps
            if dt_s < 0 or dt_s > 2 * dur + 80:
                self.cmd = preset_pose(SlabMode.QUAD_TALL, self.spec)
                self.cmd_pivot_hint, self.cmd_pitch_dot_ref, self.z2_sym = 0, 0.0, False
            elif dt_s <= dur:
                u = dt_s / dur
                self.cmd = somersault_reference(u, self._somersault_dir, False, 0.0, self.spec)
                r2 = somersault_reference(min(1.0, u + 0.01), self._somersault_dir, False, 0.0, self.spec)
                self.cmd_pitch_dot_ref = wrap_angle(r2.pitch - self.cmd.pitch) / (0.01 * dur * self.spec.control_dt)
                self.cmd_pivot_hint, self.z2_sym = (1 if self._somersault_dir >= 0 else -1), False
            elif dt_s <= dur + 80:
                self.cmd = preset_pose(SlabMode.QUAD_INVERTED, self.spec)
                self.cmd_pivot_hint, self.cmd_pitch_dot_ref, self.z2_sym = 0, 0.0, True
            else:
                u = (dt_s - dur - 80) / dur
                self.cmd = somersault_reference(u, self._somersault_dir, True, 0.0, self.spec)
                r2 = somersault_reference(min(1.0, u + 0.01), self._somersault_dir, True, 0.0, self.spec)
                self.cmd_pitch_dot_ref = wrap_angle(r2.pitch - self.cmd.pitch) / (0.01 * dur * self.spec.control_dt)
                self.cmd_pivot_hint, self.z2_sym = (-1 if self._somersault_dir >= 0 else 1), True
        elif self.current_task in ("obstacle", "step"):
            q0, inv = preset_pose(SlabMode.QUAD_TALL, self.spec), preset_pose(SlabMode.QUAD_INVERTED, self.spec)
            step_h = self._somersault_step_h
            is_obs = self.current_task == "obstacle"
            q_land = -0.50 if is_obs else -math.asin(float(np.clip((self.spec.leg_length - step_h - 0.05) / max(self.spec.leg_length, 0.1), 0.25, 0.90)))
            standoff = 1.88 if is_obs else 1.86
            dur0 = 360.0 if is_obs else 340.0
            q_mid = 0.10 if is_obs else -0.45

            if self._somersault_stage == 0:
                self.z2_sym = False
                err_x = (self.active_terrain.start_x - standoff) - float(self.data.xpos[self.body_id, 0])
                if abs(err_x) > 0.02:
                    self.cmd = ReferencePose(q0.pitch, q0.q_f, q0.q_b, vx=float(np.clip(1.2 * err_x, -0.35, 0.50)))
                    self.cmd_pivot_hint, self.cmd_pitch_dot_ref = 0, 0.0
                else:
                    self._somersault_stage, self._somersault_start_step = 10, t
            if self._somersault_stage == 10:
                self.cmd = ReferencePose(q0.pitch, q0.q_f, q0.q_b)
                self.cmd_pivot_hint, self.cmd_pitch_dot_ref = 0, 0.0
                if t - self._somersault_start_step >= 30:
                    self._somersault_stage, self._somersault_start_step = 1, t
            if self._somersault_stage == 1:
                u = (t - self._somersault_start_step) / dur0
                if u <= 1.0:
                    r = somersault_reference(u, 1, False, step_h, self.spec, q_mid=q_mid, q_land_override=q_land)
                    r2 = somersault_reference(min(1.0, u + 0.01), 1, False, step_h, self.spec, q_mid=q_mid, q_land_override=q_land)
                    self.cmd = ReferencePose(r.pitch, r.q_f, r.q_b, vx=0.0, balance_mode=r.balance_mode)
                    self.cmd_pitch_dot_ref = wrap_angle(r2.pitch - r.pitch) / (0.01 * dur0 * self.spec.control_dt)
                    self.cmd_pivot_hint = 1
                else:
                    self._somersault_stage, self._somersault_start_step, self.z2_sym = 2, t, True
            if self._somersault_stage == 2:
                dt_s = t - self._somersault_start_step
                if is_obs:
                    if dt_s < 240:
                        u1 = dt_s / 240.0
                        r = vault_hurdle_reference(u1, q_land, self.spec, inverted_start=True)
                        r2 = vault_hurdle_reference(min(1.0, u1 + 0.01), q_land, self.spec, inverted_start=True)
                        vx_h = 0.88 * math.sin(math.pi * (u1 - 0.15) / 0.85) if u1 > 0.15 else 0.0
                        self.cmd = ReferencePose(r.pitch, r.q_f, r.q_b, vx=vx_h, balance_mode=r.balance_mode)
                        self.cmd_pitch_dot_ref = wrap_angle(r2.pitch - r.pitch) / (0.01 * 240.0 * self.spec.control_dt)
                        self.cmd_pivot_hint = -1 if r.balance_mode > 0.05 else 0
                    else:
                        self._somersault_stage, self._somersault_start_step = 3, t
                        self.cmd_pivot_hint, self.cmd_pitch_dot_ref = 0, 0.0
                elif dt_s < 130:
                    s = quintic(dt_s / 130.0)
                    self.cmd = ReferencePose(inv.pitch, (1.0 - s) * (math.pi / 2) + s * 0.90, (1.0 - s) * q_land + s * (-math.pi / 2), vx=0.68)
                    self.cmd_pivot_hint, self.cmd_pitch_dot_ref = 0, 0.0
                elif dt_s < 220:
                    s = quintic((dt_s - 130) / 90.0)
                    self.cmd = ReferencePose(inv.pitch, (1.0 - s) * 0.90 + s * (math.pi / 2), -math.pi / 2, vx=0.68)
                    self.cmd_pivot_hint, self.cmd_pitch_dot_ref = 0, 0.0
                else:
                    self._somersault_stage, self._somersault_start_step = 3, t
                    self.cmd_pivot_hint, self.cmd_pitch_dot_ref = 0, 0.0
            if self._somersault_stage == 3:
                vx_out = 0.0 if is_obs else 0.68 * (1.0 - quintic((t - self._somersault_start_step) / 80.0))
                self.cmd = ReferencePose(inv.pitch, inv.q_f, inv.q_b, vx=vx_out)
                self.cmd_pivot_hint, self.cmd_pitch_dot_ref = 0, 0.0

    def _setup_episode_task(self) -> None:
        self.current_task = self._sample_task()
        self._task_schedule, self._somersault_stage, self._somersault_step_h = [], 0, 0.0
        self._somersault_dur_steps = int(self.rng.integers(280, 350))
        self._somersault_dir = int(self.rng.choice([-1, 1]))

        if self.fixed_terrain is not None:
            desired_terrain = self.fixed_terrain
        elif self.current_task in ("step", "obstacle"):
            h = float(self.rng.uniform(0.12, 0.14 + (0.10 if self.current_task == "step" else 0.09) * self.curriculum_level))
            self._somersault_step_h = h
            desired_terrain = TerrainConfig(
                kind=self.current_task, start_x=float(self.rng.uniform(2.15, 2.55)), step_height=h,
                obstacle_width=float(self.rng.uniform(0.12, 0.18)),
            )
        else:
            desired_terrain = TerrainConfig(kind="flat")

        if desired_terrain != self.active_terrain:
            self._build_model(desired_terrain)
        self.dr_params = (self.randomizer.randomize(self.model, self.rng, self.dr_strength)
                          if self.dr_strength > 1e-4 else self.randomizer.reset_nominal(self.model))

        if self.current_task == "transform":
            p0 = preset_pose(SlabMode.QUAD_TALL, self.spec)
            self._set_robot_pose(p0.pitch, p0.q_f, p0.q_b)
            self._somersault_stage = 1
            self._task_schedule = [
                (0, ReferencePose(0.0, -math.pi / 2, math.pi / 2, 0.55, 0.0)),
                (80, ReferencePose(0.0, -0.30, 0.30, 0.50, 0.45)),
                (210, ReferencePose(0.0, -math.pi / 2, math.pi / 2, 0.0, 0.0)),
            ]
        elif self.current_task == "balance":
            support = "front" if self.rng.random() < 0.5 else "back"
            sgn = 1.0 if support == "front" else -1.0
            p0, u0 = sgn * float(self.rng.uniform(1.05, 1.55)), sgn * float(self.rng.uniform(0.4, 2.3))
            s0 = equilibrium_support_leg_angle(p0, u0, support, self.spec)
            self._set_robot_pose(p0 + float(self.rng.uniform(-0.14, 0.14)), *( (s0, u0) if support == "front" else (u0, s0) ))
            self.data.qvel[4] = float(self.rng.uniform(-0.5, 0.5))
            t_cur = 0
            for k in range(4):
                pd, ud = sgn * float(self.rng.uniform(0.95, 1.65)), sgn * float(self.rng.uniform(0.2, 2.35))
                sd = equilibrium_support_leg_angle(pd, ud, support, self.spec)
                vx = 0.0 if k == 0 else float(self.rng.uniform(-0.9, 0.9))
                wz = 0.0 if k == 0 else float(self.rng.uniform(-0.85, 0.85))
                if abs(vx * wz) > 0.55:
                    wz *= 0.55 / abs(vx * wz)
                self._task_schedule.append((t_cur, ReferencePose(pd, *( (sd, ud) if support == "front" else (ud, sd) ), vx, wz, 1.0)))
                t_cur += int(self.rng.integers(180, 280))
        elif self.current_task == "transition":
            support = "front" if self.rng.random() < 0.5 else "back"
            self._transition_pivot = 1 if support == "front" else -1
            q0 = preset_pose(SlabMode.QUAD_TALL, self.spec)
            self._set_robot_pose(q0.pitch, q0.q_f, q0.q_b)
            self._task_schedule = [(0, q0)]
            t_up, up_dur, dn_dur = 45, 180, 200
            self._task_schedule += [(t_up + k, standup_reference(k / up_dur, support, self.spec)) for k in range(1, up_dur + 1, 6)]
            bp = standup_reference(1.0, support, self.spec)
            self._task_schedule += [
                (t_up + up_dur + 60, ReferencePose(bp.pitch, bp.q_f, bp.q_b, float(self.rng.uniform(-0.55, 0.55)), 0.0, 1.0)),
                (t_up + up_dur + 220, ReferencePose(bp.pitch, bp.q_f, bp.q_b, 0.0, 0.0, 1.0)),
            ]
            t_dn = t_up + up_dur + 270
            for k in range(1, dn_dur + 1, 6):
                u_dn = 1.0 - k / dn_dur
                r = standup_reference(u_dn, support, self.spec)
                self._task_schedule.append((t_dn + k, ReferencePose(r.pitch, r.q_f, r.q_b, 0.0, 0.0, max(r.balance_mode, 0.7 if u_dn > 0.08 else 0.0))))
            self._task_schedule.append((t_dn + dn_dur + 10, q0))
        else:
            p0 = preset_pose(SlabMode.QUAD_TALL, self.spec)
            self._set_robot_pose(p0.pitch, p0.q_f, p0.q_b)
            self._somersault_start_step = 40
            self._somersault_step_h = self.active_terrain.step_height

        if self.current_task in ("balance", "transition") and self.dr_strength > 0.05:
            self._push_step = int(self.rng.integers(120, max(150, self.max_steps - 120)))
            f_mag = float(self.rng.uniform(25.0, 65.0) * min(1.0, self.dr_strength + 0.3))
            self._push_force = np.array([float(self.rng.choice([-1, 1])) * f_mag, 0.0, 0.0])
        else:
            self._push_step, self._push_force = -1, np.zeros(3)

    def _biased_gravity(self, quat: np.ndarray, include_roll: bool = False) -> np.ndarray:
        """Body-frame projected gravity rotated by static IMU pitch/roll bias minus online trim."""
        g_b = projected_gravity(quat)
        net_p = self.dr_params.imu_pitch_bias - self.online_pitch_trim
        if abs(net_p) > 1e-6:
            c, s = math.cos(net_p), math.sin(net_p)
            gx, gz = float(g_b[0]), float(g_b[2])
            g_b[0], g_b[2] = c * gx - s * gz, s * gx + c * gz
        if include_roll and abs(self.dr_params.imu_roll_bias) > 1e-6:
            c, s = math.cos(self.dr_params.imu_roll_bias), math.sin(self.dr_params.imu_roll_bias)
            gy, gz = float(g_b[1]), float(g_b[2])
            g_b[1], g_b[2] = c * gy - s * gz, s * gy + c * gz
        return g_b

    def _get_proprio_and_obs(self) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        quat = self.data.sensordata[self.s_quat].copy()
        gyro = self.data.sensordata[self.s_gyro].copy()
        linvel = self.data.sensordata[self.s_linvel].copy()
        g_b = self._biased_gravity(quat, include_roll=True)

        qf, qb = float(self.data.qpos[self.j_fl]), float(self.data.qpos[self.j_bl])
        qdf, qdb = float(self.data.qvel[self.v_fl]), float(self.data.qvel[self.v_bl])
        wf = 0.5 * (float(self.data.qvel[self.v_wheels[0]]) + float(self.data.qvel[self.v_wheels[1]]))
        wb = 0.5 * (float(self.data.qvel[self.v_wheels[2]]) + float(self.data.qvel[self.v_wheels[3]]))

        if self.add_sensor_noise:
            g_b = g_b + self.rng.normal(0.0, 0.012, size=3).astype(np.float32)
            gyro = gyro + self.rng.normal(0.0, 0.03, size=3)
            qf += float(self.rng.normal(0.0, 0.006)); qb += float(self.rng.normal(0.0, 0.006))
            qdf += float(self.rng.normal(0.0, 0.05)); qdb += float(self.rng.normal(0.0, 0.05))
            wf += float(self.rng.normal(0.0, 0.25)); wb += float(self.rng.normal(0.0, 0.25))

        proprio = np.array([
            g_b[0], g_b[1], g_b[2], gyro[0] * 0.25, gyro[1] * 0.25, gyro[2] * 0.25,
            qf / math.pi, qb / math.pi, qdf / 6.0, qdb / 6.0, wf / 25.0, wb / 25.0,
            *self.prev_action,
        ], dtype=np.float32)

        gn = math.hypot(float(g_b[0]), float(g_b[2])) + 1e-6
        sp, cp, sc, cc = float(g_b[0]) / gn, -float(g_b[2]) / gn, math.sin(self.cmd.pitch), math.cos(self.cmd.pitch)
        obs = np.concatenate([proprio, np.array([
            np.clip(self.cmd.vx / 2.0, -1.5, 1.5), sc, cc, sp * cc - cp * sc, cp * cc + sp * sc,
            self.cmd.q_f / math.pi, self.cmd.q_b / math.pi, self.cmd.balance_mode,
        ], dtype=np.float32)])

        self.proprio_ring.append(proprio.copy())
        frames = list(self.proprio_ring)
        history = np.concatenate([frames[max(0, len(frames) - 1 - k * HIST_STRIDE)] for k in range(HIST_LEN)]).astype(np.float32)

        fc, bc, sc_n, nw_n, _ = self.inspect_contacts()
        dr_vec = self.dr_params.to_privileged_vector()
        priv = np.concatenate([
            (linvel / 2.5).astype(np.float32),
            np.array([float(self.data.xpos[self.body_id, 2]), float(self.data.site_xpos[self.site_front_axle, 2]),
                      float(self.data.site_xpos[self.site_back_axle, 2]), float(fc), float(bc), float(nw_n > 0 or sc_n > 0)], dtype=np.float32),
            dr_vec,
        ])
        aux = np.concatenate([np.array([float(linvel[0]) / 2.5, float(fc), float(bc)], dtype=np.float32), dr_vec])
        return obs, history, np.concatenate([obs, priv]), aux

    def reset(self, *, seed: int | None = None, options: dict[str, Any] | None = None) -> tuple[np.ndarray, dict[str, Any]]:
        if seed is not None:
            self.rng = np.random.default_rng(seed)
        self.step_count = self.airborne_steps = self.total_body_ground_hits = self._collapse_steps = self._four_wheel_cheat_steps = 0
        self.prev_action[:] = self.filt_action[:] = 0.0
        self.action_queue.clear(); self.proprio_ring.clear()
        self.online_pitch_trim, self.online_wheel_gain, self.z2_sym = 0.0, 1.0, False

        self._setup_episode_task()
        if self._task_schedule:
            self.cmd = self._task_schedule[0][1]
        self._update_task_command()

        pitch, _, _ = quat_to_pitch_roll_yaw(self.data.sensordata[self.s_quat])
        self.last_raw_pitch = self.unwrapped_pitch = pitch
        self.init_x = self.max_x = float(self.data.xpos[self.body_id, 0])
        for _ in range(4):
            self.action_queue.append(np.zeros(ACT_DIM, dtype=np.float32))

        obs, history, critic_obs, aux = self._get_proprio_and_obs()
        for _ in range(HIST_LEN * HIST_STRIDE - 1):
            self.proprio_ring.append(obs[:PROPRIO_DIM].copy())
        obs, history, critic_obs, aux = self._get_proprio_and_obs()
        return obs, {"history": history, "critic_obs": critic_obs, "aux_target": aux,
                     "task": self.current_task, "dr_params": self.dr_params, "z2_sym": self.z2_sym}

    def _apply_controls(self, action: np.ndarray) -> np.ndarray:
        a = np.clip(action, -1.0, 1.0)
        g_b = self._biased_gravity(self.data.sensordata[self.s_quat])
        qf, qb = float(self.data.qpos[self.j_fl]), float(self.data.qpos[self.j_bl])
        qdf, qdb = float(self.data.qvel[self.v_fl]), float(self.data.qvel[self.v_bl])
        wf = 0.5 * (float(self.data.qvel[self.v_wheels[0]]) + float(self.data.qvel[self.v_wheels[1]]))
        wb = 0.5 * (float(self.data.qvel[self.v_wheels[2]]) + float(self.data.qvel[self.v_wheels[3]]))
        res_w = self.wheel_residual_scale * (0.25 + 0.75 * float(np.clip(self.cmd.balance_mode, 0.0, 1.0)))
        ctrl, _ = self.wbc.compute_base_torques(
            g_b, self.data.sensordata[self.s_gyro], qf, qb, qdf, qdb, wf, wb, self.cmd,
            self.cmd_pitch_dot_ref, self.cmd_pivot_hint,
            (float(a[0]) * self.leg_residual_scale, float(a[1]) * self.leg_residual_scale),
            (float(a[2]) * res_w, float(a[3]) * res_w), self.online_wheel_gain,
        )
        # ODrive back-EMF torque-speed derating & domain-randomized torque scaling
        def _derate(tau: float, vel: float, vmax: float, lim: float, knee: float) -> float:
            if vel * tau > 0.0:
                tau *= max(0.0, 1.0 - max(0.0, abs(vel) - knee * vmax) / ((1.0 - knee) * vmax))
            return float(np.clip(tau, -lim, lim))

        max_lt = self.spec.leg_max_torque * self.dr_params.leg_torque_scale
        max_wt = self.spec.wheel_max_torque * self.dr_params.wheel_torque_scale
        ctrl[0] = _derate(float(ctrl[0]), qdf, self.spec.leg_max_vel, max_lt, 0.70)
        ctrl[1] = _derate(float(ctrl[1]), qdb, self.spec.leg_max_vel, max_lt, 0.70)
        for i in range(4):
            ctrl[2 + i] = _derate(float(ctrl[2 + i]), float(self.data.qvel[self.v_wheels[i]]), self.spec.wheel_max_vel, max_wt, 0.75)
        return ctrl

    def step(self, action: np.ndarray) -> tuple[np.ndarray, float, bool, bool, dict[str, Any]]:
        act = np.clip(np.asarray(action, dtype=np.float32), -1.0, 1.0)
        self.filt_action[:2] += 0.35 * (act[:2] - self.filt_action[:2])
        self.filt_action[2:] += 0.85 * (act[2:] - self.filt_action[2:])
        self.action_queue.append(self.filt_action.copy())
        delayed = self.action_queue[-1 - int(np.clip(self.dr_params.action_delay_steps, 0, len(self.action_queue) - 1))]

        for _ in range(self.n_substeps):
            self.data.ctrl[:] = self._apply_controls(delayed)
            self.data.xfrc_applied[self.body_id, :3] = self._push_force if self._push_step <= self.step_count < self._push_step + 10 else 0.0
            mujoco.mj_step(self.model, self.data)

        self.step_count += 1
        self._update_task_command()
        pitch, roll, yaw = quat_to_pitch_roll_yaw(self.data.sensordata[self.s_quat])
        self.unwrapped_pitch += wrap_angle(pitch - self.last_raw_pitch)
        self.last_raw_pitch = pitch

        reward, terminated, metrics = self._compute_reward(act, pitch, roll, yaw)
        self.prev_action = act.copy()
        obs, history, critic_obs, aux = self._get_proprio_and_obs()
        info = {"history": history, "critic_obs": critic_obs, "aux_target": aux,
                "task": self.current_task, "dr_params": self.dr_params, **metrics}
        return obs, float(reward), bool(terminated), bool(self.step_count >= self.max_steps), info

    def _compute_reward(self, action: np.ndarray, pitch: float, roll: float, yaw: float) -> tuple[float, bool, dict[str, Any]]:
        gyro = self.data.sensordata[self.s_gyro]
        qf, qb = float(self.data.qpos[self.j_fl]), float(self.data.qpos[self.j_bl])
        qdf, qdb = float(self.data.qvel[self.v_fl]), float(self.data.qvel[self.v_bl])
        fc, bc, self_c, nw_c, peak_f = self.inspect_contacts()
        body_c, any_wheel = (nw_c > 0 or self_c > 0), (fc or bc)
        self.airborne_steps += int(not any_wheel)
        self.total_body_ground_hits += int(body_c)

        pitch_err = wrap_angle(pitch - self.cmd.pitch)
        p_gate = math.exp(-5.0 * pitch_err * pitch_err)
        r_pitch = 4.2 * math.exp(-7.0 * pitch_err * pitch_err) - 1.5 * pitch_err * pitch_err
        r_roll = 0.6 * math.exp(-10.0 * roll * roll) - 2.0 * roll * roll
        leg_k = 1.5 if self.cmd.balance_mode > 0.5 else 3.2
        r_legs = 1.5 * math.exp(-leg_k * ((qf - self.cmd.q_f) ** 2 + (qb - self.cmd.q_b) ** 2)) * (0.3 + 0.7 * p_gate)
        v_fwd = float(self.data.qvel[0]) * math.cos(yaw) + float(self.data.qvel[1]) * math.sin(yaw)
        v_err = v_fwd - self.cmd.vx
        r_vel = 2.6 * math.exp(-3.5 * v_err * v_err) * (0.15 + 0.85 * p_gate) - 0.35 * v_err * v_err
        yaw_sign = -1.0 if projected_gravity(self.data.sensordata[self.s_quat])[2] > 0.0 else 1.0
        r_yaw = 0.4 * math.exp(-2.0 * (yaw_sign * float(gyro[2]) - self.cmd.wz) ** 2)

        r_extra = 0.0
        if self.cmd.balance_mode > 0.75:
            if fc != bc:  # genuine 2-wheel balance
                r_extra += 2.6 * p_gate + 0.5 * math.exp(-0.20 * float(gyro[1]) ** 2)
                if max(float(self.data.site_xpos[self.site_front_axle, 2]), float(self.data.site_xpos[self.site_back_axle, 2])) > 0.45:
                    r_extra += 0.8 * p_gate
            elif fc and bc:
                r_extra -= 2.8
        elif self.cmd.balance_mode < 0.2 and fc and bc:
            r_extra += 0.8

        cur_x = float(self.data.xpos[self.body_id, 0])
        if self.current_task in ("step", "obstacle"):
            if cur_x > self.max_x:
                r_extra += 8.0 * (cur_x - self.max_x)
                self.max_x = cur_x
            if self.current_task == "step":
                tz = self.active_terrain.step_height + self.spec.wheel_radius - 0.03
                r_extra += 0.8 * int(self.data.site_xpos[self.site_front_axle, 2] > tz) + 0.8 * int(self.data.site_xpos[self.site_back_axle, 2] > tz)

        pen = (
            (-5.5 if not any_wheel and self.step_count > 5 else 0.0)
            + (-2.5 if body_c and self.cmd.balance_mode > 0.3 else (-0.5 if body_c else 0.0))
            - 0.25 * float(np.sum((action - self.prev_action) ** 2))
            - (1.6 if self.cmd.balance_mode < 0.2 else 0.35) * float(np.sum(action ** 2))
            - 0.00012 * float(np.sum(self.data.ctrl[:2] ** 2)) - 0.0006 * float(np.sum(self.data.ctrl[2:] ** 2))
            - 0.012 * (qdf * qdf + qdb * qdb)
        )
        reward = 0.5 * p_gate + r_pitch + r_roll + r_legs + r_vel + r_yaw + r_extra + pen

        self._collapse_steps = self._collapse_steps + 1 if (body_c and abs(pitch_err) > 0.85) else 0
        self._four_wheel_cheat_steps = self._four_wheel_cheat_steps + 1 if (self.current_task == "balance" and fc and bc) else 0
        terminated = False
        if abs(roll) > 0.85 or (self.current_task == "balance" and (abs(pitch_err) > 0.65 or self._four_wheel_cheat_steps >= 18)):
            terminated, reward = True, reward - 15.0
        elif self._collapse_steps >= 45:
            terminated, reward = True, reward - 12.0

        return reward, terminated, {
            "pitch_err": abs(pitch_err), "roll": abs(roll), "v_fwd": v_fwd,
            "airborne": float(not any_wheel), "body_contact": float(body_c),
            "self_contacts": self_c, "non_wheel_contacts": nw_c, "peak_force_N": peak_f,
            "front_contact": float(fc), "back_contact": float(bc),
            "body_x": cur_x, "body_z": float(self.data.xpos[self.body_id, 2]), "z2_sym": self.z2_sym,
        }
