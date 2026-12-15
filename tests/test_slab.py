"""Automated test suite for SlabRobot simulation, kinematics, adaptation, and full C99 parity."""

from __future__ import annotations

import ctypes
import math

import mujoco
import numpy as np
import pytest

from slab_ctrl.kinematics import (
    SlabMode,
    equilibrium_support_leg_angle,
    planar_kinematics,
    preset_pose,
    quat_to_pitch_roll_yaw,
    somersault_reference,
    standup_reference,
    unfold_from_compact_reference,
    wrap_angle,
)
from slab_ctrl.networks import ArchConfig, SlabAdaptivePolicy
from slab_ctrl.online_adapt import OnlineTrimAdapter
from slab_ctrl.planner import PlannerGoal, SlabPlanner
from slab_sim.c_bridge import (
    CSlabAiCommand,
    CSlabAiController,
    CSlabAiOutput,
    CSlabAiPlanner,
    CSlabAiSensors,
    REPO_ROOT,
    fill_c_sensors,
    load_libslab,
)
from slab_sim.env import ACT_DIM, HIST_LEN, OBS_DIM, PROPRIO_DIM, SlabEnv
from slab_sim.model import DomainRandomizer, SimHandles, TerrainConfig, inspect_contacts, load_model
from slab_sim.robot_params import REAL_HW_SPEC, URDF_SPEC


def _require_c99_lib():
    if not (REPO_ROOT / "libslab" / "include" / "slab_nn_weights.h").exists():
        pytest.skip("slab_nn_weights.h not yet exported")
    return load_libslab(rebuild=False)


def test_model_masses_and_terrains():
    for kind in ("flat", "step", "obstacle", "stairs", "slope", "rough", "demo_course"):
        m, d = load_model(terrain=TerrainConfig(kind=kind))
        mujoco.mj_forward(m, d)
        assert abs(float(m.body_mass.sum()) - URDF_SPEC.total_mass) < 0.05 and m.nu == 6
    m_hw, d_hw = load_model(spec=REAL_HW_SPEC)
    mujoco.mj_forward(m_hw, d_hw)
    assert abs(float(m_hw.body_mass.sum()) - REAL_HW_SPEC.total_mass) < 0.05


def test_equilibrium_solver_and_inverted_standup():
    for support, pitch, upper in [("front", 1.25, 2.0), ("front", 1.50, 0.3), ("back", -1.25, -2.0), ("back", -1.50, -0.3)]:
        q_sup = equilibrium_support_leg_angle(pitch, upper, support)
        kin = planar_kinematics(pitch, *( (q_sup, upper) if support == "front" else (upper, q_sup) ))
        axle = kin["front_axle" if support == "front" else "back_axle"]
        assert abs(float(kin["com"][0] - axle[0])) < 0.005 and axle[1] < kin["com"][1]

    for support in ("front", "back"):
        r_inv = standup_reference(1.0, support, URDF_SPEC, inverted_start=True)
        kin = planar_kinematics(r_inv.pitch, r_inv.q_f, r_inv.q_b, URDF_SPEC)
        phys_axle = kin["back_axle" if support == "front" else "front_axle"]
        assert abs(float(kin["com"][0] - phys_axle[0])) < 0.005 and phys_axle[1] < kin["com"][1]


def test_somersault_joint_limits_and_continuity():
    for inv in (False, True):
        for direction in (1, -1):
            prev = None
            for u in np.linspace(0.0, 1.0, 81):
                ref = somersault_reference(float(u), direction, inv)
                assert REAL_HW_SPEC.min_leg_pos <= ref.q_f <= REAL_HW_SPEC.max_leg_pos
                assert REAL_HW_SPEC.min_leg_pos <= ref.q_b <= REAL_HW_SPEC.max_leg_pos
                if prev is not None:
                    assert abs(ref.q_f - prev.q_f) < 0.22 and abs(ref.q_b - prev.q_b) < 0.22
                prev = ref


def test_compact_symmetric_fold_and_real_self_collision():
    comp = preset_pose(SlabMode.COMPACT)
    assert abs(comp.q_f - URDF_SPEC.min_leg_pos) < 1e-6 and abs(comp.q_b - URDF_SPEC.min_leg_pos) < 1e-6

    m, d = load_model(URDF_SPEC, TerrainConfig("flat"), use_torque_actuators=True)
    h = SimHandles.from_model(m)
    d.qpos[0:3], d.qpos[3:7] = [0.0, 0.0, 0.5], [1.0, 0.0, 0.0, 0.0]

    # True CAD symmetric fold (-pi, -pi): zero self-collision
    d.qpos[h.j_fl], d.qpos[h.j_bl] = comp.q_f, comp.q_b
    mujoco.mj_forward(m, d)
    assert inspect_contacts(m, d, h.fw_ids, h.bw_ids)[2] == 0

    # Illegal same-side crossing (-2.2, +2.2) MUST physically self-collide
    d.qpos[h.j_fl], d.qpos[h.j_bl] = -2.2, 2.2
    mujoco.mj_forward(m, d)
    assert inspect_contacts(m, d, h.fw_ids, h.bw_ids)[2] > 0

    for inv in (False, True):
        r0, r1 = unfold_from_compact_reference(0.0, URDF_SPEC, inv), unfold_from_compact_reference(1.0, URDF_SPEC, inv)
        assert abs(r0.q_f - URDF_SPEC.min_leg_pos) < 1e-4 and abs(r0.q_b - URDF_SPEC.min_leg_pos) < 1e-4
        assert abs(r1.q_f - (math.pi / 2 if inv else -math.pi / 2)) < 1e-4
        for u in np.linspace(0.0, 1.0, 41):
            ru = unfold_from_compact_reference(float(u), URDF_SPEC, inv)
            assert URDF_SPEC.min_leg_pos - 1e-5 <= ru.q_f <= URDF_SPEC.max_leg_pos + 1e-5
            assert URDF_SPEC.min_leg_pos - 1e-5 <= ru.q_b <= URDF_SPEC.max_leg_pos + 1e-5


def test_domain_randomizer_and_env_all_tasks():
    m, _ = load_model()
    dr, orig = DomainRandomizer(m), m.body_mass.copy()
    params = dr.randomize(m, np.random.default_rng(7), strength=1.0)
    assert not np.allclose(m.body_mass, orig) and params.to_privileged_vector().shape == (9,)
    dr.reset_nominal(m)
    assert np.allclose(m.body_mass, orig)

    for task in ("transform", "balance", "transition", "somersault_flat", "step", "obstacle"):
        env = SlabEnv(task_mode=task, dr_strength=0.4, curriculum_level=0.7, seed=11)
        obs, info = env.reset()
        assert obs.shape == (OBS_DIM,) and info["history"].shape == (HIST_LEN * PROPRIO_DIM,)
        obs2, r, _, _, _ = env.step(np.zeros(ACT_DIM, dtype=np.float32))
        assert obs2.shape == (OBS_DIM,) and np.isfinite(r)


def test_online_trim_adapter_bidirectional_and_quasistatic_gate():
    for deg in (4.0, -4.0):
        adapter, true_bias = OnlineTrimAdapter(), math.radians(deg)
        for _ in range(2500):
            resid = true_bias - adapter.state.pitch_trim
            adapter.update(True, 0.0, -4.5 * resid, -0.8 * resid, resid, 0.0, 0.0, 0.0, 0.0)
        assert abs(adapter.state.pitch_trim - true_bias) < math.radians(0.8)

    # Trim must remain frozen during agile maneuvers (cmd_pitch_dot != 0)
    before = adapter.state.pitch_trim
    for _ in range(100):
        adapter.update(True, 0.0, -1.0, -0.5, 0.1, 0.2, -0.2, 0.1, cmd_pitch_dot=1.5)
    assert adapter.state.pitch_trim == before


def test_esp32_footprint_and_c99_inference():
    stats = SlabAdaptivePolicy(ArchConfig()).esp32_stats()
    assert stats["flash_kb"] < 100.0 and stats["sram_kb"] < 8.0 and stats["est_esp32_ms"] < 2.0

    lib = _require_c99_lib()
    f32p = ctypes.POINTER(ctypes.c_float)
    lib.slab_ai_infer_raw.argtypes = [f32p, f32p, f32p, f32p]
    obs, hist = np.zeros(OBS_DIM, np.float32), np.zeros(HIST_LEN * PROPRIO_DIM, np.float32)
    act, lat = np.zeros(ACT_DIM, np.float32), np.zeros(8, np.float32)
    lib.slab_ai_infer_raw(obs.ctypes.data_as(f32p), hist.ctypes.data_as(f32p), act.ctypes.data_as(f32p), lat.ctypes.data_as(f32p))
    assert np.all(np.isfinite(act)) and np.all(np.abs(act) <= 1.0 + 1e-5)


def test_c99_planner_sequencing_tof_and_blind_stall():
    _require_c99_lib()
    planner = SlabPlanner(URDF_SPEC)
    q_up = np.array([1.0, 0.0, 0.0, 0.0])

    # Auto-unfold from COMPACT before standing up
    planner.reset(SlabMode.COMPACT)
    planner.set_goal(PlannerGoal.BALANCE_FRONT)
    assert planner.phase_label == "unfold_from_compact"
    out = None
    for _ in range(720):
        out = planner.step(q_up, planner.cur_qf, planner.cur_qb, 0.0)
        if out.maneuver_done:
            break
    assert out is not None and out.maneuver_done and out.phase_label == "balance_front"

    # ToF rangefinder approach: moderate height (16cm) uses upright front-lift; taller (22cm) escalates to somersault
    planner.reset(SlabMode.QUAD_TALL)
    planner.set_goal(PlannerGoal.VAULT_OBSTACLE, step_height=0.16, blind_trigger=True)
    out = planner.step(q_up, planner.cur_qf, planner.cur_qb, 0.30, vx_cmd=0.6, tof_dist_m=1.5)
    assert out.phase_label == "approach_obstacle" and out.cmd.vx > 0.0
    for _ in range(15):
        out = planner.step(q_up, planner.cur_qf, planner.cur_qb, 0.01, vx_cmd=0.6, tof_dist_m=0.80)
    assert out.phase_label == "front_lift_obstacle"

    planner.reset(SlabMode.QUAD_TALL)
    planner.set_goal(PlannerGoal.VAULT_OBSTACLE, step_height=0.22, blind_trigger=True)
    for _ in range(15):
        out = planner.step(q_up, planner.cur_qf, planner.cur_qb, 0.01, vx_cmd=0.6, tof_dist_m=1.88)
    assert out.phase_label == "vault_obstacle_flip"

    # Blind fallback (tof=None): no false trigger before rolling, then backs off on stall
    planner.reset(SlabMode.QUAD_TALL)
    planner.set_goal(PlannerGoal.VAULT_OBSTACLE, blind_trigger=True)
    for _ in range(25):
        out = planner.step(q_up, planner.cur_qf, planner.cur_qb, 0.0, vx_cmd=0.6)
    assert out.phase_label == "approach_obstacle"
    for _ in range(10):
        planner.step(q_up, planner.cur_qf, planner.cur_qb, 0.40, vx_cmd=0.6)
    for _ in range(12):
        out = planner.step(q_up, planner.cur_qf, planner.cur_qb, 0.02, vx_cmd=0.6)
    assert out.phase_label == "blind_contact_backoff"

    # Inverted & BALANCE_BACK resets
    planner.reset(SlabMode.BALANCE_BACK)
    out = planner.step(q_up, planner.cur_qf, planner.cur_qb, 0.0)
    assert out.pivot_hint == -1 and out.phase_label == "balance_back" and not out.z2_sym
    planner.reset(SlabMode.QUAD_INVERTED)
    planner.set_goal(PlannerGoal.BALANCE_FRONT)
    for _ in range(270):
        out = planner.step(np.array([0.0, 0.0, 1.0, 0.0]), planner.cur_qf, planner.cur_qb, 0.0)
    assert out.maneuver_done and out.pivot_hint == -1 and out.z2_sym


def test_c99_end_to_end_tick_upright_balance():
    lib = _require_c99_lib()
    c_ctrl, c_plan, cs, co = CSlabAiController(), CSlabAiPlanner(), CSlabAiSensors(), CSlabAiOutput()
    lib.slab_ai_init(ctypes.byref(c_ctrl))
    c_ctrl.trim.enable_online_adapt = False
    lib.slab_planner_reset(ctypes.byref(c_plan), ctypes.byref(c_ctrl), int(SlabMode.BALANCE_FRONT))

    m, d = load_model(URDF_SPEC, TerrainConfig("flat"), use_torque_actuators=True)
    h = SimHandles.from_model(m)
    pose = standup_reference(1.0, "front", URDF_SPEC)
    kin0 = planar_kinematics(pose.pitch, pose.q_f, pose.q_b, URDF_SPEC)
    d.qpos[0:3] = [0.0, 0.0, URDF_SPEC.wheel_radius - min(kin0["front_axle"][1], kin0["back_axle"][1]) + 0.002]
    d.qpos[3:7] = [math.cos(0.5 * pose.pitch), 0.0, math.sin(0.5 * pose.pitch), 0.0]
    d.qpos[h.j_fl], d.qpos[h.j_bl] = pose.q_f, pose.q_b
    mujoco.mj_forward(m, d)

    perrs = []
    for _ in range(300):  # 3.0 s upright balance via single-call C99 slab_ctrl_tick()
        fill_c_sensors(cs, d, h)
        lib.slab_ctrl_tick(ctypes.byref(c_ctrl), ctypes.byref(c_plan), ctypes.byref(cs), 0.0, 0.0, -1.0, ctypes.byref(co))
        for _ in range(2):
            d.ctrl[:] = [co.leg_torque[0], co.leg_torque[1], *co.wheel_torque]
            mujoco.mj_step(m, d)
        p_now, _, _ = quat_to_pitch_roll_yaw(d.sensordata[h.s_quat])
        perrs.append(abs(wrap_angle(p_now - pose.pitch)))
    assert math.degrees(float(np.mean(perrs))) < 8.0


def test_c99_z2_symmetry_compact_clamp_and_real_hw_init():
    lib = _require_c99_lib()
    c1, c2, c_hw = CSlabAiController(), CSlabAiController(), CSlabAiController()
    lib.slab_ai_init(ctypes.byref(c1)); lib.slab_ai_init(ctypes.byref(c2)); lib.slab_ai_init_real_hw(ctypes.byref(c_hw))
    c1.trim.enable_online_adapt = c2.trim.enable_online_adapt = False
    assert abs(c_hw.leg_length - REAL_HW_SPEC.leg_length) < 1e-4 and abs(c_hw.max_leg_pos - REAL_HW_SPEC.max_leg_pos) < 1e-4

    # Exact Z2 symmetry in C99: inverted input with z2_sym=True yields limb-swapped upright action
    s_up, s_inv = CSlabAiSensors(), CSlabAiSensors()
    s_up.quat[:], s_up.gyro[:] = [1.0, 0.0, 0.0, 0.0], [0.1, 0.2, -0.15]
    s_up.q_f, s_up.q_b, s_up.qd_f, s_up.qd_b = -1.5, 1.4, 0.3, -0.2
    s_up.w_fl = s_up.w_fr = 2.0; s_up.w_bl = s_up.w_br = -1.0
    s_inv.quat[:], s_inv.gyro[:] = [0.0, 0.0, 1.0, 0.0], [-0.1, 0.2, 0.15]
    s_inv.q_f, s_inv.q_b, s_inv.qd_f, s_inv.qd_b = 1.4, -1.5, -0.2, 0.3
    s_inv.w_fl = s_inv.w_fr = -1.0; s_inv.w_bl = s_inv.w_br = 2.0

    o_up, o_inv = CSlabAiOutput(), CSlabAiOutput()
    lib.slab_ai_step(ctypes.byref(c1), ctypes.byref(s_up), ctypes.byref(CSlabAiCommand(0.4, 0.0, 0.2, 0.0, -1.57, 1.57, 1.0, 1, False)), ctypes.byref(o_up))
    lib.slab_ai_step(ctypes.byref(c2), ctypes.byref(s_inv), ctypes.byref(CSlabAiCommand(0.4, 0.0, math.pi + 0.2, 0.0, 1.57, -1.57, 1.0, -1, True)), ctypes.byref(o_inv))
    for i, j in ((0, 1), (1, 0), (2, 3), (3, 2)):
        assert abs(o_inv.raw_action[i] - o_up.raw_action[j]) < 1e-5

    # COMPACT mechanical-stop clamp pins targets at -pi + honors live ctrl->leg_kp
    c3, s_c, o_c, o_k1, o_k2 = CSlabAiController(), CSlabAiSensors(), CSlabAiOutput(), CSlabAiOutput(), CSlabAiOutput()
    lib.slab_ai_init(ctypes.byref(c3))
    s_c.quat[0], s_c.q_f, s_c.q_b = 1.0, -math.pi, -math.pi
    lib.slab_ai_step(ctypes.byref(c3), ctypes.byref(s_c), ctypes.byref(CSlabAiCommand(0.0, 0.0, 0.0, 0.0, -math.pi, -math.pi, 0.0, 0, False)), ctypes.byref(o_c))
    assert abs(o_c.leg_pos_target[0] + math.pi) < 1e-5 and abs(o_c.leg_pos_target[1] + math.pi) < 1e-5

    s_c.q_f, s_c.q_b = -1.40, 1.57
    cmd_k = CSlabAiCommand(0.0, 0.0, 0.0, 0.0, -1.57, 1.57, 0.0, 0, False)
    lib.slab_ai_init(ctypes.byref(c3)); c3.leg_kp = 100.0
    lib.slab_ai_step(ctypes.byref(c3), ctypes.byref(s_c), ctypes.byref(cmd_k), ctypes.byref(o_k1))
    lib.slab_ai_init(ctypes.byref(c3)); c3.leg_kp = 200.0
    lib.slab_ai_step(ctypes.byref(c3), ctypes.byref(s_c), ctypes.byref(cmd_k), ctypes.byref(o_k2))
    assert abs(o_k2.leg_torque[0] - 2.0 * o_k1.leg_torque[0]) < 1e-3


def test_c99_slow_unfold_continuous_somersaults_and_low_impact_vault():
    """Verify slow counterweight unfold, 720-deg continuous somersaults, and hurdle obstacle vault in MuJoCo."""
    lib = _require_c99_lib()

    def _run_c99_scenario(init_mode: SlabMode, goal: PlannerGoal, terrain: TerrainConfig, max_steps: int,
                          vx: float = 0.0, blind: bool = False):
        m, d = load_model(URDF_SPEC, terrain, use_torque_actuators=True)
        h = SimHandles.from_model(m)
        p0 = preset_pose(init_mode, URDF_SPEC)
        kin = planar_kinematics(p0.pitch, p0.q_f, p0.q_b, URDF_SPEC)
        d.qpos[0:3] = [0.0, 0.0, URDF_SPEC.wheel_radius - min(kin["front_axle"][1], kin["back_axle"][1]) + 0.002]
        d.qpos[3:7] = [math.cos(0.5 * p0.pitch), 0.0, math.sin(0.5 * p0.pitch), 0.0]
        d.qpos[h.j_fl], d.qpos[h.j_bl] = p0.q_f, p0.q_b
        mujoco.mj_forward(m, d)

        cc, cp, cs, co = CSlabAiController(), CSlabAiPlanner(), CSlabAiSensors(), CSlabAiOutput()
        lib.slab_ai_init(ctypes.byref(cc)); cc.trim.enable_online_adapt = False
        lib.slab_planner_reset(ctypes.byref(cp), ctypes.byref(cc), int(init_mode))
        lib.slab_planner_set_goal(ctypes.byref(cp), int(goal), float(terrain.step_height), blind)

        sc_tot = nw_tot = 0
        pkf = max_tw = unwrapped = last_p = z_max = max_z_drop = 0.0
        done = False
        from slab_sim.model import read_forward_tof
        for step_i in range(max_steps):
            quat = d.sensordata[h.s_quat]
            p_now, _, _ = quat_to_pitch_roll_yaw(quat)
            unwrapped += wrap_angle(p_now - last_p); last_p = p_now
            fill_c_sensors(cs, d, h)
            tof = read_forward_tof(m, d, h, quat, URDF_SPEC.wheel_radius)
            done = bool(lib.slab_ctrl_tick(ctypes.byref(cc), ctypes.byref(cp), ctypes.byref(cs), vx, 0.0, tof, ctypes.byref(co)))
            ctrl = [float(co.leg_torque[0]), float(co.leg_torque[1]), *(float(w) for w in co.wheel_torque)]
            max_tw = max(max_tw, *(abs(w) for w in ctrl[2:]))
            for _ in range(2):
                d.ctrl[:] = ctrl
                mujoco.mj_step(m, d)
            if step_i >= 30:
                z_now = float(d.qpos[2])
                z_max = max(z_max, z_now)
                max_z_drop = max(max_z_drop, z_max - z_now)
            _, _, sc, nw, f = inspect_contacts(m, d, h.fw_ids, h.bw_ids)
            sc_tot += sc; nw_tot += nw; pkf = max(pkf, f)
            if done and cp.armed_goal < 0:
                break
        return done, sc_tot, nw_tot, pkf, max_tw, float(d.xpos[h.body_id, 0]), float(d.xpos[h.body_id, 2]), math.degrees(unwrapped), max_z_drop

    # 1. Smooth monotone unfold: zero premature lift/pause (z_drop < 1.5cm), in-place, low torque & ground force
    done, sc, _, pkf, max_tw, end_x, _, _, z_drop = _run_c99_scenario(SlabMode.COMPACT, PlannerGoal.QUAD_TALL, TerrainConfig("flat"), 420)
    assert done and sc == 0 and z_drop < 0.015 and abs(end_x) < 0.50 and max_tw < 10.0 and pkf < 220.0

    # 2. Continuous 4x180 = 720-deg somersaults: zero impacts, zero mid-flip stops, low wheel torque
    done, sc, nw, pkf, max_tw, _, _, dp, _ = _run_c99_scenario(SlabMode.QUAD_TALL, PlannerGoal.SOMERSAULT_CONT, TerrainConfig("flat"), 1900)
    assert done and sc == 0 and nw == 0 and abs(dp - 720.0) < 15.0 and max_tw < 15.5 and pkf < 400.0

    # 3a. Upright front-lift obstacle climb (18cm): clears barrier WITHOUT somersaulting
    obs18 = TerrainConfig("obstacle", start_x=2.30, step_height=0.18, obstacle_width=0.15)
    done, sc, nw, pkf, max_tw, end_x, _, dp, _ = _run_c99_scenario(SlabMode.QUAD_TALL, PlannerGoal.VAULT_OBSTACLE, obs18, 1300, vx=0.65, blind=True)
    assert done and sc == 0 and nw == 0 and end_x > 2.80 and abs(dp) < 30.0 and pkf < 500.0

    # 3b. Auto-escalated somersault obstacle vault (22cm, taller than front-lift limit): flips cleanly over
    obs22 = TerrainConfig("obstacle", start_x=2.60, step_height=0.22, obstacle_width=0.15)
    done, sc, nw, pkf, max_tw, end_x, _, dp, _ = _run_c99_scenario(SlabMode.QUAD_TALL, PlannerGoal.VAULT_OBSTACLE, obs22, 1300, vx=0.65, blind=True)
    assert done and sc == 0 and nw == 0 and end_x > 3.00 and dp > 150.0 and pkf < 300.0 and max_tw < 14.0

    # 3c. Upright low-profile front-lift step climb (18cm, no flip) + auto-escalated somersault step climb (24cm)
    step18 = TerrainConfig("step", start_x=2.30, step_height=0.18)
    done, sc, nw, pkf, max_tw, end_x, end_z, dp, _ = _run_c99_scenario(SlabMode.QUAD_TALL, PlannerGoal.CLIMB_STEP, step18, 1300, vx=0.65, blind=True)
    assert done and sc == 0 and nw == 0 and end_x > 2.80 and end_z > 0.52 and abs(dp) < 30.0 and max_tw < 14.0

    step24 = TerrainConfig("step", start_x=2.60, step_height=0.24)
    done, sc, nw, pkf, max_tw, end_x, end_z, dp, _ = _run_c99_scenario(SlabMode.QUAD_TALL, PlannerGoal.CLIMB_STEP, step24, 1350, vx=0.65, blind=True)
    assert done and sc == 0 and nw == 0 and end_x > 3.00 and end_z > 0.58 and dp > 150.0 and pkf < 300.0 and max_tw < 14.0

    # 4. In-place 4->2 stand-up stays within tight room footprint (<0.6 m) with low wheel torque
    done, sc, nw, pkf, max_tw, end_x, _, _, _ = _run_c99_scenario(SlabMode.QUAD_TALL, PlannerGoal.BALANCE_FRONT, TerrainConfig("flat"), 320)
    assert done and sc == 0 and nw == 0 and abs(end_x) < 0.60 and max_tw < 12.0 and pkf < 250.0

    # 4b. Wiggle-free 2->4 lay-down immediately after arm-shifted balance driving (zero step jump/oscillation)
    m, d = load_model(URDF_SPEC, TerrainConfig("flat"), use_torque_actuators=True)
    h = SimHandles.from_model(m)
    pose_bf = standup_reference(1.0, "front", URDF_SPEC)
    kin_bf = planar_kinematics(pose_bf.pitch, pose_bf.q_f, pose_bf.q_b, URDF_SPEC)
    d.qpos[0:3] = [0.0, 0.0, URDF_SPEC.wheel_radius - min(kin_bf["front_axle"][1], kin_bf["back_axle"][1]) + 0.002]
    d.qpos[3:7] = [math.cos(0.5 * pose_bf.pitch), 0.0, math.sin(0.5 * pose_bf.pitch), 0.0]
    d.qpos[h.j_fl], d.qpos[h.j_bl] = pose_bf.q_f, pose_bf.q_b
    mujoco.mj_forward(m, d)
    cc, cp, cs, co = CSlabAiController(), CSlabAiPlanner(), CSlabAiSensors(), CSlabAiOutput()
    lib.slab_ai_init(ctypes.byref(cc)); cc.trim.enable_online_adapt = False
    lib.slab_planner_reset(ctypes.byref(cp), ctypes.byref(cc), int(SlabMode.BALANCE_FRONT))
    cp.balance_arm_offset = -0.55
    for _ in range(150):
        fill_c_sensors(cs, d, h)
        lib.slab_ctrl_tick(ctypes.byref(cc), ctypes.byref(cp), ctypes.byref(cs), 0.45, 0.0, -1.0, ctypes.byref(co))
        for _ in range(2):
            d.ctrl[:] = [co.leg_torque[0], co.leg_torque[1], *co.wheel_torque]; mujoco.mj_step(m, d)
    cp.balance_arm_offset = 0.0
    lib.slab_planner_set_goal(ctypes.byref(cp), int(PlannerGoal.QUAD_TALL), 0.16, False)
    ld_tw = ld_pkf = 0.0; ld_sc = ld_nw = 0; ld_done = False
    for _ in range(340):
        fill_c_sensors(cs, d, h)
        ld_done = bool(lib.slab_ctrl_tick(ctypes.byref(cc), ctypes.byref(cp), ctypes.byref(cs), 0.0, 0.0, -1.0, ctypes.byref(co)))
        ld_tw = max(ld_tw, *(abs(float(w)) for w in co.wheel_torque))
        for _ in range(2):
            d.ctrl[:] = [co.leg_torque[0], co.leg_torque[1], *co.wheel_torque]; mujoco.mj_step(m, d)
        _, _, sc, nw, f = inspect_contacts(m, d, h.fw_ids, h.bw_ids)
        ld_sc += sc; ld_nw += nw; ld_pkf = max(ld_pkf, f)
        if ld_done: break
    assert ld_done and ld_sc == 0 and ld_nw == 0 and ld_tw < 12.5 and ld_pkf < 160.0

    # 5. Rock-solid QUAD_LOW drive: zero vertical wiggle / leg torque saturation
    m, d = load_model(URDF_SPEC, TerrainConfig("flat"), use_torque_actuators=True)
    h = SimHandles.from_model(m)
    p0 = preset_pose(SlabMode.QUAD_LOW, URDF_SPEC)
    kin = planar_kinematics(p0.pitch, p0.q_f, p0.q_b, URDF_SPEC)
    d.qpos[0:3] = [0.0, 0.0, URDF_SPEC.wheel_radius - min(kin["front_axle"][1], kin["back_axle"][1]) + 0.002]
    d.qpos[3:7] = [1.0, 0.0, 0.0, 0.0]
    d.qpos[h.j_fl], d.qpos[h.j_bl] = p0.q_f, p0.q_b
    mujoco.mj_forward(m, d)
    cc, cp, cs, co = CSlabAiController(), CSlabAiPlanner(), CSlabAiSensors(), CSlabAiOutput()
    lib.slab_ai_init(ctypes.byref(cc)); cc.trim.enable_online_adapt = False
    lib.slab_planner_reset(ctypes.byref(cp), ctypes.byref(cc), int(SlabMode.QUAD_LOW))
    zs, max_lt = [], 0.0
    for step in range(200):
        fill_c_sensors(cs, d, h)
        lib.slab_ctrl_tick(ctypes.byref(cc), ctypes.byref(cp), ctypes.byref(cs), 0.55, 0.0, -1.0, ctypes.byref(co))
        ctrl = [float(co.leg_torque[0]), float(co.leg_torque[1]), *(float(w) for w in co.wheel_torque)]
        for _ in range(2):
            d.ctrl[:] = ctrl; mujoco.mj_step(m, d)
        if step >= 60:
            zs.append(float(d.xpos[h.body_id, 2]))
            max_lt = max(max_lt, abs(ctrl[0]), abs(ctrl[1]))
    assert (max(zs) - min(zs)) < 0.005 and max_lt < 30.0
