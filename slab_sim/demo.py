"""Unified 100% C99-in-the-loop showcase demo and sim-to-real online adaptation proof.

Runs the ENTIRE controller stack directly from the compiled ESP32 C99 library (`libslab.so`):
  `slab_planner_step()` (kinematics, equilibrium solver, C^2 quintic primitives, 10-goal planner,
  ToF obstacle/step approach) -> `slab_ai_step()` (13.4k-MAC RMA/DreamWaQ NN + WBC + online trim).
"""

from __future__ import annotations

import argparse
import ctypes
import json
import math
import time
from pathlib import Path
from typing import Any

import imageio.v3 as iio
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import mujoco
import mujoco.viewer
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from slab_ctrl.kinematics import SlabMode, planar_kinematics, preset_pose, quat_to_pitch_roll_yaw, standup_reference, wrap_angle
from slab_ctrl.planner import PlannerGoal
from slab_sim.c_bridge import (
    CSlabAiCommand,
    CSlabAiController,
    CSlabAiOutput,
    CSlabAiPlanner,
    CSlabAiSensors,
    fill_c_sensors,
    load_libslab,
)
from slab_sim.model import (
    DomainRandParams,
    DomainRandomizer,
    SimHandles,
    TerrainConfig,
    inspect_contacts,
    load_model,
    read_forward_tof,
)
from slab_sim.render import VideoRecorder
from slab_sim.robot_params import REAL_HW_SPEC, URDF_SPEC


def _annotate(frame: np.ndarray, title: str, subtitle: str) -> np.ndarray:
    img = Image.fromarray(frame)
    draw = ImageDraw.Draw(img, "RGBA")
    draw.rectangle([(0, 0), (img.width, 42)], fill=(14, 22, 34, 210))
    font = ImageFont.load_default()
    draw.text((10, 6), title, fill=(255, 185, 65, 255), font=font)
    draw.text((10, 23), subtitle, fill=(225, 235, 245, 255), font=font)
    return np.asarray(img)


def _apply_imu_bias(quat: np.ndarray, pitch_bias: float) -> np.ndarray:
    if abs(pitch_bias) < 1e-7:
        return quat
    w1, x1, y1, z1 = (float(quat[i]) for i in range(4))
    w2, y2 = math.cos(0.5 * pitch_bias), math.sin(0.5 * pitch_bias)
    return np.array([w1 * w2 - y1 * y2, x1 * w2 - z1 * y2, w1 * y2 + y1 * w2, z1 * w2 + x1 * y2], dtype=np.float64)


def _spawn_pose(m: mujoco.MjModel, d: mujoco.MjData, h: SimHandles, pitch: float, qf: float, qb: float, spec) -> None:
    kin = planar_kinematics(pitch, qf, qb, spec)
    d.qpos[0:3] = [0.0, 0.0, spec.wheel_radius - min(kin["front_axle"][1], kin["back_axle"][1]) + 0.002]
    d.qpos[3:7] = [math.cos(0.5 * pitch), 0.0, math.sin(0.5 * pitch), 0.0]
    d.qpos[h.j_fl], d.qpos[h.j_bl] = qf, qb
    mujoco.mj_forward(m, d)


def _derate_torque(tau: float, vel: float, vmax: float, lim: float, knee: float) -> float:
    """ODrive back-EMF torque-speed derating (matches SlabEnv._apply_controls)."""
    if vel * tau > 0.0:
        tau *= max(0.0, 1.0 - max(0.0, abs(vel) - knee * vmax) / ((1.0 - knee) * vmax))
    return float(np.clip(tau, -lim, lim))


def _apply_motor_limits(ctrl_vec: list[float], d: mujoco.MjData, h: SimHandles, spec) -> list[float]:
    return [
        _derate_torque(ctrl_vec[0], float(d.qvel[h.v_fl]), spec.leg_max_vel, spec.leg_max_torque, 0.70),
        _derate_torque(ctrl_vec[1], float(d.qvel[h.v_bl]), spec.leg_max_vel, spec.leg_max_torque, 0.70),
        *(_derate_torque(ctrl_vec[2 + i], float(d.qvel[h.v_wheels[i]]), spec.wheel_max_vel, spec.wheel_max_torque, 0.75) for i in range(4)),
    ]


def _obstacle_peak_force(m: mujoco.MjModel, d: mujoco.MjData, obs_gid: int) -> tuple[int, float]:
    """Return (contact_count, peak_normal_force_N) specifically against the obstacle box geom."""
    if obs_gid < 0:
        return 0, 0.0
    cnt, pk = 0, 0.0
    cf = np.zeros(6, dtype=np.float64)
    for i in range(d.ncon):
        con = d.contact[i]
        if int(con.geom1) == obs_gid or int(con.geom2) == obs_gid:
            mujoco.mj_contactForce(m, d, i, cf)
            cnt += 1
            pk = max(pk, abs(float(cf[0])))
    return cnt, pk


def run_unified_c99_demo(
    out_dir: str | Path = "eval_results/demo",
    live_viewer: bool = False,
    step_height: float = 0.18,
    obstacle_width: float = 0.15,
) -> dict[str, Any]:
    """Run one continuous showcase driving ALL 12 capabilities 100% from compiled ESP32 C99."""
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)

    lib = load_libslab(rebuild=True)
    c_ctrl, c_plan = CSlabAiController(), CSlabAiPlanner()
    c_sens, c_cmd, c_out = CSlabAiSensors(), CSlabAiCommand(), CSlabAiOutput()
    lib.slab_ai_init(ctypes.byref(c_ctrl))
    c_ctrl.trim.enable_online_adapt = False

    terrain = TerrainConfig("demo_course", step_height=step_height, obstacle_width=obstacle_width,
                            demo_obstacle_x=10.5, demo_obstacle2_x=16.5, demo_obstacle2_height=0.22,
                            demo_step_x=22.5, demo_step2_x=28.5, demo_step2_height=0.22)
    m, d = load_model(URDF_SPEC, terrain, use_torque_actuators=True)
    h = SimHandles.from_model(m)
    obs_gids = [gid for name in ("demo_obstacle", "demo_obstacle_tall")
                if (gid := mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, name)) >= 0]
    p0 = preset_pose(SlabMode.COMPACT, URDF_SPEC)
    _spawn_pose(m, d, h, p0.pitch, p0.q_f, p0.q_b, URDF_SPEC)
    lib.slab_planner_reset(ctypes.byref(c_plan), ctypes.byref(c_ctrl), int(SlabMode.COMPACT))

    mission = [
        {"id": "1_compact_drive", "label": "1. COMPACT SLAB MODE (4-Wheel Drive)", "goal": PlannerGoal.COMPACT, "vx": 0.55, "hold_s": 1.8},
        {"id": "2_unfold_tall", "label": "2. SMOOTH MONOTONE UNFOLD -> 4-Wheel All-Fours", "goal": PlannerGoal.QUAD_TALL, "vx": 0.0, "hold_s": 1.2},
        {"id": "3_quad_low_drive", "label": "3. 4-Wheel Low / Wide Drive -> All-Fours Hub", "goal": PlannerGoal.QUAD_LOW, "vx": 0.55, "hold_s": 1.8},
        {"id": "4_bal_front_push", "label": "4. 4->2 STAND-UP (Front) + 60N Push Recovery", "goal": PlannerGoal.BALANCE_FRONT, "vx": 0.0, "hold_s": 3.2, "push_at": 1.6, "push_f": 60.0},
        {"id": "5_bal_front_drive", "label": "5. 2-WHEEL UPRIGHT DRIVING + Arm Pose Shift", "goal": PlannerGoal.BALANCE_FRONT, "vx": 0.45, "hold_s": 2.0, "arm_off": -0.55},
        {"id": "6_laydown_front", "label": "6. SMOOTH 2->4 LANDING (Front -> All-Fours)", "goal": PlannerGoal.QUAD_TALL, "vx": 0.0, "hold_s": 1.0},
        {"id": "7_bal_back", "label": "7. 4->2 STAND-UP (Back Wheels) + Balance", "goal": PlannerGoal.BALANCE_BACK, "vx": 0.0, "hold_s": 2.4},
        {"id": "8_laydown_back", "label": "8. SMOOTH 2->4 LANDING (Back -> All-Fours)", "goal": PlannerGoal.QUAD_TALL, "vx": 0.0, "hold_s": 1.0},
        {"id": "9_somersault_cont", "label": "9. SLOW CONTINUOUS 720-DEG SOMERSAULTS (4x180)", "goal": PlannerGoal.SOMERSAULT_CONT, "vx": 0.0, "hold_s": 0.6},
        {"id": "10_front_lift_obs", "label": "10. LOW FRONT-LIFT 18cm OBSTACLE (No Flip)", "goal": PlannerGoal.VAULT_OBSTACLE, "vx": 0.65, "hold_s": 0.8, "blind": True, "h": step_height},
        {"id": "11_somersault_obs", "label": "11. SOMERSAULT VAULT 22cm TALL OBSTACLE", "goal": PlannerGoal.VAULT_OBSTACLE, "vx": 0.65, "hold_s": 0.8, "blind": True, "h": 0.22},
        {"id": "12_front_lift_step", "label": "12. LOW FRONT-LIFT 18cm STEP PLATFORM (No Flip)", "goal": PlannerGoal.CLIMB_STEP, "vx": 0.65, "hold_s": 0.8, "blind": True, "h": step_height},
        {"id": "13_somersault_step", "label": "13. SOMERSAULT CLIMB +22cm TALL STEP (40cm Top)", "goal": PlannerGoal.CLIMB_STEP, "vx": 0.65, "hold_s": 1.2, "blind": True, "h": 0.22},
        {"id": "14_compact_finish", "label": "14. 40cm UPPER PLATEAU -> FOLD TO COMPACT SLAB", "goal": PlannerGoal.COMPACT, "vx": 0.0, "hold_s": 1.8},
    ]

    rec = None if live_viewer else VideoRecorder(m, width=640, height=384, fps=30, azimuth=102, elevation=-16, distance=2.25, lookat_z=0.35)
    viewer = mujoco.viewer.launch_passive(m, d) if live_viewer else None
    if viewer is not None:
        viewer.cam.azimuth, viewer.cam.elevation, viewer.cam.distance = 105, -16, 2.4

    m_idx = m_hold = m_elapsed = total_steps = total_air = total_sc = total_nw = 0
    phase_air = phase_sc = phase_nw = phase_obs_c = 0
    overall_pkf = phase_pkf = phase_obs_pkf = phase_max_tw = phase_max_wv = phase_max_tl = 0.0
    c_time_sum = unwrapped_pitch = last_pitch = phase_p0 = 0.0
    m_started = False
    phase_perrs: list[float] = []
    phase_metrics: list[dict[str, Any]] = []
    storyboard: list[np.ndarray] = []
    captured: set[int] = set()

    try:
        while total_steps < 16000 and m_idx < len(mission):
            t_wall = time.perf_counter()
            cur_m = mission[m_idx]
            if not m_started:
                c_plan.balance_arm_offset = float(cur_m.get("arm_off", 0.0))
                lib.slab_planner_set_goal(ctypes.byref(c_plan), int(cur_m["goal"]), float(cur_m.get("h", step_height)), bool(cur_m.get("blind", False)))
                m_started, m_hold, m_elapsed = True, 0, 0
                phase_air = phase_sc = phase_nw = phase_obs_c = 0
                phase_pkf = phase_obs_pkf = phase_max_tw = phase_max_wv = phase_max_tl = 0.0
                phase_perrs, phase_p0 = [], unwrapped_pitch
                print(f"  [t={total_steps*0.01:5.1f}s] Starting: {cur_m['label']} (x={d.xpos[h.body_id,0]:+.2f}m, z={d.xpos[h.body_id,2]:.2f}m)", flush=True)

            quat = d.sensordata[h.s_quat]
            pitch, _, _ = quat_to_pitch_roll_yaw(quat)
            unwrapped_pitch += wrap_angle(pitch - last_pitch)
            last_pitch = pitch

            # Singularity-free +X heading alignment (works both upright and inverted)
            wq, xq, yq, zq = (float(quat[i]) for i in range(4))
            wz_auto = float(np.clip(-1.5 * math.atan2(-2.0 * (xq * yq - wq * zq), 1.0 - 2.0 * (xq * xq + zq * zq)), -0.6, 0.6))
            tof_d = read_forward_tof(m, d, h, quat, URDF_SPEC.wheel_radius)
            fill_c_sensors(c_sens, d, h)

            # Execute FULL C99 controller stack: planner + RMA/DreamWaQ NN + WBC
            tc0 = time.perf_counter()
            done = bool(lib.slab_planner_step(ctypes.byref(c_plan), ctypes.byref(c_ctrl), ctypes.byref(c_sens),
                                              float(cur_m["vx"]), wz_auto, tof_d, ctypes.byref(c_cmd)))
            lib.slab_ai_step(ctypes.byref(c_ctrl), ctypes.byref(c_sens), ctypes.byref(c_cmd), ctypes.byref(c_out))
            c_time_sum += time.perf_counter() - tc0

            push_active = "push_at" in cur_m and done and int(cur_m["push_at"] * 100) <= m_hold < int(cur_m["push_at"] * 100) + 10
            ctrl_vec = [float(c_out.leg_torque[0]), float(c_out.leg_torque[1]), *(float(w) for w in c_out.wheel_torque)]
            for _ in range(2):
                d.ctrl[:] = _apply_motor_limits(ctrl_vec, d, h, URDF_SPEC)
                d.xfrc_applied[h.body_id, :3] = [cur_m["push_f"], 0.0, 0.0] if push_active else [0.0, 0.0, 0.0]
                mujoco.mj_step(m, d)

            fc, bc, sc, nw, pkf = inspect_contacts(m, d, h.fw_ids, h.bw_ids)
            oc, opkf = 0, 0.0
            for og in obs_gids:
                oci, opi = _obstacle_peak_force(m, d, og)
                oc += oci; opkf = max(opkf, opi)
            if not (fc or bc) and total_steps > 5:
                total_air += 1; phase_air += 1
            total_sc += sc; total_nw += nw; overall_pkf = max(overall_pkf, pkf)
            phase_sc += sc; phase_nw += nw; phase_pkf = max(phase_pkf, pkf)
            phase_obs_c += oc; phase_obs_pkf = max(phase_obs_pkf, opkf)
            phase_max_tl = max(phase_max_tl, abs(ctrl_vec[0]), abs(ctrl_vec[1]))
            phase_max_tw = max(phase_max_tw, *(abs(w) for w in ctrl_vec[2:]))
            phase_max_wv = max(phase_max_wv, *(abs(float(d.qvel[v])) for v in h.v_wheels))
            phase_perrs.append(abs(wrap_angle(pitch - float(c_cmd.cmd_pitch))))

            label = c_plan.phase_label.decode("ascii")
            if rec is not None and total_steps % 3 == 0:
                sub = (f"t={total_steps*0.01:4.1f}s | 100% C99 ESP32 | {label}{' [60N PUSH!]' if push_active else ''} | "
                       f"x={d.xpos[h.body_id,0]:+.2f}m z={d.xpos[h.body_id,2]:.2f}m pitch={math.degrees(pitch):+.0f}deg")
                rec.frames[-1] = _annotate(rec.capture(d, track=True), cur_m["label"], sub)
                g = cur_m["goal"]
                if m_idx not in captured and (
                    (g == PlannerGoal.SOMERSAULT_CONT and abs(unwrapped_pitch - phase_p0) > 1.35)
                    or (g == PlannerGoal.VAULT_OBSTACLE and label in ("front_lift_obs_hurdle", "vault_obstacle_hurdle"))
                    or (g == PlannerGoal.CLIMB_STEP and label in ("front_lift_step_pull", "climb_step_pullup"))
                    or (g not in (PlannerGoal.SOMERSAULT_CONT, PlannerGoal.VAULT_OBSTACLE, PlannerGoal.CLIMB_STEP) and done and m_hold >= int(cur_m["hold_s"] * 50))
                ):
                    storyboard.append(rec.frames[-1].copy()); captured.add(m_idx)

            if viewer is not None:
                if not viewer.is_running():
                    break
                viewer.cam.lookat[:] = [float(d.xpos[h.body_id, 0]), float(d.xpos[h.body_id, 1]), max(0.35, float(d.xpos[h.body_id, 2]))]
                viewer.sync()
                if (rem := 0.01 - (time.perf_counter() - t_wall)) > 0:
                    time.sleep(rem)

            total_steps += 1; m_elapsed += 1
            if done and c_plan.armed_goal < 0:
                m_hold += 1
                if m_hold >= int(cur_m["hold_s"] * 100):
                    if rec is not None and m_idx not in captured:
                        storyboard.append(rec.frames[-1].copy()); captured.add(m_idx)
                    phase_metrics.append({
                        "phase": cur_m["id"], "label": cur_m["label"], "duration_s": round(m_elapsed * 0.01, 2),
                        "mean_pitch_err_deg": round(math.degrees(float(np.mean(phase_perrs))), 2),
                        "airborne_pct": round(100.0 * phase_air / max(1, m_elapsed), 2),
                        "self_contacts": phase_sc, "non_wheel_contacts": phase_nw,
                        "obstacle_contacts": phase_obs_c, "peak_obs_force_N": round(phase_obs_pkf, 1),
                        "peak_force_N": round(phase_pkf, 1),
                        "max_wheel_torque_Nm": round(phase_max_tw, 1),
                        "max_wheel_vel_rads": round(phase_max_wv, 1),
                        "max_leg_torque_Nm": round(phase_max_tl, 1),
                        "end_x": round(float(d.xpos[h.body_id, 0]), 2), "end_z": round(float(d.xpos[h.body_id, 2]), 2),
                        "pitch_delta_deg": round(math.degrees(unwrapped_pitch - phase_p0), 1),
                    })
                    m_idx += 1; m_started = False
    finally:
        if viewer is not None:
            viewer.close()

    mp4_path = None
    if rec is not None:
        mp4_path = rec.save_mp4(out / "slab_full_demo.mp4")
        if storyboard:
            cols = 4
            rows = (len(storyboard) + cols - 1) // cols
            storyboard += [np.zeros_like(storyboard[0])] * (rows * cols - len(storyboard))
            iio.imwrite(str(out / "slab_full_demo_storyboard.png"),
                        np.vstack([np.hstack(storyboard[r * cols : (r + 1) * cols]) for r in range(rows)]))
        rec.close()

    fa_z, ba_z = float(d.site_xpos[h.site_front_axle, 2]), float(d.site_xpos[h.site_back_axle, 2])
    report = {
        "completed_phases": len(phase_metrics), "total_phases": len(mission),
        "all_completed": len(phase_metrics) == len(mission), "total_sim_s": round(total_steps * 0.01, 2),
        "overall_airborne_pct": round(100.0 * total_air / max(1, total_steps), 2),
        "total_self_contacts": total_sc, "total_non_wheel_contacts": total_nw,
        "peak_impact_force_N": round(overall_pkf, 1), "mean_c99_step_us": round(1e6 * c_time_sum / max(1, total_steps), 2),
        "final_x": round(float(d.xpos[h.body_id, 0]), 3), "final_z": round(float(d.xpos[h.body_id, 2]), 3),
        "final_axles_z": [round(fa_z, 3), round(ba_z, 3)],
        "on_upper_step_plateau": (fa_z > step_height + terrain.demo_step2_height + 0.04 and ba_z > step_height + terrain.demo_step2_height + 0.04),
        "mp4_path": str(mp4_path) if mp4_path else None, "phases": phase_metrics,
    }
    (out / "demo_report.json").write_text(json.dumps(report, indent=2))
    return report


def run_sim2real_adaptation_proof(out_dir: str | Path = "eval_results/demo") -> dict[str, Any]:
    """Compare C99 ESP32 controller with online self-tuning OFF vs ON under severe hardware mismatch."""
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    lib = load_libslab(rebuild=False)
    imu_bias = math.radians(4.0)
    dr = DomainRandParams(mass_scale=1.35, com_offset_x=0.035, com_offset_z=-0.015, friction=0.50,
                          leg_torque_scale=0.75, wheel_torque_scale=0.75, imu_pitch_bias=imu_bias, action_delay_steps=1)

    traces: dict[str, dict[str, list[float]]] = {}
    summary: dict[str, Any] = {}
    for adapt_on in (False, True):
        key = "adapt_on" if adapt_on else "adapt_off"
        m, d = load_model(REAL_HW_SPEC, TerrainConfig("flat"), use_torque_actuators=True)
        DomainRandomizer(m).apply(m, dr)
        h = SimHandles.from_model(m)
        pose = standup_reference(1.0, "front", REAL_HW_SPEC)
        _spawn_pose(m, d, h, pose.pitch, pose.q_f, pose.q_b, REAL_HW_SPEC)

        c_ctrl, c_sens, c_out = CSlabAiController(), CSlabAiSensors(), CSlabAiOutput()
        lib.slab_ai_init(ctypes.byref(c_ctrl))
        c_ctrl.trim.enable_online_adapt = adapt_on
        c_cmd = CSlabAiCommand(0.0, 0.0, pose.pitch, 0.0, pose.q_f, pose.q_b, 1.0, 1, False)
        rec = VideoRecorder(m, width=480, height=304, fps=30) if adapt_on else None
        delay_q = [(pose.q_f, pose.q_b, 0.0, 0.0, 0.0, 0.0)]  # 10 ms ESP32->ODrive CAN latency

        ts, vxs, trims, perrs = [], [], [], []
        for step in range(1600):
            fill_c_sensors(c_sens, d, h, quat=_apply_imu_bias(d.sensordata[h.s_quat], imu_bias))
            lib.slab_ai_step(ctypes.byref(c_ctrl), ctypes.byref(c_sens), ctypes.byref(c_cmd), ctypes.byref(c_out))
            delay_q.append((float(c_out.leg_pos_target[0]), float(c_out.leg_pos_target[1]), *(float(w) for w in c_out.wheel_torque)))
            qf_t, qb_t, w0, w1, w2, w3 = delay_q.pop(0)
            for _ in range(2):
                tau_f = float(np.clip(c_ctrl.leg_kp * (qf_t - d.qpos[h.j_fl]) - c_ctrl.leg_kd * d.qvel[h.v_fl], -c_ctrl.leg_max_torque, c_ctrl.leg_max_torque))
                tau_b = float(np.clip(c_ctrl.leg_kp * (qb_t - d.qpos[h.j_bl]) - c_ctrl.leg_kd * d.qvel[h.v_bl], -c_ctrl.leg_max_torque, c_ctrl.leg_max_torque))
                d.ctrl[:] = [tau_f, tau_b, w0, w1, w2, w3]
                d.xfrc_applied[h.body_id, :3] = [35.0, 0.0, 0.0] if 900 <= step < 910 else [0.0, 0.0, 0.0]
                mujoco.mj_step(m, d)

            pitch_true, _, _ = quat_to_pitch_roll_yaw(d.sensordata[h.s_quat])
            ts.append(step * 0.01); vxs.append(float(d.qvel[0]))
            trims.append(math.degrees(float(c_ctrl.trim.pitch_trim)))
            perrs.append(math.degrees(abs(wrap_angle(pitch_true - pose.pitch))))
            if rec is not None and step % 3 == 0:
                rec.frames[-1] = _annotate(
                    rec.capture(d, track=True),
                    f"Sim-to-Real Online Self-Tuning (REAL_HW_SPEC, 25kg, +4deg IMU Bias){' [35N PUSH!]' if 900 <= step < 910 else ''}",
                    f"t={step*0.01:4.1f}s | Learned pitch_trim={trims[-1]:+.2f}deg | drift_v={vxs[-1]:+.2f}m/s",
                )
        if rec is not None:
            rec.save_mp4(out / "slab_sim2real_adapt.mp4"); rec.close()
        traces[key] = {"t": ts, "vx": vxs, "trim_deg": trims}
        summary[key] = {
            "survived_s": round(len(ts) * 0.01, 2), "late_mean_abs_drift_mps": round(float(np.mean(np.abs(vxs[1100:]))), 3),
            "final_learned_pitch_trim_deg": round(trims[-1], 2), "final_learned_wheel_gain": round(float(c_ctrl.trim.wheel_gain), 3),
            "mean_pitch_err_deg": round(float(np.mean(perrs)), 2),
        }

    fig, axes = plt.subplots(2, 1, figsize=(9, 6), sharex=True)
    t_arr = traces["adapt_on"]["t"]
    axes[0].plot(t_arr, traces["adapt_off"]["trim_deg"], "--", color="#888", label="Online Self-Tuning OFF")
    axes[0].plot(t_arr, traces["adapt_on"]["trim_deg"], "-", color="#1f77b4", lw=2.2, label="Online Self-Tuning ON (C99 ESP32)")
    axes[0].axhline(math.degrees(imu_bias), color="#d62728", ls=":", lw=1.6, label="Injected IMU Pitch Bias (+4.0 deg)")
    axes[0].set_ylabel("Learned Pitch Trim (deg)")
    axes[0].set_title("C99 ESP32 Online Self-Tuning (REAL_HW_SPEC, +35% Mass, CoM Shift, +4° IMU Bias, μ=0.5, 10ms CAN Delay)", fontsize=10)
    axes[0].legend(loc="lower right"); axes[0].grid(alpha=0.3)

    axes[1].plot(t_arr, traces["adapt_off"]["vx"], "--", color="#d62728", alpha=0.85, label=f"Adapt OFF (late |v|={summary['adapt_off']['late_mean_abs_drift_mps']:.2f} m/s)")
    axes[1].plot(t_arr, traces["adapt_on"]["vx"], "-", color="#2ca02c", lw=2.0, label=f"Adapt ON  (late |v|={summary['adapt_on']['late_mean_abs_drift_mps']:.2f} m/s)")
    axes[1].axvspan(9.0, 9.1, color="#ff7f0e", alpha=0.35, label="35 N External Push")
    axes[1].axhline(0.0, color="#333", ls=":", lw=1.0)
    axes[1].set_xlabel("Time (s)"); axes[1].set_ylabel("Forward Drift Velocity (m/s)")
    axes[1].legend(loc="upper right"); axes[1].grid(alpha=0.3)
    fig.tight_layout(); fig.savefig(out / "online_adaptation_plot.png", dpi=150); plt.close(fig)
    (out / "sim2real_adapt_report.json").write_text(json.dumps(summary, indent=2))
    return summary


def main() -> None:
    parser = argparse.ArgumentParser(description="SlabRobot unified 100% C99 showcase demo")
    parser.add_argument("--live", action="store_true")
    parser.add_argument("--sim2real-only", action="store_true")
    parser.add_argument("--out-dir", type=str, default="eval_results/demo")
    args = parser.parse_args()

    if not args.sim2real_only:
        print("=== Running Unified 100% C99 ESP32 Showcase Demo ===")
        rep = run_unified_c99_demo(args.out_dir, args.live)
        print(
            f"\nDemo finished: {rep['completed_phases']}/{rep['total_phases']} phases in {rep['total_sim_s']}s | "
            f"airborne={rep['overall_airborne_pct']}% | self_c={rep['total_self_contacts']} | "
            f"non_wheel_c={rep['total_non_wheel_contacts']} | peakF={rep['peak_impact_force_N']}N | "
            f"C99 full tick={rep['mean_c99_step_us']} us | final=({rep['final_x']:+.2f}m, z={rep['final_z']:.2f}m, axles_z={rep['final_axles_z']})"
        )
        for p in rep["phases"]:
            print(
                f"  {p['phase']:20s} | {p['duration_s']:4.1f}s | pitchErr={p['mean_pitch_err_deg']:4.1f}deg | "
                f"air={p['airborne_pct']:4.1f}% | self={p['self_contacts']} nw={p['non_wheel_contacts']} "
                f"peakF={p['peak_force_N']:5.1f}N obsF={p['peak_obs_force_N']:5.1f}N | "
                f"tw={p['max_wheel_torque_Nm']:4.1f}Nm wv={p['max_wheel_vel_rads']:4.1f} | "
                f"dPitch={p['pitch_delta_deg']:+6.1f}deg | end=({p['end_x']:+.2f}, {p['end_z']:.2f})"
            )
    if not args.live:
        print("\n=== Running Sim-to-Real Online Self-Tuning Proof (C99 ESP32) ===")
        print(json.dumps(run_sim2real_adaptation_proof(args.out_dir), indent=2))


if __name__ == "__main__":
    main()
