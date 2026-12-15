"""7-scenario quantitative evaluation & video/filmstrip rendering suite for SlabRobot."""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from typing import Any

import numpy as np
import torch

from slab_ctrl.networks import ArchConfig, SlabAdaptivePolicy
from slab_ctrl.online_adapt import OnlineTrimAdapter
from slab_sim.env import SlabEnv
from slab_sim.model import DomainRandParams, TerrainConfig
from slab_sim.render import VideoRecorder
from slab_sim.robot_params import REAL_HW_SPEC, URDF_SPEC


def load_policy(ckpt_path: str | Path) -> SlabAdaptivePolicy:
    ckpt = torch.load(ckpt_path, map_location="cpu", weights_only=False)
    policy = SlabAdaptivePolicy(ckpt.get("cfg", ArchConfig()))
    policy.load_state_dict(ckpt["model_state_dict"])
    policy.eval()
    return policy


def run_eval_episode(
    policy: SlabAdaptivePolicy,
    name: str,
    task_mode: str,
    terrain: TerrainConfig | None = None,
    dr_params: DomainRandParams | None = None,
    use_real_hw: bool = False,
    enable_online_trim: bool = True,
    seconds: float = 9.0,
    push_at: tuple[int, float] | None = None,
    out_dir: Path | None = None,
    seed: int = 100,
) -> dict[str, Any]:
    spec = REAL_HW_SPEC if use_real_hw else URDF_SPEC
    env = SlabEnv(spec=spec, task_mode=task_mode, terrain=terrain, curriculum_level=1.0, episode_seconds=seconds, seed=seed)
    obs, info = env.reset(seed=seed)
    if dr_params is not None:
        env.dr_params = dr_params
        env.randomizer.apply(env.model, dr_params)
    if push_at is not None:
        env._push_step, env._push_force = push_at[0], np.array([push_at[1], 0.0, 0.0])

    adapter = OnlineTrimAdapter()
    rec = VideoRecorder(env.model, width=480, height=304, fps=30) if out_dir else None
    n_steps = int(round(seconds / spec.control_dt))
    pitch_errs, rolls, vel_errs = [], [], []
    airborne = body_hits = self_c = nw_c = survived = 0
    peak_f, min_p, max_p = 0.0, 1e9, -1e9

    for step in range(n_steps):
        act, _ = policy.act_deterministic(obs, info["history"], z2_sym=bool(info.get("z2_sym", False)))
        obs, _, term, _, info = env.step(act)
        survived += 1

        if enable_online_trim:
            wf = 0.5 * (env.data.qvel[env.v_wheels[0]] + env.data.qvel[env.v_wheels[1]])
            wb = 0.5 * (env.data.qvel[env.v_wheels[2]] + env.data.qvel[env.v_wheels[3]])
            fc_b, bc_b = info["front_contact"] > 0.5, info["back_contact"] > 0.5
            est_vx, w_eff = (
                (wf * spec.wheel_radius, float(act[2])) if (fc_b and not bc_b)
                else ((wb * spec.wheel_radius, float(act[3])) if (bc_b and not fc_b)
                      else (0.5 * (wf + wb) * spec.wheel_radius, float(0.5 * (act[2] + act[3]))))
            )
            ts = adapter.update(
                env.cmd.balance_mode > 0.5 and (fc_b != bc_b), env.cmd.vx, est_vx, w_eff,
                info["pitch_err"], env.cmd.q_f - float(env.data.qpos[env.j_fl]), env.cmd.q_b - float(env.data.qpos[env.j_bl]),
                float(env.data.sensordata[env.s_gyro][1]), env.cmd_pitch_dot_ref,
            )
            env.online_pitch_trim, env.online_wheel_gain = ts.pitch_trim, ts.wheel_gain

        pitch_errs.append(info["pitch_err"]); rolls.append(info["roll"]); vel_errs.append(abs(info["v_fwd"] - env.cmd.vx))
        airborne += int(info["airborne"] > 0.5); body_hits += int(info["body_contact"] > 0.5)
        self_c += int(info["self_contacts"]); nw_c += int(info["non_wheel_contacts"])
        peak_f = max(peak_f, float(info["peak_force_N"]))
        min_p, max_p = min(min_p, env.unwrapped_pitch), max(max_p, env.unwrapped_pitch)
        if rec is not None and step % 3 == 0:
            rec.capture(env.data, track=True)
        if term:
            break

    if rec is not None and out_dir is not None:
        rec.save_mp4(out_dir / f"{name}.mp4")
        rec.save_filmstrip(out_dir / f"{name}_filmstrip.png", num_frames=8, cols=4)
        rec.close()

    return {
        "name": name, "task": task_mode, "survived_s": round(survived * spec.control_dt, 2), "target_s": seconds,
        "survived_full": survived == n_steps,
        "mean_pitch_err_deg": round(math.degrees(float(np.mean(pitch_errs))), 2),
        "max_roll_deg": round(math.degrees(float(np.max(rolls))), 2),
        "mean_vel_err_mps": round(float(np.mean(vel_errs)), 3),
        "airborne_pct": round(100.0 * airborne / max(1, survived), 2),
        "body_contact_pct": round(100.0 * body_hits / max(1, survived), 2),
        "self_contacts": self_c, "non_wheel_contacts": nw_c, "peak_force_N": round(peak_f, 1),
        "pitch_span_deg": round(math.degrees(max_p - min_p), 1),
        "final_body_x": round(float(env.data.xpos[env.body_id, 0]), 3),
        "final_body_z": round(float(env.data.xpos[env.body_id, 2]), 3),
        "final_axles_x": [round(float(env.data.site_xpos[env.site_front_axle, 0]), 3), round(float(env.data.site_xpos[env.site_back_axle, 0]), 3)],
        "final_axles_z": [round(float(env.data.site_xpos[env.site_front_axle, 2]), 3), round(float(env.data.site_xpos[env.site_back_axle, 2]), 3)],
        "learned_pitch_trim_deg": round(math.degrees(adapter.state.pitch_trim), 2),
        "learned_wheel_gain": round(adapter.state.wheel_gain, 3),
    }


def evaluate_all(ckpt_path: str | Path, out_dir: str | Path = "eval_results") -> list[dict[str, Any]]:
    policy = load_policy(ckpt_path)
    out = Path(out_dir); out.mkdir(parents=True, exist_ok=True)
    stress_dr = DomainRandParams(mass_scale=1.35, com_offset_x=0.04, com_offset_z=0.02, friction=0.45,
                                 leg_torque_scale=0.72, wheel_torque_scale=0.72, imu_pitch_bias=math.radians(3.5), action_delay_steps=2)
    scenarios = [
        ("01_config_transforms", "transform", TerrainConfig("flat"), None, False, False, 8.0, None, 101),
        ("02_upright_balance_push", "balance", TerrainConfig("flat"), None, False, False, 8.0, (250, 60.0), 102),
        ("03_transition_4_to_2_to_4", "transition", TerrainConfig("flat"), None, False, False, 9.0, None, 103),
        ("04_somersault_flat_360", "somersault_flat", TerrainConfig("flat"), None, False, False, 9.5, None, 104),
        ("05_somersault_obstacle_18cm", "obstacle", TerrainConfig("obstacle", start_x=2.20, step_height=0.18, obstacle_width=0.15), None, False, False, 10.5, None, 105),
        ("06_somersault_step_18cm", "step", TerrainConfig("step", start_x=2.10, step_height=0.18), None, False, False, 10.5, None, 106),
        ("07_sim2real_stress_adapted", "balance", TerrainConfig("flat"), stress_dr, True, True, 10.0, (400, 50.0), 102),
    ]
    results = []
    for name, task, terr, dr, real_hw, adapt, secs, push, sd in scenarios:
        res = run_eval_episode(policy, name, task, terr, dr, real_hw, adapt, secs, push, out, sd)
        results.append(res)
        print(
            f"{name:28s} | surv={res['survived_s']:4.1f}/{res['target_s']:4.1f}s | "
            f"pitchErr={res['mean_pitch_err_deg']:5.1f}deg | rollMax={res['max_roll_deg']:4.1f}deg | "
            f"air={res['airborne_pct']:4.1f}% | self={res['self_contacts']} nw={res['non_wheel_contacts']} "
            f"peakF={res['peak_force_N']:5.1f}N | span={res['pitch_span_deg']:5.1f}deg | "
            f"x={res['final_body_x']:+.2f}m z={res['final_body_z']:.2f}m"
        )
    (out / "summary.json").write_text(json.dumps(results, indent=2))
    return results


def main() -> None:
    parser = argparse.ArgumentParser(description="Evaluate SlabRobot adaptive policy across all 7 scenarios")
    parser.add_argument("--ckpt", type=str, required=True)
    parser.add_argument("--out-dir", type=str, default="eval_results")
    args = parser.parse_args()
    evaluate_all(args.ckpt, args.out_dir)


if __name__ == "__main__":
    main()
