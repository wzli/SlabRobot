"""Multi-process Asymmetric PPO + DreamWaQ/RMA trainer for SlabRobot."""

from __future__ import annotations

import argparse
import multiprocessing as mp
import time
from pathlib import Path
from typing import Any

import numpy as np
import torch
import torch.nn as nn

from slab_ctrl.networks import ArchConfig, SlabAdaptivePolicy
from slab_sim.env import ACT_DIM, AUX_TARGET_DIM, CRITIC_OBS_DIM, HIST_LEN, OBS_DIM, PROPRIO_DIM, SlabEnv

HIST_FLAT_DIM = HIST_LEN * PROPRIO_DIM


def _worker_loop(conn: mp.connection.Connection, worker_id: int, seed: int, task_mode: str) -> None:
    torch.set_num_threads(1)
    env = SlabEnv(task_mode=task_mode, seed=seed + worker_id * 1009)
    obs, info = env.reset()
    ep_ret, ep_len = 0.0, 0
    while True:
        cmd, payload = conn.recv()
        if cmd == "reset":
            obs, info = env.reset(); ep_ret, ep_len = 0.0, 0
            conn.send((obs, info["history"], info["critic_obs"], info["aux_target"]))
        elif cmd == "step":
            obs, rew, term, trunc, info = env.step(payload)
            ep_ret += rew; ep_len += 1; done = term or trunc; summary = None
            if done:
                summary = {"task": info["task"], "return": ep_ret, "len": ep_len, "airborne_frac": env.airborne_steps / max(1, ep_len)}
                obs, info = env.reset(); ep_ret, ep_len = 0.0, 0
            conn.send((obs, info["history"], info["critic_obs"], info["aux_target"], rew, done, summary))
        elif cmd == "set_curriculum":
            env.set_curriculum(*payload); conn.send(True)
        elif cmd == "close":
            conn.close(); break


class SubprocSlabVecEnv:
    """Fork-based vectorized MuJoCo environment pool."""

    def __init__(self, num_envs: int, seed: int = 42, task_mode: str = "multi"):
        ctx = mp.get_context("fork")
        self.conns, self.procs = [], []
        for i in range(num_envs):
            p_conn, c_conn = ctx.Pipe()
            proc = ctx.Process(target=_worker_loop, args=(c_conn, i, seed, task_mode), daemon=True)
            proc.start(); c_conn.close()
            self.conns.append(p_conn); self.procs.append(proc)

    def reset(self) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        for c in self.conns: c.send(("reset", None))
        res = [c.recv() for c in self.conns]
        return tuple(np.stack([r[i] for r in res]) for i in range(4))  # type: ignore[return-value]

    def step(self, actions: np.ndarray):
        for c, a in zip(self.conns, actions): c.send(("step", a))
        res = [c.recv() for c in self.conns]
        return (
            *(np.stack([r[i] for r in res]) for i in range(4)),
            np.array([r[4] for r in res], dtype=np.float32),
            np.array([r[5] for r in res], dtype=np.float32),
            [r[6] for r in res if r[6] is not None],
        )

    def set_curriculum(self, dr_strength: float, curriculum_level: float) -> None:
        for c in self.conns: c.send(("set_curriculum", (dr_strength, curriculum_level)))
        for c in self.conns: c.recv()

    def close(self) -> None:
        for c in self.conns:
            try: c.send(("close", None))
            except Exception: pass
        for p in self.procs: p.join(timeout=2.0)


def train(
    total_steps: int = 8_000_000, num_envs: int = 12, rollout_steps: int = 512,
    epochs: int = 5, minibatch_size: int = 512, lr: float = 3e-4, gamma: float = 0.992,
    gae_lambda: float = 0.95, clip_coef: float = 0.2, ent_coef: float = 0.004,
    vf_coef: float = 0.5, aux_coef: float = 0.35, seed: int = 42,
    save_dir: str = "checkpoints", resume_path: str | None = None, task_mode: str = "multi",
) -> Path:
    """Train SlabAdaptivePolicy with Asymmetric PPO + RMA/DreamWaQ adaptation curriculum."""
    torch.manual_seed(seed); np.random.seed(seed); torch.set_num_threads(4)
    out_dir = Path(save_dir); out_dir.mkdir(parents=True, exist_ok=True)
    cfg = ArchConfig()
    policy = SlabAdaptivePolicy(cfg)
    if resume_path:
        policy.load_state_dict(torch.load(resume_path, map_location="cpu", weights_only=False)["model_state_dict"])
        print(f"Resumed weights from {resume_path}")
    print("ESP32 deployment footprint:", policy.esp32_stats())

    optimizer = torch.optim.AdamW(policy.parameters(), lr=lr, eps=1e-5, weight_decay=1e-4)
    vec_env = SubprocSlabVecEnv(num_envs, seed, task_mode)
    batch_size = num_envs * rollout_steps
    num_updates = max(1, total_steps // batch_size)

    b_obs = torch.zeros((rollout_steps, num_envs, OBS_DIM))
    b_hist = torch.zeros((rollout_steps, num_envs, HIST_FLAT_DIM))
    b_cobs = torch.zeros((rollout_steps, num_envs, CRITIC_OBS_DIM))
    b_aux = torch.zeros((rollout_steps, num_envs, AUX_TARGET_DIM))
    b_act = torch.zeros((rollout_steps, num_envs, ACT_DIM))
    b_logp, b_rew, b_done, b_val = (torch.zeros((rollout_steps, num_envs)) for _ in range(4))

    obs, hist, cobs, aux = vec_env.reset()
    global_step, t_start, best_score = 0, time.perf_counter(), -1e9
    recent: dict[str, list[dict[str, Any]]] = {}
    best_path, latest_path = out_dir / "slab_policy_best.pt", out_dir / "slab_policy_latest.pt"
    tags = {"transform": "xfrm", "balance": "bal", "transition": "trns", "somersault_flat": "flip", "step": "step", "obstacle": "obst"}

    try:
        for upd in range(1, num_updates + 1):
            frac = (upd - 1) / max(1, num_updates - 1)
            for pg in optimizer.param_groups:
                pg["lr"] = lr * (0.1 + 0.45 * (1.0 + np.cos(np.pi * frac)))

            base_dr, base_lvl = (0.35, 0.55) if resume_path else (0.0, 0.0)
            if frac < 0.20:
                dr_s = base_dr + (max(0.25, base_dr) - base_dr) * (frac / 0.20)
                lvl = base_lvl + (max(0.65, base_lvl) - base_lvl) * (frac / 0.20)
            elif frac < 0.70:
                p = (frac - 0.20) / 0.50
                dr_s = max(0.25, base_dr) + (1.0 - max(0.25, base_dr)) * p
                lvl = max(0.65, base_lvl) + (1.0 - max(0.65, base_lvl)) * p
            else:
                dr_s = lvl = 1.0
            vec_env.set_curriculum(dr_s, lvl)

            torch.set_num_threads(1); policy.eval()
            for t in range(rollout_steps):
                b_obs[t], b_hist[t], b_cobs[t], b_aux[t] = map(torch.from_numpy, (obs, hist, cobs, aux))
                with torch.no_grad():
                    act_t, b_logp[t], _, b_val[t], _ = policy.get_action_and_value(b_obs[t], b_hist[t], b_cobs[t])
                b_act[t] = act_t
                obs, hist, cobs, aux, rew, done, sums = vec_env.step(act_t.numpy())
                b_rew[t], b_done[t] = torch.from_numpy(rew), torch.from_numpy(done)
                global_step += num_envs
                for s in sums:
                    buf = recent.setdefault(s["task"], [])
                    buf.append(s)
                    if len(buf) > 40: buf.pop(0)

            # GAE advantage calculation
            with torch.no_grad():
                next_val = policy.forward_value(torch.from_numpy(cobs))
            adv, last_gae = torch.zeros_like(b_rew), torch.zeros(num_envs)
            for t in reversed(range(rollout_steps)):
                nt = 1.0 - b_done[t]
                delta = b_rew[t] + gamma * (next_val if t == rollout_steps - 1 else b_val[t + 1]) * nt - b_val[t]
                last_gae = delta + gamma * gae_lambda * nt * last_gae
                adv[t] = last_gae
            f_obs, f_hist, f_cobs, f_aux, f_act = b_obs.reshape(-1, OBS_DIM), b_hist.reshape(-1, HIST_FLAT_DIM), b_cobs.reshape(-1, CRITIC_OBS_DIM), b_aux.reshape(-1, AUX_TARGET_DIM), b_act.reshape(-1, ACT_DIM)
            f_logp, f_adv, f_ret = b_logp.reshape(-1), adv.reshape(-1), (adv + b_val).reshape(-1)

            torch.set_num_threads(4); policy.train()
            inds, aux_losses = np.arange(batch_size), []
            for _ in range(epochs):
                np.random.shuffle(inds)
                for start in range(0, batch_size, minibatch_size):
                    mb = inds[start : start + minibatch_size]
                    _, new_logp, ent, new_val, aux_pred = policy.get_action_and_value(f_obs[mb], f_hist[mb], f_cobs[mb], f_act[mb])
                    ratio = torch.exp(new_logp - f_logp[mb])
                    mb_adv = (f_adv[mb] - f_adv[mb].mean()) / (f_adv[mb].std() + 1e-8)
                    pg_loss = torch.max(-mb_adv * ratio, -mb_adv * torch.clamp(ratio, 1.0 - clip_coef, 1.0 + clip_coef)).mean()
                    vf_loss = 0.5 * ((new_val - f_ret[mb]) ** 2).mean()
                    aux_loss = ((aux_pred - f_aux[mb]) ** 2).mean()
                    loss = pg_loss + vf_coef * vf_loss + aux_coef * aux_loss - ent_coef * ent.mean()
                    optimizer.zero_grad(); loss.backward()
                    nn.utils.clip_grad_norm_(policy.parameters(), 0.7)
                    optimizer.step(); aux_losses.append(float(aux_loss.item()))

            if upd % 10 == 0 or upd == num_updates:
                sps = global_step / max(1e-6, time.perf_counter() - t_start)
                task_strs, all_rets = [], []
                for tk in sorted(recent):
                    items = recent[tk]
                    mr = float(np.mean([x["return"] for x in items]))
                    all_rets.append(mr)
                    task_strs.append(f"{tags.get(tk, tk[:4])}:{mr:5.0f}(L{np.mean([x['len'] for x in items]):3.0f},a{np.mean([x['airborne_frac'] for x in items])*100:2.0f}%)")
                mean_ret = float(np.mean(all_rets)) if all_rets else 0.0
                print(f"[Upd {upd:4d}/{num_updates} | {global_step/1e6:5.2f}M | {sps:6.0f} sps | DR={dr_s:.2f} | aux={np.mean(aux_losses):.3f} | std={torch.exp(policy.log_std).mean():.2f}] " + " ".join(task_strs), flush=True)
                ckpt_data = {"model_state_dict": policy.state_dict(), "cfg": cfg, "global_step": global_step, "mean_return": mean_ret}
                torch.save(ckpt_data, latest_path)
                if mean_ret > best_score and (frac > 0.55 or upd == num_updates):
                    best_score = mean_ret; torch.save(ckpt_data, best_path)
    finally:
        vec_env.close()

    if not best_path.exists():
        torch.save({"model_state_dict": policy.state_dict(), "cfg": cfg, "global_step": global_step}, best_path)
    print(f"Training complete! Best checkpoint: {best_path}")
    return best_path


def main() -> None:
    parser = argparse.ArgumentParser(description="Train SlabRobot adaptive ESP32 RL policy")
    parser.add_argument("--steps", type=int, default=8_000_000)
    parser.add_argument("--num-envs", type=int, default=12)
    parser.add_argument("--rollout-steps", type=int, default=512)
    parser.add_argument("--lr", type=float, default=3e-4)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--save-dir", type=str, default="checkpoints")
    parser.add_argument("--resume", type=str, default=None)
    parser.add_argument("--task-mode", type=str, default="multi")
    a = parser.parse_args()
    train(total_steps=a.steps, num_envs=a.num_envs, rollout_steps=a.rollout_steps, lr=a.lr,
          seed=a.seed, save_dir=a.save_dir, resume_path=a.resume, task_mode=a.task_mode)


if __name__ == "__main__":
    main()
