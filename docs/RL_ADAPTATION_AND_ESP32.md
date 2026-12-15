# RL Training, Online Adaptation & ESP32 Deployment

This document explains how the neural residual policy is structured and trained, how dual-timescale sim-to-real adaptation works, and how to integrate and tune `libslab` on real ESP32 hardware.

---

## 1. Observation, History & Action Layout

Every index below matches `slab_sim/env.py` and `libslab/src/slab_ai_ctrl.c` identically.

### 16D Proprioception Frame (`proprio[16]`)
| Index | Signal | Scaling |
| --- | --- | --- |
| `0..2` | Body-frame projected gravity $\mathbf{g}_b = [g_x, g_y, g_z]$ (after `pitch_trim` rotation) | unit vector |
| `3..5` | Body-frame IMU angular velocity $[\omega_x, \omega_y, \omega_z]$ | `× 0.25` |
| `6..7` | Leg joint positions $[q_f, q_b]$ | `/ pi` |
| `8..9` | Leg joint velocities $[\dot{q}_f, \dot{q}_b]$ | `/ 6.0` |
| `10..11` | Average front/back wheel speeds $[w_f, w_b]$ | `/ 25.0` |
| `12..15` | Previous raw NN action `prev_action[0..3]` | `[-1, 1]` |

### 128D Strided History Window (`history[128]`)
- Stored in a 16-slot ring buffer (`SLAB_AI_HIST_RING = 16`, updated at 100 Hz).
- Sampled at **stride 2** (`20 ms` spacing) for **8 frames** (`8 × 16 = 128` floats), giving a **`160 ms` receptive field** (newest frame first) with half the MAC cost of a dense 16-frame buffer.

### 24D Actor Observation (`obs[24]`)
| Index | Signal | Scaling / Notes |
| --- | --- | --- |
| `0..15` | Current `proprio[0..15]` | see above |
| `16` | `clip(cmd_vx / 2.0, -1.5, 1.5)` | desired forward velocity |
| `17..18` | `sin(cmd_pitch)`, `cos(cmd_pitch)` | singularity-free $S^1$ target pitch |
| `19..20` | `sin(pitch - cmd_pitch)`, `cos(pitch - cmd_pitch)` | singularity-free $S^1$ pitch error |
| `21..22` | `cmd_qf / pi`, `cmd_qb / pi` | commanded leg angles |
| `23` | `balance_mode` | `0.0` (4W) to `1.0` (2W) |

### 4D Residual Action (`act[4] in [-1, 1]`)
- `act[0], act[1]`: front/back leg angle residuals (`× 0.25 rad` after LPF $\alpha = 0.35$).
- `act[2], act[3]`: front/back wheel torque residuals (`× 6.0 * (0.25 + 0.75 * balance_mode) Nm` after LPF $\alpha = 0.85$).

---

## 2. RMA / DreamWaQ Network Architecture & ESP32 Footprint

Defined in `slab_ctrl/networks.py` and exported by `slab_ctrl/export_c.py` into `libslab/include/slab_nn_weights.h`:

### Deployed on ESP32 (`slab_ai_infer_raw`)
| Sub-network | Layers | Activations | Params | MACs |
| --- | --- | --- | --- | --- |
| **History Encoder** | `128 -> 48 -> 16 -> 8` | `ELU, ELU, tanh` | `7,112` | `7,040` |
| **Residual Actor** | `(24 + 8) -> 64 -> 64 -> 4` | `ELU, ELU, tanh` | `6,532` | `6,400` |
| **Total Deployed** | 6 dense layers (`float32`) | zero heap | **`13,644`** | **`13,440`** |

- **Flash**: `53.3 KB` (`static const float` in `.rodata`).
- **SRAM**: `2.12 KB` (ring buffer + stack activations).
- **Runtime**: **`~0.84 ms/tick`** at conservative 16 MMAC/s on a 240 MHz ESP32 FPU (8.4% of a 10 ms tick; `~20.9 µs` total planner + NN + WBC on desktop CPU).
- `slab-export-c` automatically compiles `libslab.so` and asserts `< 1e-5` max absolute error between PyTorch and C99 on random inputs.

### Training-Only Heads (Discarded at Export)
- **Auxiliary Dynamics Head (`8 -> 12`)**: regresses the latent `z[8]` onto the 12D ground-truth vector `[linvel_x / 2.5, front_contact, back_contact, dr_params(9)]` via MSE (`aux_coef = 0.35`), forcing the history encoder to implicitly identify velocity, wheel ground contact, mass, CoM shift, friction, torque scale, damping, IMU bias, and CAN latency directly from proprioception (RMA / DreamWaQ paradigm).
- **Privileged Critic (`42 -> 256 -> 256 -> 1`)**: sees `obs[24]` plus 18D privileged simulator state (true body linear velocity, body/axle heights, wheel/body contacts, and all 9 domain-randomization parameters) for low-variance GAE advantage estimates.

---

## 3. Asymmetric PPO Training & Curriculum (`slab_ctrl/train.py`, `slab_sim/env.py`)

### Multi-Task Distribution (`task_mode="multi"`)
Each episode samples one of 6 tasks:
- `balance` (22%), `transition` (18%), `somersault_flat` (18%), `step` (15%), `obstacle` (15%), `transform` (12%).

### Reward Structure (`SlabEnv._compute_reward`)
- **Tracking**: exponential pitch tracking (`4.2 exp(-7 e_p^2)`), roll stability (`0.6 exp(-10 roll^2)`), leg pose tracking, velocity tracking (`2.6 exp(-3.5 e_v^2)`), and sign-invariant yaw rate tracking.
- **2-Wheel Balance Integrity**: bonus (`+2.6`) for genuine single-axle contact (`fc != bc`) and lifted upper axle (`z > 0.45 m`), penalty (`-2.8`) for cheating on all 4 wheels during `balance_mode > 0.75`.
- **Terrain Progress**: forward progress reward (`+8.0 Δx_max`) and upper-plateau axle height bonus on `step` / `obstacle`.
- **Smoothness & Non-Jumping**: heavy penalty (`-5.5/tick`) for going airborne (`!fc && !bc`), body/self-collision penalties (`-2.5`), action smoothness, torque L2, and leg velocity damping.

### Curriculum & Domain Randomization (`DomainRandomizer` in `slab_sim/model.py`)
`dr_strength` and `curriculum_level` ramp from `0 -> 1` over the first 70% of updates (cosine LR decay `3e-4 -> 3e-5`). At `dr_strength = 1.0`, each episode randomizes:

| Parameter | Range at `strength = 1.0` |
| --- | --- |
| Total mass & inertia scale | `[0.70, 1.35]×` |
| Body CoM offset `(x, z)` | `±4 cm` X, `±3 cm` Z |
| Tire/ground friction `μ` | `[0.40, 1.50]` |
| Leg & wheel torque scale | `[0.70, 1.25]×` |
| Joint damping scale | `[0.50, 1.80]×` |
| Static IMU pitch / roll bias | `±3.15°` / `±2.0°` |
| Control latency (CAN delay) | `0–20 ms` (0–2 ticks) |
| External push impulses | `25–65 N` for `100 ms` |

To retrain and re-export weights:
```bash
.venv/bin/slab-train --steps 4000000 --num-envs 12 --resume checkpoints/slab_policy_best.pt --save-dir checkpoints/finetune
.venv/bin/slab-export-c --ckpt checkpoints/finetune/slab_policy_best.pt
.venv/bin/pytest -v
```

---

## 4. Dual-Timescale Sim-to-Real Adaptation

Hardware reality differs from simulation on **two timescales**, handled by two orthogonal mechanisms:

1. **Fast Adaptation (`< 0.2 s`, RMA/DreamWaQ Encoder `z[8]`)**:
   - Reacts within a few ticks to sudden pushes, floor friction drops, and dynamic mass/inertia mismatch by updating the 8D latent vector from the 160 ms proprioceptive history.
2. **Slow Online Self-Tuning (`1–15 s`, `SlabOnlineTrim` in `slab_ai_ctrl.c:452-474`)**:
   - Identifies **persistent static calibration errors** that would otherwise force the robot to drift endlessly while upright (e.g., an IMU mounted 3–4° crooked, a shifted battery pack, or sagging wheel torque):
   - **Quasi-static freeze gate**: only updates when `|cmd_pitch_dot| < 0.10`, `|cmd_vx| < 0.30`, `|gyro_y| < 0.45`, and `|pitch_err| < 0.22` — completely frozen during flips, vaults, and fast driving so dynamic transients never corrupt calibration.
   - **`pitch_trim` (`±10°` bound)**: integrates low-pass filtered velocity drift (`vel_lpf`, $\alpha = 0.05$) outside a **±0.05 m/s Lyapunov deadzone**:
     $$\text{pitch\_trim} \leftarrow \operatorname{clip}\!\left(\text{pitch\_trim} - 0.045 \cdot \text{deadzone}(\text{vel\_lpf}, 0.05)\cdot \Delta t,\; -0.175,\; +0.175\right)$$
     Rotates perceived $\mathbf{g}_b$ by $-\text{pitch\_trim}$ before feeding both the NN and WBC. In `slab-demo` under `REAL_HW_SPEC` + `+35%` mass (~25 kg) + `+3.5 cm` CoM shift + `+4°` IMU bias + `μ = 0.50` + `75%` torque + `10 ms` delay + `35 N` push, this cuts steady-state drift **4.5×** (`0.281 -> 0.063 m/s`).
   - **`wheel_gain` (`[0.75, 1.40]` bound)**: slowly increases wheel torque scale if persistent pitch error (`> 0.04 rad`) coexists with significant wheel effort (`> 15%`), compensating for battery sag or weak motor calibration.
   - **`leg_trim_f / leg_trim_b` (`±0.18 rad` bound)**: during stationary 4-wheel stance (away from the `-pi` stop), integrates steady leg position droop under gravity.
   - **ESP32 NVS persistence**: `ctrl.trim` is a plain POD struct (`25 bytes`) that can be read/written directly to ESP32 NVS flash (`nvs_set_blob` / `nvs_get_blob`) so calibration persists across reboots.

---

## 5. ESP32 Firmware Integration & First-Bringup Guide

### Minimal `main.c` Integration Sketch
`firmware/esp32_app/components/libslab/CMakeLists.txt` already compiles `slab_ai_ctrl.c` automatically.

```c
#include "slab_ai_ctrl.h"

static SlabAiController ai_ctrl;
static SlabAiPlanner ai_planner;

void control_init(void) {
    slab_ai_init_real_hw(&ai_ctrl);
    // Optional: restore ai_ctrl.trim from ESP32 NVS flash here
    slab_planner_reset(&ai_planner, &ai_ctrl, SLAB_AI_MODE_COMPACT);
}

// Run at 100 Hz on Core 1 (same task that reads MPU6050 + ODrive CAN)
void control_tick_100hz(const SlabAiSensors* sens, float vx_cmd, float wz_cmd, float tof_m) {
    SlabAiOutput out;
    slab_ctrl_tick(&ai_ctrl, &ai_planner, sens, vx_cmd, wz_cmd, tof_m, &out);

    // Send to ODrive CAN:
    //   Legs:   ODRIVE_CMD_SET_INPUT_POS    <- out.leg_pos_target[0..1] (with 26:1 gear & sign map)
    //   Wheels: ODRIVE_CMD_SET_INPUT_TORQUE <- out.wheel_torque[0..3]   (with left/right sign map)
}
```

### Pre-Power-On Sign Verification Checklist (Wheels Off Ground!)
Before letting the robot stand on its own wheels, verify every sign in `SlabAiSensors` and `SlabAiOutput` on a stand:
1. **Pitch sign**: tilt the nose (`+X`) **down** → `atan2(g_b[0], -g_b[2])` must become **positive** (`> 0`) and `gyro[1]` must be **positive** while tilting down.
2. **Leg angle sign**: move `front_leg` straight **down** (`-Z`) → `q_f` must read **`-pi/2`** (`-1.57 rad`); move `back_leg` straight **down** → `q_b` must read **`+pi/2`** (`+1.57 rad`); fold both flat into slab → both read **`-pi`**.
3. **Wheel sign**: spin any wheel in the direction that would roll the upright robot **forward (`+X`)** → `w_fl/fr/bl/br` must all read **positive**, and a positive `out.wheel_torque[i]` must push in that same forward direction.
4. **Yaw sign**: rotate the upright chassis **CCW (left)** when viewed from above → `gyro[2]` must be **positive**; commanding `wz_cmd > 0` must push right wheels forward (`+`) and left wheels backward (`-`).

### Hardware Tuning Cookbook
Every gain and physical constant lives right on `SlabAiController` (mutable at runtime without recompiling):

| Symptom on Real Hardware | What to Check / Adjust |
| --- | --- |
| Robot slowly drifts forward/backward while balancing upright | Enable `ai_ctrl.trim.enable_online_adapt = true` and let it hold upright for ~10 s so `pitch_trim` converges; verify actual `leg_com_x` / `total_mass` in `slab_ai_init_real_hw()`. |
| Upright pitch oscillates rapidly (chatter) | Reduce ODrive wheel current/velocity loop latency, verify `gyro[1]` sign & noise, or lower `kp_pitch` (`42.0`) / raise `kd_pitch` (`7.5`) in `slab_ai_step()`. |
| Legs feel soft or overshoot on ODrive position mode | Tune ODrive's onboard `pos_gain` / `vel_gain` (equivalent to `ctrl->leg_kp = 175`, `ctrl->leg_kd = 17` at the 26:1 output shaft). |
| Leg hits `-pi` stop hard during fold | Verify `min_leg_pos` homing offset matches the mechanical bumper; `slab_ai_step()` automatically zeros NN residuals and applies `-0.25 rad` preload when `cmd_qf <= min_leg_pos + 0.02`. |
| Want to disable NN residual during initial bench test | Multiply `act_cmd[0..3]` by `0` temporarily — the analytical WBC + planner backbone runs standalone and lets you verify pure mechanics first before enabling the residual NN. |
| Obstacle vault or step climb lands slightly short/long | Adjust ToF `standoff` (`1.88f` vault / `1.86f` climb in `slab_planner_step()`) in `±0.04 m` increments on your actual floor friction `μ`. |
