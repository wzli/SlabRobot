# Slab Robot

Transforming 4-wheel / 2-wheel self-balancing robot with modern MuJoCo simulation (real self-collision & CAD-accurate symmetric folding), Residual Adaptive Reinforcement Learning (Asymmetric PPO + RMA/DreamWaQ), dual-timescale online self-tuning, and a **100% standalone zero-heap C99 ESP32 controller**.

## Mechanical Design
<img src="images/prototype.png" width="50%"/>

[OnShape CAD Document](https://cad.onshape.com/documents/01b7bf47ac0296002ad3efc0/w/656ec7f127d0c64f6943908d/e/5454fd1cd4994d1435836e10)

## Documentation

Detailed technical guides for analyzing, modifying, and deploying the system:
- **[Architecture & Simulation Reference](docs/ARCHITECTURE.md)** — end-to-end 100 Hz dataflow, file map, REP-103 coordinate & sign conventions, `URDF_SPEC` vs. `REAL_HW_SPEC`, MuJoCo self-collision bitmasks, ODrive back-EMF model, and ToF sensing.
- **[Control, Kinematics & Motion Primitives](docs/CONTROL_AND_KINEMATICS.md)** — planar kinematics equations, static-CoM bisection solver, $C^2$ trajectories (counterweight unfold, fold, stand-up, continuous somersaults, obstacle hurdle, step climb), 11-goal planner FSM, Whole-Body CoM/LQR equations, and exact $\mathbb{Z}_2$ inverted symmetry.
- **[RL Training, Online Adaptation & ESP32 Deployment](docs/RL_ADAPTATION_AND_ESP32.md)** — observation/history/action layout, RMA/DreamWaQ network & Asymmetric PPO curriculum, dual-timescale online self-tuning (`SlabOnlineTrim`), ESP32 `main.c` integration, pre-power-on sign checks, and hardware tuning cookbook.

## Architecture

### 1. Modeling & Simulation (`slab_sim/`)
- **MuJoCo 4.x MJCF** (`slab_sim/assets/slab.xml`, builder in `slab_sim/model.py`): analytical cylinder wheel contacts, CAD-accurate leg strut offsets (`±2.2 cm`) and joint limits (`[-pi, +3pi/4]`), **real self-collision enabled** between front/back assemblies and crossbars vs. body, ODrive v3.6 actuator torque-speed/back-EMF limits (`URDF_SPEC` and real-hardware `REAL_HW_SPEC` from `firmware/esp32_app/main/main.c`), 100 Hz control / 200 Hz physics, and simulated forward ToF rangefinder (`mj_ray`).
- **Multi-Terrain Generator**: `flat`, `step`, `obstacle`, `stairs`, `slope`, `rough`, and `demo_course`.
- **Domain Randomization**: mass (±35%), CoM offset (±4 cm), friction (0.35–1.5), motor torque scaling (±30%), damping, IMU pitch/roll bias (±3.5°), 0–20 ms latency, and 25–65 N push impulses.
- **Strict C99 Bridge** (`slab_sim/c_bridge.py`): builds `libslab/build/libslab.so` with `gcc -std=c99 -O2 -Wall -Wextra -Wpedantic -Wdouble-promotion -Wshadow` (zero warnings, no `ctypesgen`).

### 2. Complete Standalone C99 ESP32 Controller (`libslab/include/slab_ai_ctrl.h`, `libslab/src/slab_ai_ctrl.c`)
The **entire** controller runs in zero-heap C99 (only `<math.h>` and `<string.h>`):
1. **Planar Kinematics, Static-CoM Equilibrium Solver & $C^2$ Quintic Motion Primitives**: exact bisection solver placing total CoM above the grounded axle; slow counterweight unfold (`COMPACT (-pi, -pi) -> QUAD_TALL (-pi/2, +pi/2)` in place at `7.6 Nm` peak wheel torque), balanced fold (`QUAD_TALL -> COMPACT`), 4↔2 stand-up/lay-down with delayed tuck (`±1.98 rad`), unclamped-equilibrium (`2.24 rad`) continuous somersaults, and balanced 2-wheel hurdle step-over for obstacle clearance.
2. **High-Level 11-Goal Planner (`SlabAiPlanner`)**: safely auto-sequences transitions through `QUAD_TALL` (all-fours hub) between any two configurations (upright or inverted), runs slow continuous multi-somersaults (`SLAB_GOAL_SOMERSAULT_CONT`, 4×180° = 720°), and triggers graceful wide-reach obstacle vaults (flip + trailing-leg hurdle) or vertical step climbs via non-contact ToF braking (`tof_dist_m >= 0`) with a blind wheel-stall backoff fallback (`tof_dist_m < 0`).
3. **Whole-Body CoM/LQR Base + $\mathbb{Z}_2$ Equivariant Residual RMA/DreamWaQ NN (`SlabAiController`)**:
   - **History Adaptation Encoder** (`128 -> 48 -> 16 -> z[8]`) + **Residual Actor** (`[obs(24), z(8)] -> 64 -> 64 -> act(4)`): **13,644 params**, **13,440 MACs**, **53.3 KB Flash**, **2.12 KB SRAM**, **~0.84 ms/tick @ 240 MHz ESP32** (`20.2 µs` full planner + NN + WBC tick on desktop CPU).
   - Exact $\mathbb{Z}_2$ 180°-pitch symmetry maps upside-down observations to canonical right-side-up coordinates.
4. **Slow Online Self-Tuning Trim Observer (`SlabOnlineTrim`)**: learns static IMU/CoM equilibrium bias (`pitch_trim`), wheel gain sag (`wheel_gain`), and stationary leg droop (`leg_trim_f/b`) with a Lyapunov deadzone (persistable to ESP32 NVS flash).

## Quickstart

```bash
# Setup Python 3.12 environment
uv venv --python 3.12 .venv
uv pip install --python .venv/bin/python -e ".[dev]"

# Watch the full 12-phase 100% C99 showcase LIVE in MuJoCo 3D viewer
.venv/bin/slab-demo --live

# Run headless 12-phase 100% C99 showcase + sim-to-real online self-tuning proof
.venv/bin/slab-demo --out-dir eval_results/demo

# Launch interactive 3D MuJoCo viewer (100% C99 controller + planner)
.venv/bin/slab-sim --terrain demo_course

# Train / fine-tune adaptive RL policy & export C99 weights header
.venv/bin/slab-train --steps 2000000 --num-envs 16 --save-dir checkpoints/my_run
.venv/bin/slab-export-c --ckpt checkpoints/slab_policy_best.pt

# Run 7-scenario evaluation suite & automated tests
.venv/bin/slab-eval --ckpt checkpoints/slab_policy_best.pt --out-dir eval_results/final
.venv/bin/pytest -v
```

## ESP32 Firmware Integration

In `firmware/esp32_app/main/main.c` (`libslab/CMakeLists.txt` compiles `slab_ai_ctrl.c` automatically once `slab_nn_weights.h` is exported):
1. Startup: `slab_ai_init_real_hw(&ai_ctrl); slab_planner_reset(&planner, &ai_ctrl, SLAB_AI_MODE_COMPACT);`
2. Change mode/maneuver anytime: `slab_planner_set_goal(&planner, SLAB_GOAL_BALANCE_FRONT, 0.16f, false);`
3. 100 Hz control loop (Core 1): fill `SlabAiSensors` from MPU6050 + ODrive CAN, read optional VL53L1X ToF distance (or `-1.0f` for blind stall mode), and call:
   `slab_ctrl_tick(&ai_ctrl, &planner, &sensors, vx_cmd, wz_cmd, tof_dist_m, &out);`
4. Send `out.leg_pos_target[0..1]` (`ODRIVE_CMD_SET_INPUT_POS`) and `out.wheel_torque[0..3]` (`ODRIVE_CMD_SET_INPUT_TORQUE`). Optionally save/restore `ai_ctrl.trim` in ESP32 NVS flash.

## Verified Simulation Performance (Real Self-Collision Enabled)

### 1. Unified 14-Phase Continuous 100% C99 Showcase (`eval_results/demo/`)
Driven end-to-end by `slab_planner_step()` + `slab_ai_step()` in `libslab.so` with realistic ODrive back-EMF torque-speed derating (**20.8 µs/tick**, **107.6 s**, **14/14 phases**, **1.28% airborne**, **`0` self-collisions**, ending folded flat in `COMPACT` atop the **40 cm 2-tier upper plateau** at `x = +31.54 m`, `axles_z = [0.482, 0.482] m`):
- **Phases 1–3**: Symmetric `COMPACT (-pi, -pi)` 4-wheel drive → smooth strictly-monotone level-height unfold to `QUAD_TALL` (zero premature lift/pause, `0.0%` airborne, `6.9 Nm`, `69.9 N`) → rock-solid `QUAD_LOW` wide-stance drive (`0.1°` pitch err, `41.2 N`, `0.14 mm` height ptp).
- **Phases 4–8**: In-place 4→2 front stand-up + **60 N push** (`+0.27 m`, `8.2 Nm`, `69.0 N`) → upright 2-wheel driving + arm shift (`0.6°`, `3.9 Nm`) → butter-smooth direct-equilibrium 2→4 landing (**`+0.05 m` travel, `6.2 Nm`, `56.0 N` peak force**) → in-place 4→2 back stand-up (`-0.29 m`, `6.7 Nm`, `62.2 N`) → butter-smooth 2→4 landing (`0.0%` air, **`5.7 Nm`, `76.9 N`**, `self = 0`, `nw = 0`).
- **Phase 9**: Continuous zero-pause **+720.0°** somersaults (4×180° single-wave flips, `self = 0`, `nw = 0`, `138.4 N` peak force, `11.2 Nm` peak wheel torque).
- **Phase 10**: Low-profile upright **Front-Lift over 18 cm × 15 cm obstacle** (~`30°` lift pitch, `dPitch = 0.0°`, `self = 0`, `nw = 0`, `231.7 N` obsF, `0.82 m` ToF standoff).
- **Phase 11**: Auto-escalated **Somersault Vault over taller 22 cm × 15 cm obstacle** (`+180.0°`, `self = 0`, `nw = 0`, `186.7 N` obsF, `12.4 Nm` peak wheel torque).
- **Phase 12**: Low-profile upright **Front-Lift onto 18 cm step platform** (starting inverted from Phase 11 via $\mathbb{Z}_2$ symmetry! ~`25°` lift pitch, `dPitch = 0.0°`, `self = 0`, `nw = 0`, `12.0 Nm`, `z = 0.61 m`).
- **Phase 13**: Auto-escalated **Somersault Climb onto taller +22 cm 2nd-tier step platform** (`+180.0°`, reaching **40 cm total height** `z = 0.83 m`, `self = 0`, `nw = 0`, `11.0 Nm`).
- **Phase 14**: Collision-free fold back into symmetric `COMPACT (-pi, -pi)` atop the 40 cm upper plateau (`self = 0`, `nw = 0`, `151.6 N` peak force).

### 2. Height-Capability Benchmark: Low-Profile Front-Lift vs. Auto-Escalated Somersault (`URDF_SPEC`, ToF-Driven, `self = 0, nw = 0`)

| Feature | Low-Profile Front-Lift (No Flip, `~25–33°` lift) | Auto-Escalated Somersault |
| --- | --- | --- |
| **Box Obstacle (15 cm wide)** | up to **18 cm** ToF (`20 cm` static) — `0.82 m` standoff, `189–233 N` obs | up to **22 cm** ToF (`24 cm` static, auto `> 18.5 cm`) — `1.88 m` standoff, `187 N` obs |
| **Vertical Step Platform** | up to **26 cm** (**61%** of body height, **3.15×** wheel radius!) — `0.74 m` standoff, `10.7–12.8 Nm` | up to **24 cm** (auto `> 20.5 cm`) — `1.86 m` standoff, `11.0 Nm` |

### 3. C99 Sim-to-Real Online Self-Tuning Proof (`eval_results/demo/`)
`REAL_HW_SPEC` + `+35%` mass (~25 kg) + CoM shift (`+3.5 / -1.5 cm`) + `+4.0°` IMU pitch bias + `μ = 0.50` + `75%` torque + `10 ms` CAN latency + `35 N` push:
- **Adapt OFF**: `0.281 m/s` steady-state drift (`pitch_trim = 0.00°`).
- **Adapt ON (C99)**: **`0.063 m/s`** steady-state drift (**4.5× reduction**), converging smoothly to `pitch_trim = +2.19°` through the external push.

### 4. 7-Scenario Quantitative Benchmark (`eval_results/`)

| Scenario | Survival | Pitch Err | Max Roll | Airborne | Self / Non-Wheel | Notes |
| --- | --- | --- | --- | --- | --- | --- |
| `01_config_transforms` | 8.0 / 8.0 s | 2.6° | 0.0° | 3.1% | 0 / 0 | Drive + `QUAD_LOW` + collision-free fold to `COMPACT` |
| `02_upright_balance_push` | 8.0 / 8.0 s | 4.6° | 0.1° | 9.9% | 0 / 0 | 2-wheel upright balance + driving + **60 N push** |
| `03_transition_4_to_2_to_4` | 9.0 / 9.0 s | 4.4° | 0.0° | 0.8% | 0 / 0 | Smooth 4→2 stand-up, upright hold, soft 2→4 landing (`162 N`) |
| `04_somersault_flat_360` | 9.5 / 9.5 s | 5.1° | 0.0° | 3.5% | 0 / 0 | Controlled 360.1° balanced flip (`260 N` peak force) |
| `05_somersault_obstacle_18cm` | 10.5 / 10.5 s | 4.5° | 0.0° | 2.5% | 0 / 0 | Wide-reach vault + 2-wheel hurdle over 18 cm × 15 cm wall (`391 N`, `+4.92 m`) |
| `06_somersault_step_18cm` | 10.5 / 10.5 s | 3.5° | 0.1° | 2.2% | 0 / 0 | Climbs 18 cm vertical step onto plateau (`296 N`, `z = 0.61 m`) |
| `07_sim2real_stress_adapted` | 10.0 / 10.0 s | 5.3° | 0.2° | 8.8% | 0 / 0 | `REAL_HW_SPEC`, +35% mass, CoM/+3.5° IMU bias, μ=0.45, 50 N push |
