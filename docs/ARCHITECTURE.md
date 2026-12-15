# SlabRobot Architecture & Simulation Reference

This document maps the entire SlabRobot codebase—from MuJoCo physics simulation and RL training to the standalone zero-heap C99 ESP32 controller—so you can trace every signal, frame convention, physical parameter, and design choice.

Related deep dives:
- [Control, Kinematics & Motion Primitives](CONTROL_AND_KINEMATICS.md) — exact equations for planar kinematics, the static-CoM bisection solver, $C^2$ trajectories, the 11-goal planner state machine, Whole-Body CoM/LQR control, and $\mathbb{Z}_2$ inverted symmetry.
- [RL Training, Online Adaptation & ESP32 Deployment](RL_ADAPTATION_AND_ESP32.md) — observation/action layout, RMA/DreamWaQ network & Asymmetric PPO training, online self-tuning observer math, ESP32 `main.c` integration, and hardware tuning guide.

---

## 1. End-to-End Control Dataflow (100 Hz)

The entire runtime stack lives in pure C99 (`libslab/include/slab_ai_ctrl.h` + `libslab/src/slab_ai_ctrl.c`) with zero heap allocation and zero external dependencies beyond `<math.h>` and `<string.h>`. Both MuJoCo (`slab-demo`, `slab-sim`) and the ESP32 call the exact same C99 entry points:

```mermaid
flowchart LR
    S["100 Hz Sensors<br/>IMU quat/gyro<br/>Leg & wheel encoders<br/>Optional ToF dist"] --> P["SlabAiPlanner<br/>slab_planner_step()<br/>11-goal FSM + C^2 primitives<br/>+ CoM equilibrium solver"]
    U["Operator / Mission<br/>goal, vx_cmd, wz_cmd"] --> P
    P -->|"SlabAiCommand<br/>cmd_pitch, cmd_pitch_dot,<br/>cmd_qf, cmd_qb, vx, wz,<br/>balance_mode, pivot_hint, z2_sym"| C["SlabAiController<br/>slab_ai_step()"]
    S --> C
    subgraph C["SlabAiController (100 Hz, ~21 us CPU / ~0.84 ms ESP32)"]
        direction TB
        TRIM["Online Trim<br/>pitch_trim rotation"] --> NN["Z2 Flip -> RMA/DreamWaQ<br/>Encoder (128->48->16->8)<br/>+ Actor (32->64->64->4)"]
        TRIM --> WBC["Whole-Body CoM/LQR Base<br/>Leg PD + 4W Drive<br/>+ 2W Inverted-Pendulum LQR"]
        NN -->|"Filtered residuals<br/>dq_f, dq_b, tw_f, tw_b"| WBC
        WBC --> OBS["Online Self-Tuning Observer<br/>Updates pitch_trim, wheel_gain,<br/>leg_trim_f/b (quasi-static only)"]
    end
    C -->|"leg_pos_target[2]<br/>leg_torque[2]<br/>wheel_torque[4]"| ACT["Actuators<br/>MuJoCo (with ODrive back-EMF)<br/>or ESP32 -> ODrive CAN"]
```

### Why Hybrid Analytical WBC + Small Residual NN?
Pure end-to-end RL for a heavy (17–25 kg) transforming robot is fragile across multi-stage geometric constraints (symmetric leg folding, exact static-CoM placement, zero self-collision) and typically requires large MLPs that exceed ESP32 timing budgets. Conversely, a pure analytical controller struggles with unmodeled dynamics (mass/CoM shifts, wheel slip, motor lag, floor compliance, push impulses).

SlabRobot combines both:
1. **Analytical Backbone (`SlabAiPlanner` + WBC)**: enforces exact CAD joint limits, static CoM equilibrium, collision-free folding/unfolding, and clean 4↔2 transitions out of the box.
2. **Tiny Residual RMA/DreamWaQ NN (`13,644` params, `53.3 KB` Flash)**: adds bounded residuals (`±0.25 rad` leg offsets, `±6.0 Nm` wheel torques) conditioned on an 8-frame (`160 ms`) proprioceptive history latent `z[8]` that identifies dynamic disturbances within ~0.2 s.
3. **Slow Online Self-Tuning Observer (`SlabOnlineTrim`)**: learns persistent hardware biases (static IMU mounting tilt, off-center CoM payload, battery voltage sag) over seconds and can be saved to ESP32 NVS flash.

---

## 2. Repository Map

### Standalone C99 Controller (`libslab/`)
| File | Role |
| --- | --- |
| `libslab/include/slab_ai_ctrl.h` | Public C99 API, structs (`SlabAiSensors`, `SlabAiCommand`, `SlabAiOutput`, `SlabAiController`, `SlabAiPlanner`, `SlabOnlineTrim`), and enums (`SlabAiMode`, `SlabPlannerGoal`, `SlabPlannerState`). |
| `libslab/src/slab_ai_ctrl.c` | Complete standalone controller: planar kinematics, bisection equilibrium solver, $C^2$ primitives, RMA/DreamWaQ forward pass, WBC/LQR, online trim observer, and 11-goal planner FSM. |
| `libslab/include/slab_nn_weights.h` | Auto-generated `static const float` weight arrays exported from `checkpoints/slab_policy_best.pt` via `slab-export-c`. |
| `libslab/CMakeLists.txt` & `firmware/esp32_app/components/libslab/CMakeLists.txt` | Desktop and ESP-IDF build rules; automatically compile `slab_ai_ctrl.c` when `slab_nn_weights.h` is present. |

### MuJoCo Simulation & Tooling (`slab_sim/`)
| File | Role |
| --- | --- |
| `slab_sim/robot_params.py` | Single source of truth for `URDF_SPEC` (CAD concept) and `REAL_HW_SPEC` (real hardware dimensions from `firmware/esp32_app/main/main.c`). |
| `slab_sim/model.py` | Parametric MuJoCo MJCF XML builder (`build_scene_xml`), 7 terrain generators (`flat`, `step`, `obstacle`, `stairs`, `slope`, `rough`, `demo_course`), `DomainRandomizer`, `read_forward_tof` (`mj_ray`), and `inspect_contacts`. |
| `slab_sim/assets/slab.xml` | Saved default MJCF scene generated from `URDF_SPEC`. |
| `slab_sim/env.py` | Gymnasium `SlabEnv` (100 Hz control / 200 Hz physics) with ODrive back-EMF torque-speed derating, sensor noise, CAN delay queue, multi-task curriculum, and privileged Critic/RMA observations. |
| `slab_sim/c_bridge.py` | Strict C99 GCC compiler wrapper (`-std=c99 -O2 -Wall -Wextra -Wpedantic -Wdouble-promotion -Wshadow`) and zero-dependency `ctypes` bindings to `libslab/build/libslab.so`. |
| `slab_sim/demo.py` | CLI `slab-demo`: runs the 12-phase unified 100% C99 showcase (with ODrive back-EMF derating) and the sim-to-real online self-tuning proof. |
| `slab_sim/viewer.py` | CLI `slab-sim`: interactive MuJoCo 3D viewer driven 100% by `slab_ctrl_tick()` in C99. |
| `slab_sim/render.py` | Offscreen MuJoCo `VideoRecorder` for MP4s and storyboard filmstrips. |

### Training, Evaluation & Python Mirrors (`slab_ctrl/`, `tests/`)
| File | Role |
| --- | --- |
| `slab_ctrl/kinematics.py` | Python mirror of C99 planar kinematics, equilibrium solver, and $C^2$ motion primitives (used by `SlabEnv` during RL training and unit tests). |
| `slab_ctrl/wbc.py` | Python mirror of the C99 Whole-Body CoM/LQR Base Controller (used inside `SlabEnv`). |
| `slab_ctrl/planner.py` | Thin Python wrapper directly calling C99 `SlabAiPlanner` in `libslab.so` (single source of truth). |
| `slab_ctrl/networks.py` | PyTorch `SlabAdaptivePolicy` (Encoder + Actor + training-only Aux Head & Privileged Critic) and $\mathbb{Z}_2$ symmetry transforms. |
| `slab_ctrl/online_adapt.py` | Python mirror of C99 `SlabOnlineTrim` (used by `slab-eval` and unit tests). |
| `slab_ctrl/train.py` | CLI `slab-train`: multi-process fork-based Asymmetric PPO + RMA/DreamWaQ curriculum trainer. |
| `slab_ctrl/export_c.py` | CLI `slab-export-c`: exports PyTorch weights to `libslab/include/slab_nn_weights.h` and asserts `< 1e-5` bit-level C99 vs. PyTorch parity. |
| `slab_ctrl/evaluate.py` | CLI `slab-eval`: runs the 7-scenario quantitative benchmark and saves per-scenario MP4s, filmstrips, and `summary.json`. |
| `tests/test_slab.py` | 11 automated `pytest` tests verifying kinematics, real self-collision, domain randomization, online trim, ESP32 footprint, C99/Python parity, $\mathbb{Z}_2$ symmetry, planner sequencing, and full MuJoCo maneuver execution. |

---

## 3. Coordinate Frames & Sign Conventions

Every file in the repo uses **REP-103** body coordinates:
- **`+X`**: forward (orange front bumper bar on the chassis).
- **`+Y`**: left.
- **`+Z`**: up (dark top stripe on the chassis).

### Body Pitch (`pitch`, right-hand rotation about `+Y`)
- `pitch = 0`: upright (`+Z` up, `+X` forward).
- `pitch > 0`: **nose pitches DOWN** toward `+X` (e.g., `pitch = +pi/2` stands vertically on the front wheels with the body pointing down).
- `pitch < 0`: **nose pitches UP** (e.g., `pitch = -pi/2` stands vertically on the back wheels).
- `pitch = ±pi`: **inverted** (chassis upside-down, still facing `+X` along its heading; top stripe faces downward).

In body-frame projected gravity $\mathbf{g}_b = R^\top [0, 0, -1]^\top$:
$$\text{pitch} = \operatorname{atan2}(g_{b,x},\, -g_{b,z})$$
This is singularity-free over $(-\pi, \pi]$ and matches `quat_to_pitch_roll_yaw()` as well as `slab_ai_step()`.

### Leg Hinge Angles (`q_f`, `q_b`)
Both leg hinge joints rotate about **`0 -1 0` (`-Y`)** with identical mechanical joint limits **`[-pi, +3pi/4]` (`[-3.1416, +2.3562]` rad)**, matching the CAD assembly:

| Joint Angle | `front_leg` (hip at `+L, 0, 0`) | `back_leg` (hip at `-L, 0, 0`) |
| --- | --- | --- |
| `q = 0` | Extends straight forward (`+X`) | Extends straight backward (`-X`) |
| `q = -pi/2` | Points straight **down** (`-Z`) | Points straight **up** (`+Z`) |
| `q = +pi/2` | Points straight **up** (`+Z`) | Points straight **down** (`-Z`) |
| `q = -pi` | **Folded flush below body** (toward `-X`, below chassis) | **Folded flush above body** (toward `+X`, above chassis) |
| `q = +3pi/4` | Swept up & backward above body (`+135°`) | Swept down & forward under body (`+135°`) |

Because the robot is 180°-pitch symmetric:
- **Upright `QUAD_TALL`**: `pitch = 0`, `q_f = -pi/2`, `q_b = +pi/2`.
- **Inverted `QUAD_INVERTED`**: `pitch = pi`, `q_f = +pi/2`, `q_b = -pi/2`.
- **Symmetric `COMPACT`**: `pitch = 0` (or `pi`), `q_f = -pi`, `q_b = -pi` — front leg tucked flush **underneath** the chassis and back leg tucked flush **on top** of the chassis, so the two leg assemblies **never cross or collide**.

### Wheel Spin (`w_fl, w_fr, w_bl, w_br`)
All four wheel joints hinge around **`+Y` (`0 1 0`)**:
- Positive wheel angular velocity `w > 0` rolls the robot forward (`+X`) when upright (`v_x = w * wheel_radius`).
- **Important note for real hardware**: `firmware/esp32_app/main/main.c` sets `MOTOR_GEAR_RATIOS = {-26, 26, -1, 1, -1, 1}` for opposing left/right motor mounting. Apply those sign inversions in the ODrive CAN driver layer so `SlabAiSensors` and `SlabAiOutput` always see unified REP-103 signs.

---

## 4. Physical Specifications (`URDF_SPEC` vs. `REAL_HW_SPEC`)

Defined in `slab_sim/robot_params.py` and mirrored in `slab_ai_init()` / `slab_ai_init_real_hw()` in `libslab/src/slab_ai_ctrl.c`:

| Parameter | `URDF_SPEC` (CAD Concept) | `REAL_HW_SPEC` (`main.c`) | Units |
| --- | --- | --- | --- |
| `body_length` (`2L`, hip-to-hip) | `0.400` | `0.380` | m |
| `leg_length` (`l`, hip-to-axle) | `0.346667` | `0.294` | m |
| `wheel_radius` (`r`) | `0.0825` | `0.0825` | m |
| `wheel_track` (L-to-R center) | `0.400` | `0.425` | m |
| `body_mass` | `7.2202` | `7.80` | kg |
| `leg_mass` (each H-frame) | `1.4620` | `1.55` | kg |
| `wheel_mass` (each hub wheel) | `1.8175` | `1.90` | kg |
| `total_mass` | `17.4142` | `18.50` | kg |
| `leg_com_offset` (`lcx, lcz`) | `(0.1500, 0.0195)` | `(0.135, 0.015)` | m |
| Leg limits `[min, max]` | `[-pi, +3pi/4]` | `[-pi, +3pi/4]` | rad |
| Leg actuator (`26:1` BDUAV6384) | `110 Nm`, `10 rad/s` | `100 Nm`, `10 rad/s` | output shaft |
| Wheel actuator (hoverboard hub) | `18 Nm`, `40 rad/s` | `18 Nm`, `50 rad/s` | per wheel |
| Control / physics rates | `100 Hz` (`10 ms`) / `200 Hz` (`5 ms`) | same | — |

---

## 5. MuJoCo Physics Model Details (`slab_sim/model.py`)

### Real Self-Collision Bitmasks
MuJoCo collides geoms `A` and `B` when `(A.contype & B.conaffinity) != 0 || (B.contype & A.conaffinity) != 0`. The bitmasks physically enforce that front and back leg assemblies can **never** pass through each other, while allowing each leg's hip strut to fold cleanly along the chassis rails:

| Bit | Group | `contype` | `conaffinity` | Collides With |
| --- | --- | --- | --- | --- |
| `1` (`0b0001`) | Floor & terrain | `1` | `15` (`0b1111`) | Everything |
| `2` (`0b0010`) | Front leg arms & front wheels | `2` | `5` (`0b0101`) | Environment (`1`) + Back assembly (`4`) |
| `2` (`0b0010`) | Front crossbar | `2` | `13` (`0b1101`) | Environment (`1`) + Back assembly (`4`) + Body (`8`) |
| `4` (`0b0100`) | Back leg arms & back wheels | `4` | `3` (`0b0011`) | Environment (`1`) + Front assembly (`2`) |
| `4` (`0b0100`) | Back crossbar | `4` | `11` (`0b1011`) | Environment (`1`) + Front assembly (`2`) + Body (`8`) |
| `8` (`0b1000`) | Main chassis (`body_col`) | `8` | `1` (`0b0001`) | Environment (`1`) (+ crossbars via their bit `8`) |

Note that `tests/test_slab.py::test_compact_symmetric_fold_and_real_self_collision` explicitly verifies both:
- `COMPACT (-pi, -pi)` has **`0` self-collisions**.
- An illegal same-side crossing `(-2.2, +2.2)` **physically self-collides** (`sc > 0`).

### ODrive Back-EMF Torque-Speed Derating
Both `SlabEnv._apply_controls()` and `slab_sim/demo.py::_apply_motor_limits()` model motor voltage-ceiling back-EMF derating on every 200 Hz physics substep:
- When a motor is driving in the direction of its current velocity ($\omega \cdot \tau > 0$) above the knee speed (`0.70 * leg_max_vel` for legs, `0.75 * wheel_max_vel` for wheels), available torque rolls off linearly to `0` at `vmax`.
- Braking ($\omega \cdot \tau \le 0$) retains full torque up to the motor limit.

### Simulated Sensors & Obstacle/Step Sensing
The simulation provides only realistic onboard signals to the controller:
1. **`imu_quat` & `imu_gyro`**: body orientation quaternion and 3-axis angular rate at the center `imu` site (modeling MPU6050).
2. **Joint encoders**: `front_leg`, `back_leg` positions/velocities and 4 wheel velocities (modeling ODrive CAN).
3. **Single-beam horizontal forward ToF (`read_forward_tof` in `slab_sim/model.py`)**:
   - Computes the horizontal forward unit vector $\hat{f} = \hat{y}_{\text{body}} \times \hat{z}_{\text{world}}$ (invariant to 180° pitch inversion).
   - Casts a horizontal `mj_ray` from just in front of the leading tire (`lead_off = max_axle_x + r + 1 cm`) at axle height `z = min(fa_z, ba_z) + 1 cm`.
   - Returns distance from body center to the nearest static world geom (`bodyid == 0`), capped at `4.0 m`.
   - **Limitation & hardware upgrade**: Because a single horizontal beam only measures *distance* (not height or top-surface depth), the operator/mission currently selects `VAULT_OBSTACLE` vs. `CLIMB_STEP` (and `step_height`), while ToF automates braking and exact standoff triggering. On ESP32 hardware, an I²C **VL53L5CX 8×8 multi-zone ToF** (or two vertically angled VL53L1X sensors) can measure both obstacle height and whether a plateau continues behind the front edge to auto-classify barriers vs. steps.
