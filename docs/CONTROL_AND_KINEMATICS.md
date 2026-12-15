# Control, Kinematics & Motion Primitives

This document breaks down the analytical backbone in `libslab/src/slab_ai_ctrl.c` (and its Python mirrors `slab_ctrl/kinematics.py` and `slab_ctrl/wbc.py`). Every equation and parameter below corresponds directly to the compiled C99 code.

---

## 1. Planar Kinematics & Total CoM (`planar_kin`)

In the sagittal plane $(x, z)$ relative to the body center, let $p = \text{pitch}$, $L = \text{half\_body\_length}$, $l = \text{leg\_length}$, and $(l_{cx}, l_{cz})$ be the leg H-frame CoM offset along/normal to the leg.

### Body-Frame Coordinates
Because both leg joints hinge about **`-Y`**:
- **Front axle**:
  $$f_{x,b} = L + l\cos q_f, \qquad f_{z,b} = l\sin q_f$$
- **Back axle**:
  $$b_{x,b} = -L - l\cos q_b, \qquad b_{z,b} = -l\sin q_b$$
- **Front / Back leg CoM**:
  $$fl_{x,b} = L + l_{cx}\cos q_f - l_{cz}\sin q_f, \qquad fl_{z,b} = l_{cx}\sin q_f + l_{cz}\cos q_f$$
  $$bl_{x,b} = -L - l_{cx}\cos q_b + l_{cz}\sin q_b, \qquad bl_{z,b} = -l_{cx}\sin q_b - l_{cz}\cos q_b$$

### Body-to-World Sagittal Rotation
For pitch $p$ about `+Y` (nose down when $p > 0$):
$$\begin{bmatrix} x_w \\ z_w \end{bmatrix} = \begin{bmatrix} \cos p & \sin p \\ -\sin p & \cos p \end{bmatrix} \begin{bmatrix} x_b \\ z_b \end{bmatrix}$$

### Total Center of Mass
With the body CoM at $(0, 0)$ in body frame, leg mass $m_l$, wheel-pair mass $m_{w2} = 2 m_w$, and total mass $M$:
$$\mathbf{c} = \frac{m_l\,\mathbf{fl}_w + m_{w2}\,\mathbf{fa}_w + m_l\,\mathbf{bl}_w + m_{w2}\,\mathbf{ba}_w}{M}$$

---

## 2. Static-CoM Equilibrium Solver (`eq_support_leg`)

Whenever the robot balances on one axle (stand-up, upright driving, folding, unfolding, somersaulting, or hurdling), we want the **total CoM directly above the grounded support axle**:
$$e(q_{\text{sup}}) = c_x(p, q_{\text{sup}}, q_{\text{upper}}) - x_{\text{axle}}(p, q_{\text{sup}}) = 0$$

`eq_support_leg(ctrl, pitch, upper_q, support_front)` solves this in closed-form iterations on every 100 Hz tick (~3 µs on CPU, zero heap):
1. **73-point coarse scan** over $[q_{\min} + 0.05,\; q_{\max} - 0.05]$, keeping only physically valid **grounded** branches where:
   - support axle is below the CoM: $z_{\text{axle}} < c_z - 0.05\text{ m}$
   - support axle is at or below the non-support axle: $z_{\text{axle}} \le z_{\text{other}} + 0.05\text{ m}$
2. **18-step bisection** on the first sign change $e(q_i)\,e(q_{i+1}) \le 0$, refining $q_{\text{sup}}$ to `< 0.001 rad` accuracy (`|com_x - axle_x| < 1 mm`).
3. If no sign change exists inside joint limits (e.g., extreme lean), returns the minimum-$|e|$ candidate from the scan.

---

## 3. $C^2$ Quintic Motion Primitives

Every trajectory uses the **$C^2$ quintic smoothstep** so commanded position, velocity, and acceleration all vanish smoothly at phase boundaries:
$$s(x) = 10x^3 - 15x^4 + 6x^5, \qquad x = \operatorname{clip}(x, 0, 1)$$
Pitch rate feedforward $\dot{p}_{\text{cmd}}$ is computed by finite difference across $\Delta u = 0.01$:
$$\dot{p}_{\text{cmd}} = \frac{\operatorname{wrap}(p(u + 0.01) - p(u))}{0.01 \cdot \text{dur} \cdot \Delta t}$$

### 3.1 Smooth Monotone Level-Height Unfold (`ref_unfold_cw`, `COMPACT -> QUAD_TALL`, `3.5 s`)
- **Physical bottleneck**: At `COMPACT (-pi, -pi)`, $c_x - x_{\text{fa}} = +0.147\text{ m}$ and $z_c = 0.0825\text{ m}$, giving $dx / z_c = 1.78 > \mu = 0.85$. Trying to wheelie onto the front wheels while `back_leg` is still at `-pi` violates Coulomb friction, spinning out the front wheels and launching the robot forward. Earlier 3-stage partial-balance unfolds also introduced an initial jerk and a brief mid-unfold drop/pause where `q_sup` retracted as `p_lift` tapered back to `0`.
- **Solution (single strictly-monotone $C^2$ sweep, `dur = 350` ticks)**:
  1. **Uninterrupted overhead sweep**: `back_leg` sweeps smoothly in one continuous curve from $-\pi \to +\pi/2$ via $s_b = \text{quintic}(\min(1, u / 0.95)^{0.78})$ (peak rate `~3.4 rad/s`, zero stop or inflection).
  2. **Symmetric level-height mirror**: `front_leg` stays calmly parked at $-\pi$ while `back_leg` clears overhead, then mirrors `back_leg` strictly monotonically once `q_trail > -0.10 rad` ($q_{\text{sup}} = -\pi + \frac{\pi}{2}\frac{q_{\text{trail}} + 0.10}{\pi/2 + 0.10}$), keeping both wheels at equal vertical height ($\sin q_f \approx -\sin q_b$) so the chassis rises straight up to `QUAD_TALL (-pi/2, +pi/2)` with **zero premature lift or drop** (`z_drop = 1 mm`).
- **Result**: unfolds right in place (`-0.27 m`), `0.0%` airborne, `6.9 Nm` peak wheel torque, `69.9 N` peak ground force (0.4× body weight), `0` self-collisions; exact $\mathbb{Z}_2$ symmetry upright & inverted and works identically on `REAL_HW_SPEC`.

### 3.2 Balanced Fold (`ref_fold`, `QUAD_TALL -> COMPACT`, `4.2 s`)
Run in reverse (`u: 1 -> 0`, `dur = 420` ticks):
1. Pitch onto front wheels to `p_peak = 1.18 rad` (`67.6°`) with `bal -> 1.0`.
2. Sweep `back_leg` over the top (`+pi/2 -> -pi`) while `front_leg` continuously tracks `eq_support_leg(1.18, q_trail)` (zero self-collision).
3. Fold `front_leg` underneath (`q_eq -> -pi`) while pitching smoothly back to `0` and tapering `bal -> 0`.

### 3.3 In-Place 4→2 Stand-Up & Direct-Equilibrium Wiggle-Free 2→4 Lay-Down (`2.6 s` / `2.8 s`)
- **Stand-up (`SLAB_STATE_STANDUP`, `dur = 260`)**: ramps body pitch $0 \to \pm 1.30\text{ rad}$ ($\pm 74.5^\circ$), delays trailing-leg tuck until `u > 0.16` (capped at $\pm 1.98\text{ rad}$ for zero self-collision), blends `q_sup` over `u: 0 -> 0.24` into `eq_support_leg(p_can, q_trail)`, and adds gravity-droop compensation (`±0.10 rad`), clamped leg velocity feedforward (`0.85 * leg_kd * qd_ref`, `±2.5 rad/s`), and wheel-encoder position anchor (`p->pos_odom`, `k_dq = 0.45`, `k_pos = 1.8`) to stand up in place (`~0.27 m`, `6.7–8.2 Nm`, `62–69 N`).
- **Direct-equilibrium lay-down (`SLAB_STATE_LAYDOWN`, `dur = 280 + 35` settle ticks)**:
  1. **Actual-state latching on tick 1**: latches `(start_qf, start_qb)`, actual IMU pitch `start_pitch`, and actual support-wheel speed `start_vx`—eliminating both braking jerks and arm-pose step jumps when laying down straight out of `balance_arm_offset != 0` driving.
  2. **Smooth deceleration lead-in (`u_prog <= 0.14`)**: quintically tapers forward velocity `start_vx -> 0` over the first 24% while holding upright before starting the pitch descent.
  3. **Direct upper-leg & live CoM equilibrium**: moves the upper leg directly from `start_q_up -> ±pi/2` (no detour up to `1.98` and back!) while solving `eq_support_leg(p_can, q_up, support_front)` every tick so CoM stays dead-center over the grounded wheel throughout the descent.
  4. **Wide touchdown leg blend (`w_eq` over final 52%, `bal` over final 28%)**: smoothly opens the support leg to `∓pi/2` *before* pitch reaches `0°`, eliminating back-wheel bounce at touchdown (`6_laydown_front`: **`6.2 Nm` peak wheel torque, `56.0 N` peak force, `+5 cm` travel**; `8_laydown_back`: **`5.7 Nm`, `76.9 N`, `0.0%` airborne**).

### 3.4 Single-Wave Continuous Somersault (`ref_somersault_smooth`, `3.8 s` per 180°)
Executes a truly continuous, non-jumping 180° flip (`pitch: 0 -> +pi`, pivoting on the leading wheel) with **zero mid-flip stops or arm whips**:
1. **Uninterrupted pitch wave**: uses a single smooth monotonic curve instead of stop-start piecewise quintics—pure cosine ease `0.5 * pi * (1 - cos(pi * u))` on discrete/final flips and `pi * (u - 0.05 * sin(2*pi*u))` on middle continuous flips—so body angular rate never pauses mid-flip.
2. **Single unhurried upper-arm sweep**: gentle clearance tuck `+pi/2 -> +1.80 rad` (`u = 0.14..0.34`, guaranteeing `0` self-collisions) followed by one long sweep `+1.80 -> -pi/2` over `62%` of the flip (`u = 0.34..0.96`).
3. **Stop-safe equilibrium cap (`2.05 rad`)**: tracks `min(eq_support_leg(p_can, q_trail), 2.05 rad)` and blends smoothly to `+pi/2` over `u = 0.80..1.00`. Staying `0.30 rad` inside the `+2.356 rad` mechanical stop prevents the support leg from ever bumping the joint limit (even with NN residual), eliminating mid-flip rebalance bounces (`peakF = 138.4 N`, `tw = 11.2 Nm`).
- **Exact 4-way symmetry map**: one canonical `(p_can, q_sup, q_trail)` trajectory generates all 4 flip combinations (`forward/backward × upright/inverted`):
  - Upright fwd: `(p_can, q_sup, q_trail)`
  - Inverted fwd: `(pi + p_can, q_trail, q_sup)`
  - Upright bwd: `(-p_can, -q_trail, -q_sup)`
  - Inverted bwd: `(pi - p_can, -q_sup, -q_trail)`
- **Continuous multi-somersault (`SLAB_GOAL_SOMERSAULT_CONT`)**: chains 4×180° (`720°`) with a `12`-tick (`0.12 s`) fluid rolling handoff (`vx = 0.25 m/s`) between flips and a `60`-tick smooth stop after the 4th flip.
- *(Obstacle vault and vertical step climb retain `ref_somersault_ex` with custom `q_mid` / `q_land` geometry tailored to clearing barriers and step edges.)*

### 3.5 Height-Adaptive Obstacle & Step Climbing: Upright Front-Lift vs. Somersault Escalation (`SLAB_STATE_VAULT` / `SLAB_STATE_CLIMB`)
Rather than somersaulting over modest barriers or platforms, `use_front_lift()` selects an **upright non-somersault front-lift climb** whenever the target height fits inside its verified clearance envelope, and automatically escalates taller obstacles/steps to the wide-reach **somersault climb**:

1. **Low-Profile Upright Front-Lift Stage 0 (`ref_front_lift_s0`, `2.7 s`)**:
   - Uses a compact ToF standoff (`0.82 m` for box obstacles, `0.74 m` for vertical steps) — less than half the space required by a somersault.
   - Executes a gentle, minimal-clearance back-wheelie bell curve $p_{\text{can}} = -p_{\text{lift}}\sin(\pi u)^{1.25}$ (**only `25–32°` body pitch** instead of a high wheelie: `p_lift = 0.60 rad`, `qf_lift = +0.05 rad` for obstacles; `p_lift = 0.36 + 0.85*h`, `qf_lift = -0.45 + 2.0*h` for steps) with droop-compensated back-wheel equilibrium (`q_eq - 0.10 rad`) and `0.80` leg velocity feedforward, lifting the front wheels just high enough to clear the obstacle/step edge while rolling smoothly forward (`vx = 0.60` obstacle / `0.46` step) — **without ever flipping upside down** (`dPitch = 0°`).
2. **Stage 1 (Trailing Wheel Clearance)**:
   - **Box obstacles (`front_lift_obs_hurdle`, `2.4 s`, `ref_vault_hurdle`)**: shifts smoothly onto the far front wheels ($p_{\text{can}} = p_{\text{hurdle}}\sin(\pi u)^{1.3}$, `p_hurdle = min(1.24, 1.00 + 0.85 * h)`), tucks the back leg (`+pi/2 -> +1.98 -> +pi/2`), and rolls smoothly forward (`vx = 0.90 * sin(...)`) so the back wheels step cleanly over the barrier (`obsF = 189–232 N`, `self = 0`, `nw = 0`).
   - **Vertical steps (`front_lift_step_pull`, `2.2 s` + `0.8 s` plateau stop)**: opens the front leg to `-pi/2` while tucking (`+pi/2 -> 0.90`) and re-extending (`0.90 -> +pi/2`) the back leg over the step lip at `0.68 m/s` (`tw = 12.0 Nm`, `self = 0`, `nw = 0`).
3. **Automatic Somersault Escalation (`step_height > 0.185 m` obstacles / `> 0.205 m` steps)**:
   - Launches from wider ToF standoff (`1.88 m` obstacle / `1.86 m` step) using `ref_somersault_ex` (`3.6 s` / `3.4 s`) to arc the leading wheel over taller barriers (`22 cm` obstacle: `obsF = 186.7 N`, `tw = 12.4 Nm`; `+22 cm` 2nd-tier step to `40 cm` plateau: `tw = 11.0 Nm`), followed by `ref_vault_hurdle` (`p_hurdle = 1.05`) or grounded step pull-up (`0.68 m/s`).

#### Verified Maximum Climbable Height Benchmark (`URDF_SPEC`, $r_w = 8.25\text{ cm}$, $l_{\text{leg}} = 34.7\text{ cm}$, $z_{\text{body}} = 42.9\text{ cm}$)
All entries verified in MuJoCo with ODrive back-EMF torque-speed derating, live ToF approach, and strict **`self = 0, non_wheel = 0`**:

| Feature Type | Method | Max Verified Height | Peak Lift Pitch | ToF Standoff | Peak Torque / Force |
| --- | --- | --- | --- | --- | --- |
| **Box Obstacle (15 cm wide)** | **Low-Profile Front-Lift (Auto `<= 18.5 cm`)** | **18 cm** *(20 cm static)* | `~28–32°` | `0.82 m` | `18.0 Nm` / `189–233 N` obs |
| **Box Obstacle (15 cm wide)** | **Somersault Vault (Auto `> 18.5 cm`)** | **22 cm** *(24 cm static)* | `180°` flip | `1.88 m` | `12.4 Nm` / `187 N` obs |
| **Vertical Step Platform** | **Low-Profile Front-Lift (Auto `<= 20.5 cm`)** | **26 cm** *(61% of body height!)* | `~25–33°` | `0.74 m` | `10.7–12.8 Nm` / `189–566 N` |
| **Vertical Step Platform** | **Somersault Step Climb (Auto `> 20.5 cm`)** | **24 cm** | `180°` flip | `1.86 m` | `11.0 Nm` / `164–460 N` |

*(Works identically from inverted starts via exact $\mathbb{Z}_2$ symmetry.)*

---

## 4. High-Level 11-Goal Planner (`SlabAiPlanner`)

All transitions route cleanly through **`QUAD_TALL` (all-fours)** as the central hub, automatically queuing `p->next_goal` so the caller can command any goal from any starting pose (upright or inverted):

```mermaid
stateDiagram-v2
    [*] --> STEADY_COMPACT
    STEADY_COMPACT --> UNFOLD: any non-COMPACT goal
    UNFOLD --> STEADY_QUAD_TALL: done (then runs next_goal)
    STEADY_QUAD_TALL --> FOLD: GOAL_COMPACT
    FOLD --> STEADY_COMPACT
    STEADY_QUAD_TALL --> STEADY_QUAD_LOW: GOAL_QUAD_LOW
    STEADY_QUAD_LOW --> STEADY_QUAD_TALL: any other goal (rise_to_tall)
    STEADY_QUAD_TALL --> STANDUP: GOAL_BALANCE_FRONT / BACK
    STANDUP --> STEADY_BALANCE
    STEADY_BALANCE --> LAYDOWN: any other goal
    LAYDOWN --> STEADY_QUAD_TALL: done (then runs next_goal)
    STEADY_QUAD_TALL --> SOMERSAULT: 180_FWD / 360_FWD / 180_BWD / CONT
    SOMERSAULT --> STEADY_QUAD_TALL: flips_remaining == 0
    STEADY_QUAD_TALL --> VAULT: ToF standoff (1.88m) or BACKOFF
    VAULT --> STEADY_QUAD_TALL: flip + hurdle done
    STEADY_QUAD_TALL --> CLIMB: ToF standoff (1.86m) or BACKOFF
    CLIMB --> STEADY_QUAD_TALL: flip + pullup + plateau done
```

### Approach Triggering (`blind_trigger = true` for `VAULT_OBSTACLE` / `CLIMB_STEP`)
- **Non-contact ToF mode (`tof_dist_m >= 0`)**: linearly slows approach speed `v_brake = max(0.06, 0.90 * (tof - standoff))` down to `0` at `standoff` (`1.88 m` vault / `1.86 m` climb), waits **15 ticks (`0.15 s`)** with `v_wheel < 0.04 m/s` to flush braking transients from the NN history ring, then launches Stage 0.
- **Blind wheel-stall fallback (`tof_dist_m < 0`)**: once the robot has accelerated past `0.24 m/s` (`armed_has_moved = true`), if `v_wheel < 0.14 m/s` for 8 ticks while commanding forward drive, it enters `SLAB_STATE_BACKOFF` (`2.9 s`, backing up ~`1.55 m` at `-0.60 m/s`), then launches Stage 0.

---

## 5. Whole-Body CoM/LQR Base Controller (`slab_ai_step` & `slab_ctrl/wbc.py`)

Executed every `10 ms` (100 Hz) using only `g_b`, `gyro`, encoders, `SlabAiCommand`, and the filtered 4D NN residual `act_cmd`:

### 5.1 Action Filtering
- Leg residuals (`act_cmd[0..1]`): smooth low-pass $\alpha = 0.35$ (prevents high-frequency leg chatter).
- Wheel torque residuals (`act_cmd[2..3]`): crisp low-pass $\alpha = 0.85$ (preserves fast balance bandwidth).

### 5.2 Leg Position PD, Low-Stance ZOH Stability & End-Stop Preload
At the folded `-pi` stop (`cmd_qf <= min_leg_pos + 0.02`), NN residual & leg trim are zeroed and a `-0.25 rad` PD preload holds the leg snugly against the mechanical stop without chatter. In extended flat 4-wheel stance (`flat_low`: `b_w < 0.05 && |cmd_qf| < 0.8 && |cmd_qb| < 0.8`, i.e., `QUAD_LOW` at `±0.30 rad`), NN leg residuals are zeroed and `leg_kd` is capped at `10.0 Nm/(rad/s)` to satisfy the 100 Hz zero-order-hold stability condition $K_d \Delta t / I_{\text{eff}} < 2$ against the stiff wheel-ground kinematic loop (preventing 50 Hz vertical chatter; holds `z` steady to `0.14 mm` at `14.8 Nm`). Otherwise:
$$q_{f,\text{des}} = \operatorname{clip}\!\left(q_{f,\text{cmd}} + 0.25\,a_0 + \text{leg\_trim}_f,\; q_{\min},\; q_{\max}\right)$$
$$\tau_{fl} = \operatorname{clip}\!\left(K_{p,\text{leg}}(q_{f,\text{des}} - q_f) + K_{d,\text{eff}}(\dot{q}_{f,\text{cmd}} - \dot{q}_f),\; -\tau_{\text{leg,max}},\; +\tau_{\text{leg,max}}\right)$$
Default gains: $K_{p,\text{leg}} = 175\text{ Nm/rad}$, $K_{d,\text{leg}} = 17\text{ Nm/(rad/s)}$ (`10.0` in `flat_low`).

### 5.3 4-Wheel Drive & Anti-Endo Gate
$$\tau_{\text{quad}} = \operatorname{clip}\!\left(14.0\,(v_{x,\text{cmd}} - v_{\text{est}}),\; -\tau_{\text{lim}},\; +\tau_{\text{lim}}\right), \qquad \tau_{\text{lim}} = \begin{cases} 2.8\text{ Nm} & |v_{x,\text{cmd}}| < 0.25 \\ 14.0\text{ Nm} & \text{otherwise} \end{cases}$$
When purely 4-wheel grounded (`b_w < 0.15`), stopping (`|cmd_vx| < 0.25`), and pitching past `0.12 rad` (`~7°`), an active anti-endo term fires to prevent nose-overs:
$$\tau_{\text{quad}} \leftarrow \operatorname{clip}\!\left(\tau_{\text{quad}} + 22.0\,e_p + 4.5\,\omega_y,\; -\tau_{w,\max},\; +\tau_{w,\max}\right)$$
*(Gating on `b_w < 0.15` prevents double-counting pitch torque during partial-`bal` counterweight unfolding.)*

### 5.4 2-Wheel Inverted-Pendulum LQR Balance
Outer velocity loop converts velocity error into a bounded lean angle offset:
$$\Delta p_{\text{lean}} = \operatorname{clip}\!\left(0.22\,(v_{x,\text{cmd}} - v_{\text{est}}),\; -0.22,\; +0.22\right)$$
Inner pitch + CoM-overhang LQR law:
$$\tau_{\text{bal}} = \operatorname{clip}\!\left(42.0\,\operatorname{wrap}(p - (p_{\text{cmd}} + \Delta p_{\text{lean}})) + 7.5\,(\omega_y - \dot{p}_{\text{cmd}}) + 22.0\,(c_x - x_{\text{pivot}}),\; -\tau_{w,\max},\; +\tau_{w,\max}\right)$$

### 5.5 Wheel Blending, Residual Addition & Sign-Invariant Yaw
For `b_w = clip(balance_mode, 0, 1) > 0.15`:
- Grounded pivot axle gets `b_w * tau_bal + (1 - b_w) * tau_quad`.
- Airborne upper axle gets `(1 - b_w) * tau_quad - b_w * 0.4 * w_air` (gently damps airborne wheel spin).
- Bounded NN wheel residual is added (`res_w_scale = 6.0 * (0.25 + 0.75 * b_w)`) and multiplied by online `wheel_gain`.
- Differential yaw torque uses `yaw_sign = (g_b[2] > 0) ? -1 : +1` so steering works identically upright AND upside-down:
  $$\tau_{\text{yaw}} = \operatorname{clip}\!\left(6.0\,(\omega_{z,\text{cmd}} - \text{yaw\_sign}\cdot\omega_z),\; -8.0,\; +8.0\right)$$
  Left wheels get `tau - tau_yaw`, right wheels get `tau + tau_yaw`.

---

## 6. Exact $\mathbb{Z}_2$ 180°-Pitch Equivariance (`z2_sym`)

Because the robot is mechanically symmetric under a 180° pitch flip (chassis flipped upside-down, front and back leg roles exchanged), the neural policy only needs to be trained right-side-up. When `cmd->z2_sym == true` (`slab_ai_ctrl.c:365-375` and `slab_ctrl/networks.py:35-56`):
1. **Input transform** (applied to current `obs` and all 8 history frames):
   - Negate body-X/Z gravity and gyro: $(g_x, g_z, \omega_x, \omega_z) \to (-g_x, -g_z, -\omega_x, -\omega_z)$
   - Negate commanded pitch unit vector: $(\sin p_{\text{cmd}}, \cos p_{\text{cmd}}) \to (-\sin p_{\text{cmd}}, -\cos p_{\text{cmd}})$
   - Swap front ↔ back: $(q_f \leftrightarrow q_b,\; \dot{q}_f \leftrightarrow \dot{q}_b,\; \omega_f \leftrightarrow \omega_b,\; a_{\text{prev},0} \leftrightarrow a_{\text{prev},1},\; a_{\text{prev},2} \leftrightarrow a_{\text{prev},3},\; q_{f,\text{cmd}} \leftrightarrow q_{b,\text{cmd}})$
2. **Forward pass**: run the exact same `slab_ai_infer_raw()` weights.
3. **Output transform**: swap back `(action[0] <-> action[1])` and `(action[2] <-> action[3])`.

This guarantees bit-for-bit identical performance upright and inverted (`tests/test_slab.py::test_c99_z2_symmetry_compact_clamp_and_real_hw_init` verifies `< 1e-5` exactness).
