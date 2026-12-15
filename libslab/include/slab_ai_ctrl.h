#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// Neural architecture dimensions (must match slab_sim/env.py & slab_ctrl/networks.py)
#define SLAB_AI_OBS_DIM 24
#define SLAB_AI_PROPRIO_DIM 16
#define SLAB_AI_HIST_LEN 8
#define SLAB_AI_HIST_STRIDE 2
#define SLAB_AI_HIST_RING (SLAB_AI_HIST_LEN * SLAB_AI_HIST_STRIDE)
#define SLAB_AI_HIST_FLAT (SLAB_AI_HIST_LEN * SLAB_AI_PROPRIO_DIM)
#define SLAB_AI_LATENT_DIM 8
#define SLAB_AI_ACT_DIM 4

typedef enum {
    SLAB_AI_MODE_COMPACT = 0,
    SLAB_AI_MODE_QUAD_TALL = 1,
    SLAB_AI_MODE_QUAD_LOW = 2,
    SLAB_AI_MODE_QUAD_INVERTED = 3,
    SLAB_AI_MODE_BALANCE_FRONT = 4,
    SLAB_AI_MODE_BALANCE_BACK = 5,
    SLAB_AI_MODE_SOMERSAULT_FWD = 6,
    SLAB_AI_MODE_SOMERSAULT_BWD = 7,
} SlabAiMode;

typedef enum {
    SLAB_GOAL_COMPACT = 0,
    SLAB_GOAL_QUAD_LOW = 1,
    SLAB_GOAL_QUAD_TALL = 2,
    SLAB_GOAL_BALANCE_FRONT = 3,
    SLAB_GOAL_BALANCE_BACK = 4,
    SLAB_GOAL_SOMERSAULT_180_FWD = 5,
    SLAB_GOAL_SOMERSAULT_360_FWD = 6,
    SLAB_GOAL_SOMERSAULT_180_BWD = 7,
    SLAB_GOAL_VAULT_OBSTACLE = 8,
    SLAB_GOAL_CLIMB_STEP = 9,
    SLAB_GOAL_SOMERSAULT_CONT = 10,
} SlabPlannerGoal;

typedef enum {
    SLAB_STATE_STEADY = 0,
    SLAB_STATE_UNFOLD = 1,
    SLAB_STATE_FOLD = 2,
    SLAB_STATE_STANDUP = 3,
    SLAB_STATE_LAYDOWN = 4,
    SLAB_STATE_SOMERSAULT = 5,
    SLAB_STATE_VAULT = 6,
    SLAB_STATE_CLIMB = 7,
    SLAB_STATE_BACKOFF = 8,
} SlabPlannerState;

typedef struct {
    float cmd_vx;        // desired forward linear velocity (m/s)
    float cmd_wz;        // desired yaw angular velocity (rad/s)
    float cmd_pitch;     // desired body pitch (rad, continuous)
    float cmd_pitch_dot; // desired body pitch rate feedforward (rad/s)
    float cmd_qf;        // desired front leg angle (rad)
    float cmd_qb;        // desired back leg angle (rad)
    float balance_mode;  // 0.0 = 4-wheel grounded, 1.0 = 2-wheel dynamic balance
    int8_t pivot_hint;   // 0 = auto, +1 = front axle, -1 = back axle
    bool z2_sym;         // true when starting upside-down (exact 180-deg Z2 policy symmetry)
    float cmd_qdf;       // desired front leg velocity feedforward (rad/s)
    float cmd_qdb;       // desired back leg velocity feedforward (rad/s)
} SlabAiCommand;

typedef struct {
    // Raw 100 Hz sensor readings (MPU6050 quaternion/gyro + ODrive CAN encoders)
    float quat[4];       // [qw, qx, qy, qz] in REP-103 body frame
    float gyro[3];       // [wx, wy, wz] body-frame angular velocity (rad/s)
    float q_f, q_b;      // leg angles (rad)
    float qd_f, qd_b;    // leg angular velocities (rad/s)
    float w_fl, w_fr, w_bl, w_br;  // wheel angular velocities (rad/s)
} SlabAiSensors;

typedef struct {
    float leg_pos_target[2];  // [front_leg, back_leg] target angle (rad)
    float leg_torque[2];      // [front_leg, back_leg] PD torque (Nm)
    float wheel_torque[4];    // [fl, fr, bl, br] wheel torque (Nm)
    float raw_action[SLAB_AI_ACT_DIM];
    float latent[SLAB_AI_LATENT_DIM];
} SlabAiOutput;

typedef struct {
    // Slow online self-tuning parameters (persistable to ESP32 NVS flash)
    float pitch_trim;    // learned static IMU/CoM equilibrium bias (rad)
    float wheel_gain;    // learned wheel torque multiplier [0.75, 1.40]
    float leg_trim_f;    // learned stationary front-leg droop trim (rad)
    float leg_trim_b;    // learned stationary back-leg droop trim (rad)
    float vel_lpf;
    float effort_lpf;
    bool enable_online_adapt;
} SlabOnlineTrim;

typedef struct {
    float proprio_ring[SLAB_AI_HIST_RING][SLAB_AI_PROPRIO_DIM];
    int ring_head;
    bool ring_initialized;
    uint32_t tick;
    float prev_action[SLAB_AI_ACT_DIM];
    float filt_action[SLAB_AI_ACT_DIM];
    float last_latent[SLAB_AI_LATENT_DIM];
    SlabOnlineTrim trim;
    // Physical & actuator parameters (URDF_SPEC by default; call slab_ai_init_real_hw() for hardware)
    float half_body_length, leg_length, leg_com_x, leg_com_z;
    float leg_mass, wheel_pair_mass, total_mass, wheel_radius;
    float min_leg_pos, max_leg_pos;
    float leg_kp, leg_kd, leg_max_torque, wheel_max_torque, yaw_kp;
} SlabAiController;

typedef struct {
    int32_t goal;             // active SlabPlannerGoal
    int32_t next_goal;        // queued SlabPlannerGoal after reaching QUAD_TALL (-1 if none)
    int32_t armed_goal;       // armed VAULT_OBSTACLE / CLIMB_STEP trigger (-1 if none)
    int32_t state;            // active SlabPlannerState
    float cur_qf, cur_qb, cur_pitch;
    bool inverted;            // true when chassis is upside-down (pitch ~ pi)
    bool z2_sym;              // latched Z2 parity for current maneuver
    bool support_front;       // true for logical front support, false for back
    bool armed_has_moved;
    int32_t t, dur, stage, flips_remaining, flip_dir, stall_ticks;
    float step_height;
    float balance_pitch_offset;
    float balance_arm_offset;
    float pos_odom;           // wheel-encoder anchor displacement for in-place 4<->2 transitions (m)
    float start_qf, start_qb; // latched starting leg angles for smooth laydown entry (zero step jump)
    float start_pitch, start_vx; // latched IMU pitch & wheel speed for direct-equilibrium deceleration laydown
    char phase_label[32];
} SlabAiPlanner;

// --- Low-level adaptive controller (WBC + RMA/DreamWaQ NN + online self-tuning) ---
void slab_ai_init(SlabAiController* ctrl);
void slab_ai_init_real_hw(SlabAiController* ctrl);
void slab_ai_reset(SlabAiController* ctrl, bool reset_trim);
void slab_ai_infer_raw(const float obs[SLAB_AI_OBS_DIM],
                       const float history[SLAB_AI_HIST_FLAT],
                       float out_action[SLAB_AI_ACT_DIM],
                       float out_latent[SLAB_AI_LATENT_DIM]);
void slab_ai_step(SlabAiController* ctrl,
                  const SlabAiSensors* sensors,
                  const SlabAiCommand* cmd,
                  SlabAiOutput* out);

// --- High-level motion planner (kinematics + C^2 primitives + ToF/blind vault & step climb) ---
void slab_planner_reset(SlabAiPlanner* p, const SlabAiController* ctrl, SlabAiMode initial_mode);
void slab_planner_set_goal(SlabAiPlanner* p, SlabPlannerGoal goal, float step_height, bool blind_trigger);
// Advance planner by one 100 Hz tick; pass tof_dist_m < 0.0f to use blind wheel-stall fallback.
// Returns true when maneuver is complete / steady at target.
bool slab_planner_step(SlabAiPlanner* p,
                       const SlabAiController* ctrl,
                       const SlabAiSensors* sensors,
                       float vx_cmd,
                       float wz_cmd,
                       float tof_dist_m,
                       SlabAiCommand* out_cmd);

// --- Full standalone ESP32 100 Hz tick: runs planner + adaptive controller end-to-end ---
bool slab_ctrl_tick(SlabAiController* ctrl,
                    SlabAiPlanner* planner,
                    const SlabAiSensors* sensors,
                    float vx_cmd,
                    float wz_cmd,
                    float tof_dist_m,
                    SlabAiOutput* out);

#ifdef __cplusplus
}
#endif
