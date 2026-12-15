#include "slab_ai_ctrl.h"
#include "slab_nn_weights.h"

#include <math.h>
#include <string.h>

#define SLAB_PI 3.14159265358979323846f
#define SLAB_HALF_PI 1.57079632679489661923f
#define SLAB_DT 0.01f

static inline float clampf(float x, float lo, float hi) {
    return x < lo ? lo : (x > hi ? hi : x);
}

static inline float eluf(float x) {
    return x > 0.0f ? x : (expf(x) - 1.0f);
}

static inline float wrap_anglef(float a) {
    while (a > SLAB_PI) a -= 2.0f * SLAB_PI;
    while (a <= -SLAB_PI) a += 2.0f * SLAB_PI;
    return a;
}

// C^2 smoothstep (zero velocity and zero acceleration at x=0 and x=1)
static inline float quinticf(float x) {
    x = clampf(x, 0.0f, 1.0f);
    return x * x * x * (10.0f + x * (-15.0f + 6.0f * x));
}

static inline void swapf(float* a, float* b) {
    float tmp = *a;
    *a = *b;
    *b = tmp;
}

static void set_label(char dst[32], const char* src) {
    size_t n = strlen(src);
    if (n > 31) n = 31;
    memcpy(dst, src, n);
    dst[n] = '\0';
}

// ---------------------------------------------------------------------------
// 1. Planar Kinematics, Static-CoM Equilibrium Solver, & C^2 Motion Primitives
// ---------------------------------------------------------------------------

typedef struct {
    float fa_x, fa_z, ba_x, ba_z, com_x, com_z;
} PlanarKin;

static PlanarKin planar_kin(const SlabAiController* c, float pitch, float qf, float qb) {
    const float cp = cosf(pitch), sp = sinf(pitch);
    const float L = c->half_body_length, l = c->leg_length;
    const float lcx = c->leg_com_x, lcz = c->leg_com_z;
    const float cf = cosf(qf), sf = sinf(qf);
    const float cb = cosf(qb), sb = sinf(qb);

    // Body-frame axle and leg-CoM coordinates (matches slab.xml leg axis 0 -1 0)
    const float fx_b = L + l * cf, fz_b = l * sf;
    const float bx_b = -L - l * cb, bz_b = -l * sb;
    const float flx_b = L + lcx * cf - lcz * sf, flz_b = lcx * sf + lcz * cf;
    const float blx_b = -L - lcx * cb + lcz * sb, blz_b = -lcx * sb - lcz * cb;

    PlanarKin k;
    k.fa_x = cp * fx_b + sp * fz_b;
    k.fa_z = -sp * fx_b + cp * fz_b;
    k.ba_x = cp * bx_b + sp * bz_b;
    k.ba_z = -sp * bx_b + cp * bz_b;
    const float fl_x = cp * flx_b + sp * flz_b, fl_z = -sp * flx_b + cp * flz_b;
    const float bl_x = cp * blx_b + sp * blz_b, bl_z = -sp * blx_b + cp * blz_b;

    const float ml = c->leg_mass, mw2 = c->wheel_pair_mass, inv_m = 1.0f / c->total_mass;
    k.com_x = (ml * fl_x + mw2 * k.fa_x + ml * bl_x + mw2 * k.ba_x) * inv_m;
    k.com_z = (ml * fl_z + mw2 * k.fa_z + ml * bl_z + mw2 * k.ba_z) * inv_m;
    return k;
}

// Solve for support leg angle q_sup placing total CoM directly above the grounded support axle
static float eq_support_leg(const SlabAiController* c, float pitch, float upper_q, bool support_front) {
    float best_q = support_front ? -SLAB_HALF_PI : SLAB_HALF_PI;
    float best_err = 1e9f;
    const float q_lo = c->min_leg_pos + 0.05f;
    const float q_hi = c->max_leg_pos - 0.05f;
    const int n_grid = 73;

    float cand_q[73], cand_e[73];
    int n_cand = 0;
    for (int i = 0; i < n_grid; ++i) {
        const float q = q_lo + (q_hi - q_lo) * ((float)i / (float)(n_grid - 1));
        const PlanarKin k = planar_kin(c, pitch, support_front ? q : upper_q, support_front ? upper_q : q);
        const float ax = support_front ? k.fa_x : k.ba_x;
        const float az = support_front ? k.fa_z : k.ba_z;
        const float oz = support_front ? k.ba_z : k.fa_z;
        if (az < k.com_z - 0.05f && az <= oz + 0.05f) {
            const float dx = k.com_x - ax;
            cand_q[n_cand] = q;
            cand_e[n_cand] = dx;
            n_cand++;
            if (fabsf(dx) < best_err) {
                best_err = fabsf(dx);
                best_q = q;
            }
        }
    }
    // Refine first sign change via 18-step bisection (<0.001 rad accuracy)
    for (int i = 0; i < n_cand - 1; ++i) {
        if (cand_e[i] * cand_e[i + 1] <= 0.0f) {
            float lo = cand_q[i], hi = cand_q[i + 1], e0 = cand_e[i];
            for (int it = 0; it < 18; ++it) {
                const float mid = 0.5f * (lo + hi);
                const PlanarKin km = planar_kin(c, pitch, support_front ? mid : upper_q, support_front ? upper_q : mid);
                const float em = km.com_x - (support_front ? km.fa_x : km.ba_x);
                if (e0 * em <= 0.0f) {
                    hi = mid;
                } else {
                    lo = mid;
                    e0 = em;
                }
            }
            return 0.5f * (lo + hi);
        }
    }
    return best_q;
}

typedef struct {
    float pitch, qf, qb, bal;
} RefPose;

// Collision-free C^2 fold trajectory (used u: 1->0 for QUAD_TALL -> COMPACT)
static RefPose ref_fold(const SlabAiController* c, float phase, bool inv) {
    const float u = clampf(phase, 0.0f, 1.0f);
    const float q_min = c->min_leg_pos, p_peak = 1.18f;
    float p_can, q_sup, q_trail, bal;
    if (u <= 0.36f) {
        p_can = p_peak * quinticf(fminf(1.0f, u / 0.14f));
        q_trail = q_min;
        const float q_eq = eq_support_leg(c, p_can, q_trail, true);
        const float w = quinticf(fminf(1.0f, u / 0.21f));
        q_sup = (1.0f - w) * q_min + w * q_eq;
        bal = quinticf(fminf(1.0f, u / 0.11f));
    } else if (u <= 0.68f) {
        const float t = quinticf((u - 0.36f) / 0.32f);
        p_can = p_peak;
        q_trail = (1.0f - t) * q_min + t * SLAB_HALF_PI;
        q_sup = eq_support_leg(c, p_can, q_trail, true);
        bal = 1.0f;
    } else {
        const float t = quinticf((u - 0.68f) / 0.32f);
        p_can = p_peak * (1.0f - t);
        q_trail = SLAB_HALF_PI;
        const float q_eq = eq_support_leg(c, p_can, q_trail, true);
        const float w_end = quinticf(fmaxf(0.0f, (t - 0.65f) / 0.35f));
        q_sup = (1.0f - w_end) * q_eq + w_end * (-SLAB_HALF_PI);
        bal = 1.0f - quinticf(fmaxf(0.0f, (t - 0.76f) / 0.24f));
    }
    RefPose r = {wrap_anglef(inv ? (SLAB_PI + p_can) : p_can), inv ? q_trail : q_sup, inv ? q_sup : q_trail, bal};
    return r;
}

// Continuous strictly-monotone level-height unfold (COMPACT (-pi,-pi) -> QUAD_TALL (-pi/2,+pi/2)):
// sweeps back leg overhead in one smooth C^2 curve, then mirrors both legs symmetrically so the chassis rises
// level with zero premature lift, zero mid-unfold pause, and <100 N resting ground force.
static RefPose ref_unfold_cw(const SlabAiController* c, float phase, bool inv) {
    const float u = clampf(phase, 0.0f, 1.0f);
    const float q_min = c->min_leg_pos;
    const float s_b = quinticf(powf(fminf(1.0f, u / 0.95f), 0.78f));
    const float q_trail = (1.0f - s_b) * q_min + s_b * SLAB_HALF_PI;
    const float q_start = -0.10f;
    float q_sup = q_min;
    if (q_trail > q_start) {
        const float r = (q_trail - q_start) / (SLAB_HALF_PI - q_start);
        q_sup = q_min + SLAB_HALF_PI * r;
    }
    RefPose res = {wrap_anglef(inv ? SLAB_PI : 0.0f), inv ? q_trail : q_sup, inv ? q_sup : q_trail, 0.0f};
    return res;
}

static RefPose ref_standup(const SlabAiController* c, float phase, bool support_front, bool inv) {
    const float u = clampf(phase, 0.0f, 1.0f);
    const float s = quinticf(u);
    const float t_tuck = (u > 0.16f) ? quinticf((u - 0.16f) / 0.84f) : 0.0f;
    const float w_eq = quinticf(fminf(1.0f, u / 0.24f));
    const float sgn = support_front ? 1.0f : -1.0f;
    const float p_can = sgn * s * 1.30f;
    const float q_trail = (1.0f - t_tuck) * (sgn * SLAB_HALF_PI) + t_tuck * (sgn * 1.98f);
    const float q_eq = eq_support_leg(c, p_can, q_trail, support_front);
    const float q_sup = (1.0f - w_eq) * (-sgn * SLAB_HALF_PI) + w_eq * q_eq;
    const float qf = support_front ? q_sup : q_trail;
    const float qb = support_front ? q_trail : q_sup;
    RefPose r = {wrap_anglef(inv ? (SLAB_PI + p_can) : p_can), inv ? qb : qf, inv ? qf : qb, w_eq};
    return r;
}

// Unclamped-equilibrium C^2 180-deg somersault (q_sup capped at 2.24 rad < max_leg_pos for low wheel torque)
static RefPose ref_somersault_ex(const SlabAiController* c, float phase, int dir, bool inv, float q_mid, float q_land) {
    const float u = clampf(phase, 0.0f, 1.0f);
    const float bal = (u < 0.14f) ? quinticf(u / 0.14f) : ((u > 0.90f) ? (1.0f - quinticf((u - 0.90f) / 0.10f)) : 1.0f);
    float p_can, q_sup, q_trail;
    if (u <= 0.45f) {
        p_can = SLAB_HALF_PI * quinticf(u / 0.45f);
        const float t_tuck = (u > 0.15f) ? quinticf((u - 0.15f) / 0.30f) : 0.0f;
        q_trail = (1.0f - t_tuck) * SLAB_HALF_PI + t_tuck * 1.98f;
        const float q_eq = eq_support_leg(c, p_can, q_trail, true);
        const float w = quinticf(fminf(1.0f, u / 0.15f));
        q_sup = (1.0f - w) * (-SLAB_HALF_PI) + w * q_eq;
    } else if (u <= 0.80f) {
        const float t = quinticf((u - 0.45f) / 0.35f);
        p_can = SLAB_HALF_PI + 0.35f * SLAB_PI * t;
        q_trail = (1.0f - t) * 1.98f + t * q_mid;
        q_sup = fminf(eq_support_leg(c, p_can, q_trail, true), 2.24f);
    } else {
        const float t = quinticf((u - 0.80f) / 0.20f);
        p_can = 0.85f * SLAB_PI + 0.15f * SLAB_PI * t;
        q_trail = (1.0f - t) * q_mid + t * q_land;
        const float q_eq = fminf(eq_support_leg(c, p_can, q_trail, true), 2.24f);
        const float w_end = quinticf(fmaxf(0.0f, (t - 0.35f) / 0.65f));
        q_sup = (1.0f - w_end) * q_eq + w_end * SLAB_HALF_PI;
    }
    float pitch, qf, qb;
    if (!inv && dir >= 0) {
        pitch = p_can; qf = q_sup; qb = q_trail;
    } else if (inv && dir >= 0) {
        pitch = SLAB_PI + p_can; qf = q_trail; qb = q_sup;
    } else if (!inv && dir < 0) {
        pitch = -p_can; qf = -q_trail; qb = -q_sup;
    } else {
        pitch = SLAB_PI - p_can; qf = -q_sup; qb = -q_trail;
    }
    RefPose r = {wrap_anglef(pitch), clampf(qf, c->min_leg_pos, c->max_leg_pos),
                 clampf(qb, c->min_leg_pos, c->max_leg_pos), bal};
    return r;
}

// Single-wave continuous 180-deg somersault with zero mid-flip stops and q_sup capped at 2.05 rad
// (well inside +2.356 rad stop so the body never bounces backward to rebalance mid-flip)
static RefPose ref_somersault_smooth(const SlabAiController* c, float phase, int dir, bool inv,
                                     bool cont_in, bool cont_out) {
    const float u = clampf(phase, 0.0f, 1.0f);
    float p_can;
    if (cont_in && cont_out) {
        p_can = SLAB_PI * (u - 0.05f * sinf(2.0f * SLAB_PI * u));
    } else if (!cont_in && cont_out) {
        p_can = SLAB_PI * (0.5f * (1.0f - cosf(SLAB_PI * u)) - 0.10f * sinf(SLAB_PI * u) * u);
    } else {
        p_can = SLAB_PI * 0.5f * (1.0f - cosf(SLAB_PI * u));
    }
    // Gentle clearance tuck (u=0.14..0.34) followed by one long unhurried sweep (u=0.34..0.96)
    float q_trail;
    if (u <= 0.14f) {
        q_trail = SLAB_HALF_PI;
    } else if (u <= 0.34f) {
        const float t = quinticf((u - 0.14f) / 0.20f);
        q_trail = (1.0f - t) * SLAB_HALF_PI + t * 1.80f;
    } else if (u <= 0.96f) {
        const float t = quinticf((u - 0.34f) / 0.62f);
        q_trail = (1.0f - t) * 1.80f + t * (-SLAB_HALF_PI);
    } else {
        q_trail = -SLAB_HALF_PI;
    }
    const float q_eq = fminf(eq_support_leg(c, p_can, q_trail, true), 2.05f);
    float q_sup = q_eq;
    if (u < 0.18f) {
        const float w = quinticf(u / 0.18f);
        q_sup = (1.0f - w) * (-SLAB_HALF_PI) + w * q_eq;
    } else if (u > 0.80f) {
        const float w = quinticf((u - 0.80f) / 0.20f);
        q_sup = (1.0f - w) * q_eq + w * SLAB_HALF_PI;
    }
    const float bal = (u < 0.12f) ? quinticf(u / 0.12f) : ((u > 0.90f) ? (1.0f - quinticf((u - 0.90f) / 0.10f)) : 1.0f);
    float pitch, qf, qb;
    if (!inv && dir >= 0) {
        pitch = p_can; qf = q_sup; qb = q_trail;
    } else if (inv && dir >= 0) {
        pitch = SLAB_PI + p_can; qf = q_trail; qb = q_sup;
    } else if (!inv && dir < 0) {
        pitch = -p_can; qf = -q_trail; qb = -q_sup;
    } else {
        pitch = SLAB_PI - p_can; qf = -q_sup; qb = -q_trail;
    }
    RefPose r = {wrap_anglef(pitch), clampf(qf, c->min_leg_pos, c->max_leg_pos),
                 clampf(qb, c->min_leg_pos, c->max_leg_pos), bal};
    return r;
}

// Non-somersault back-wheelie front-wheel lift (places front wheels past obstacle or onto step plateau upright)
static RefPose ref_front_lift_s0(const SlabAiController* c, float phase, bool inv,
                                 float p_lift, float qf_lift, float qf_land) {
    const float u = clampf(phase, 0.0f, 1.0f);
    const float bell = powf(fmaxf(0.0f, sinf(SLAB_PI * u)), 1.25f);
    const float p_can = -p_lift * bell;
    float qf;
    if (u <= 0.45f) {
        const float r = quinticf(u / 0.45f);
        qf = (1.0f - r) * (-SLAB_HALF_PI) + r * qf_lift;
    } else if (u <= 0.90f) {
        const float r = quinticf((u - 0.45f) / 0.45f);
        qf = (1.0f - r) * qf_lift + r * qf_land;
    } else {
        qf = qf_land;
    }
    const float q_eq = eq_support_leg(c, p_can, qf, false);
    float qb;
    if (u < 0.22f) {
        const float w = quinticf(u / 0.22f);
        qb = (1.0f - w) * SLAB_HALF_PI + w * (q_eq - 0.10f);
    } else if (u > 0.82f) {
        const float w = quinticf((u - 0.82f) / 0.18f);
        qb = (1.0f - w) * (q_eq - 0.10f) + w * SLAB_HALF_PI;
    } else {
        qb = q_eq - 0.10f;
    }
    qb = clampf(qb, c->min_leg_pos + 0.05f, c->max_leg_pos - 0.05f);
    const float bal = fminf(1.0f, 1.8f * bell);
    RefPose r = {wrap_anglef(inv ? (SLAB_PI + p_can) : p_can), inv ? qb : qf, inv ? qf : qb, bal};
    return r;
}

// Balanced 2-wheel hurdle step-over to lift the trailing leg cleanly over an obstacle without ramming it
static RefPose ref_vault_hurdle(const SlabAiController* c, float phase, float q_land_start, float p_hurdle, bool inv) {
    const float u = clampf(phase, 0.0f, 1.0f);
    const float s = sinf(SLAB_PI * u);
    const float bell = powf(fmaxf(0.0f, s), 1.3f);
    const float p_can = p_hurdle * bell;
    const float q_trail = (u > 0.14f && u < 0.86f)
                              ? (SLAB_HALF_PI + (1.98f - SLAB_HALF_PI) * sinf(SLAB_PI * (u - 0.14f) / 0.72f))
                              : SLAB_HALF_PI;
    const float q_eq = eq_support_leg(c, p_can, q_trail, true);
    float q_lead = q_eq;
    if (u < 0.20f) {
        const float w = quinticf(u / 0.20f);
        q_lead = (1.0f - w) * q_land_start + w * q_eq;
    } else if (u > 0.82f) {
        const float w = quinticf((u - 0.82f) / 0.18f);
        q_lead = (1.0f - w) * q_eq + w * (-SLAB_HALF_PI);
    }
    q_lead = clampf(q_lead, c->min_leg_pos + 0.05f, c->max_leg_pos - 0.05f);
    const float bal = fminf(1.0f, 1.8f * bell);
    RefPose r = {wrap_anglef(inv ? (SLAB_PI + p_can) : p_can), inv ? q_trail : q_lead, inv ? q_lead : q_trail, bal};
    return r;
}

// ---------------------------------------------------------------------------
// 2. Neural Inference (RMA/DreamWaQ Encoder + Compact Residual Actor)
// ---------------------------------------------------------------------------

static void linear_layer(const float* in, int in_dim, const float* weight, const float* bias,
                         float* out, int out_dim, bool use_tanh) {
    for (int o = 0; o < out_dim; ++o) {
        const float* w_row = weight + o * in_dim;
        float acc = bias[o];
        for (int i = 0; i < in_dim; ++i) acc += w_row[i] * in[i];
        out[o] = use_tanh ? tanhf(acc) : eluf(acc);
    }
}

void slab_ai_infer_raw(const float obs[SLAB_AI_OBS_DIM], const float history[SLAB_AI_HIST_FLAT],
                       float out_action[SLAB_AI_ACT_DIM], float out_latent[SLAB_AI_LATENT_DIM]) {
    float enc_h1[SLAB_NN_ENC_H1], enc_h2[SLAB_NN_ENC_H2], latent[SLAB_AI_LATENT_DIM];
    linear_layer(history, SLAB_AI_HIST_FLAT, SLAB_W_ENC_FC1, SLAB_B_ENC_FC1, enc_h1, SLAB_NN_ENC_H1, false);
    linear_layer(enc_h1, SLAB_NN_ENC_H1, SLAB_W_ENC_FC2, SLAB_B_ENC_FC2, enc_h2, SLAB_NN_ENC_H2, false);
    linear_layer(enc_h2, SLAB_NN_ENC_H2, SLAB_W_ENC_OUT, SLAB_B_ENC_OUT, latent, SLAB_AI_LATENT_DIM, true);

    float actor_in[SLAB_AI_OBS_DIM + SLAB_AI_LATENT_DIM], act_h1[SLAB_NN_ACT_H1], act_h2[SLAB_NN_ACT_H2];
    memcpy(actor_in, obs, sizeof(float) * SLAB_AI_OBS_DIM);
    memcpy(actor_in + SLAB_AI_OBS_DIM, latent, sizeof(float) * SLAB_AI_LATENT_DIM);
    linear_layer(actor_in, SLAB_AI_OBS_DIM + SLAB_AI_LATENT_DIM, SLAB_W_ACT_FC1, SLAB_B_ACT_FC1, act_h1, SLAB_NN_ACT_H1, false);
    linear_layer(act_h1, SLAB_NN_ACT_H1, SLAB_W_ACT_FC2, SLAB_B_ACT_FC2, act_h2, SLAB_NN_ACT_H2, false);
    linear_layer(act_h2, SLAB_NN_ACT_H2, SLAB_W_ACT_MEAN, SLAB_B_ACT_MEAN, out_action, SLAB_AI_ACT_DIM, true);

    if (out_latent) memcpy(out_latent, latent, sizeof(float) * SLAB_AI_LATENT_DIM);
}

// ---------------------------------------------------------------------------
// 3. Low-Level Adaptive Controller (WBC + Residual NN + Online Trim Observer)
// ---------------------------------------------------------------------------

void slab_ai_init(SlabAiController* ctrl) {
    memset(ctrl, 0, sizeof(*ctrl));
    ctrl->half_body_length = 0.20f;
    ctrl->leg_length = 0.346667f;
    ctrl->leg_com_x = 0.1500f;
    ctrl->leg_com_z = 0.0195f;
    ctrl->leg_mass = 1.4620f;
    ctrl->wheel_pair_mass = 3.6350f;
    ctrl->total_mass = 17.4142f;
    ctrl->wheel_radius = 0.0825f;
    ctrl->min_leg_pos = -SLAB_PI;
    ctrl->max_leg_pos = 0.75f * SLAB_PI;
    ctrl->leg_kp = 175.0f;
    ctrl->leg_kd = 17.0f;
    ctrl->leg_max_torque = 110.0f;
    ctrl->wheel_max_torque = 18.0f;
    ctrl->yaw_kp = 6.0f;
    ctrl->trim.wheel_gain = 1.0f;
    ctrl->trim.enable_online_adapt = true;
}

void slab_ai_init_real_hw(SlabAiController* ctrl) {
    slab_ai_init(ctrl);
    ctrl->half_body_length = 0.190f;
    ctrl->leg_length = 0.294f;
    ctrl->leg_com_x = 0.135f;
    ctrl->leg_com_z = 0.015f;
    ctrl->leg_mass = 1.55f;
    ctrl->wheel_pair_mass = 3.80f;
    ctrl->total_mass = 18.50f;
    ctrl->leg_max_torque = 100.0f;
}

void slab_ai_reset(SlabAiController* ctrl, bool reset_trim) {
    memset(ctrl->proprio_ring, 0, sizeof(ctrl->proprio_ring));
    memset(ctrl->prev_action, 0, sizeof(ctrl->prev_action));
    memset(ctrl->filt_action, 0, sizeof(ctrl->filt_action));
    memset(ctrl->last_latent, 0, sizeof(ctrl->last_latent));
    ctrl->ring_head = 0;
    ctrl->ring_initialized = false;
    ctrl->tick = 0;
    if (reset_trim) {
        bool en = ctrl->trim.enable_online_adapt;
        memset(&ctrl->trim, 0, sizeof(ctrl->trim));
        ctrl->trim.wheel_gain = 1.0f;
        ctrl->trim.enable_online_adapt = en;
    }
}

static void projected_gravity_f(const float q[4], float g[3]) {
    const float w = q[0], x = q[1], y = q[2], z = q[3];
    g[0] = -2.0f * (x * z - w * y);
    g[1] = -2.0f * (y * z + w * x);
    g[2] = -(1.0f - 2.0f * (x * x + y * y));
}

static void z2_flip_proprio_f(float p[SLAB_AI_PROPRIO_DIM]) {
    p[0] = -p[0]; p[2] = -p[2]; p[3] = -p[3]; p[5] = -p[5];
    swapf(&p[6], &p[7]); swapf(&p[8], &p[9]); swapf(&p[10], &p[11]);
    swapf(&p[12], &p[13]); swapf(&p[14], &p[15]);
}

void slab_ai_step(SlabAiController* ctrl, const SlabAiSensors* s,
                  const SlabAiCommand* cmd, SlabAiOutput* out) {
    float g_b[3];
    projected_gravity_f(s->quat, g_b);

    // Apply slow online pitch equilibrium trim (rotates perceived pitch by -pitch_trim)
    if (fabsf(ctrl->trim.pitch_trim) > 1e-6f) {
        const float c = cosf(ctrl->trim.pitch_trim), sn = sinf(ctrl->trim.pitch_trim);
        const float gx = g_b[0], gz = g_b[2];
        g_b[0] = c * gx + sn * gz;
        g_b[2] = -sn * gx + c * gz;
    }

    const float wf = 0.5f * (s->w_fl + s->w_fr);
    const float wb = 0.5f * (s->w_bl + s->w_br);
    float proprio[SLAB_AI_PROPRIO_DIM] = {
        g_b[0], g_b[1], g_b[2],
        s->gyro[0] * 0.25f, s->gyro[1] * 0.25f, s->gyro[2] * 0.25f,
        s->q_f / SLAB_PI, s->q_b / SLAB_PI, s->qd_f / 6.0f, s->qd_b / 6.0f,
        wf / 25.0f, wb / 25.0f,
        ctrl->prev_action[0], ctrl->prev_action[1], ctrl->prev_action[2], ctrl->prev_action[3],
    };

    // Push proprio frame into strided ring buffer
    if (!ctrl->ring_initialized) {
        for (int i = 0; i < SLAB_AI_HIST_RING; ++i) memcpy(ctrl->proprio_ring[i], proprio, sizeof(proprio));
        ctrl->ring_head = SLAB_AI_HIST_RING - 1;
        ctrl->ring_initialized = true;
    } else {
        ctrl->ring_head = (ctrl->ring_head + 1) % SLAB_AI_HIST_RING;
        memcpy(ctrl->proprio_ring[ctrl->ring_head], proprio, sizeof(proprio));
    }

    float history[SLAB_AI_HIST_FLAT];
    for (int k = 0; k < SLAB_AI_HIST_LEN; ++k) {
        const int idx = (ctrl->ring_head - k * SLAB_AI_HIST_STRIDE + SLAB_AI_HIST_RING * 2) % SLAB_AI_HIST_RING;
        memcpy(history + k * SLAB_AI_PROPRIO_DIM, ctrl->proprio_ring[idx], sizeof(proprio));
    }

    // Build 24D observation with singularity-free S^1 pitch error
    const float gn = sqrtf(g_b[0] * g_b[0] + g_b[2] * g_b[2]) + 1e-6f;
    const float sp = g_b[0] / gn, cp = -g_b[2] / gn;
    const float sc = sinf(cmd->cmd_pitch), cc = cosf(cmd->cmd_pitch);
    float obs[SLAB_AI_OBS_DIM];
    memcpy(obs, proprio, sizeof(proprio));
    obs[16] = clampf(cmd->cmd_vx / 2.0f, -1.5f, 1.5f);
    obs[17] = sc; obs[18] = cc;
    obs[19] = sp * cc - cp * sc; obs[20] = cp * cc + sp * sc;
    obs[21] = cmd->cmd_qf / SLAB_PI; obs[22] = cmd->cmd_qb / SLAB_PI;
    obs[23] = cmd->balance_mode;

    // Optional Z2 180-deg pitch equivariance maps inverted observations -> canonical upright frame
    float action[SLAB_AI_ACT_DIM];
    if (cmd->z2_sym) {
        z2_flip_proprio_f(obs);
        obs[17] = -obs[17]; obs[18] = -obs[18];
        swapf(&obs[21], &obs[22]);
        for (int k = 0; k < SLAB_AI_HIST_LEN; ++k) z2_flip_proprio_f(history + k * SLAB_AI_PROPRIO_DIM);
    }
    slab_ai_infer_raw(obs, history, action, ctrl->last_latent);
    if (cmd->z2_sym) {
        swapf(&action[0], &action[1]);
        swapf(&action[2], &action[3]);
    }

    // Smooth leg filter (alpha=0.35) + crisp wheel torque filter (alpha=0.85)
    for (int i = 0; i < 2; ++i) ctrl->filt_action[i] += 0.35f * (action[i] - ctrl->filt_action[i]);
    for (int i = 2; i < 4; ++i) ctrl->filt_action[i] += 0.85f * (action[i] - ctrl->filt_action[i]);
    const float* act_cmd = ctrl->filt_action;

    // Whole-Body CoM/LQR Base Controller (exact mirror of slab_ctrl/wbc.py)
    const float est_pitch = atan2f(g_b[0], -g_b[2]);
    const PlanarKin kin = planar_kin(ctrl, est_pitch, s->q_f, s->q_b);
    const bool front_low = kin.fa_z < kin.ba_z - 0.04f;
    const bool back_low = kin.ba_z < kin.fa_z - 0.04f;
    bool use_front = true;
    float v_est = 0.5f * (wf + wb) * ctrl->wheel_radius;
    if (cmd->pivot_hint == 1 || (cmd->pivot_hint == 0 && front_low)) {
        use_front = true; v_est = wf * ctrl->wheel_radius;
    } else if (cmd->pivot_hint == -1 || (cmd->pivot_hint == 0 && back_low)) {
        use_front = false; v_est = wb * ctrl->wheel_radius;
    }

    // Leg PD targets + balance-gated residual offset (+-0.25*b_w rad, zero in pure 4W mode to prevent wiggle);
    // at folded -pi stop, zero residual & apply -0.25 rad end-stop preload
    const float b_w = clampf(cmd->balance_mode, 0.0f, 1.0f);
    // In extended low 4-wheel stance, zero NN leg residual and use 100 Hz ZOH-stable leg damping
    // (prevents asymmetric floor-fighting and 50 Hz Nyquist chatter against the closed wheel-ground loop)
    const bool flat_low = (b_w < 0.05f) && (fabsf(cmd->cmd_qf) < 0.8f) && (fabsf(cmd->cmd_qb) < 0.8f);
    const float leg_res = flat_low ? 0.0f : 0.25f;
    const float leg_kd_eff = flat_low ? fminf(ctrl->leg_kd, 10.0f) : ctrl->leg_kd;
    const bool f_stop = (cmd->cmd_qf <= ctrl->min_leg_pos + 0.02f);
    const bool b_stop = (cmd->cmd_qb <= ctrl->min_leg_pos + 0.02f);
    const float qf_des = clampf(cmd->cmd_qf + (f_stop ? 0.0f : (leg_res * act_cmd[0] + ctrl->trim.leg_trim_f)),
                                ctrl->min_leg_pos, ctrl->max_leg_pos);
    const float qb_des = clampf(cmd->cmd_qb + (b_stop ? 0.0f : (leg_res * act_cmd[1] + ctrl->trim.leg_trim_b)),
                                ctrl->min_leg_pos, ctrl->max_leg_pos);
    const float tau_fl = clampf(ctrl->leg_kp * ((qf_des - (f_stop ? 0.25f : 0.0f)) - s->q_f) +
                                leg_kd_eff * (cmd->cmd_qdf - s->qd_f),
                                -ctrl->leg_max_torque, ctrl->leg_max_torque);
    const float tau_bl = clampf(ctrl->leg_kp * ((qb_des - (b_stop ? 0.25f : 0.0f)) - s->q_b) +
                                leg_kd_eff * (cmd->cmd_qdb - s->qd_b),
                                -ctrl->leg_max_torque, ctrl->leg_max_torque);

    // 4-wheel speed regulator + anti-endo stabilization (only when purely 4-wheel grounded)
    const float quad_lim = (fabsf(cmd->cmd_vx) < 0.25f) ? 2.8f : 14.0f;
    float tau_quad = clampf(14.0f * (cmd->cmd_vx - v_est), -quad_lim, quad_lim);
    const float quad_perr = wrap_anglef(est_pitch - cmd->cmd_pitch);
    if (b_w < 0.15f && fabsf(quad_perr) > 0.12f && fabsf(cmd->cmd_vx) < 0.25f) {
        tau_quad = clampf(tau_quad + 22.0f * quad_perr + 4.5f * s->gyro[1], -ctrl->wheel_max_torque, ctrl->wheel_max_torque);
    }

    // 2-wheel LQR inverted-pendulum balance torque
    const float lean_off = clampf(0.22f * (cmd->cmd_vx - v_est), -0.22f, 0.22f);
    const float com_dx = kin.com_x - (use_front ? kin.fa_x : kin.ba_x);
    const float tau_bal = clampf(42.0f * wrap_anglef(est_pitch - (cmd->cmd_pitch + lean_off)) +
                                 7.5f * (s->gyro[1] - cmd->cmd_pitch_dot) + 22.0f * com_dx,
                                 -ctrl->wheel_max_torque, ctrl->wheel_max_torque);

    float tau_wf = tau_quad, tau_wb = tau_quad;
    if (b_w > 0.15f) {
        if (cmd->pivot_hint == 1 || (cmd->pivot_hint == 0 && front_low)) {
            tau_wf = b_w * tau_bal + (1.0f - b_w) * tau_quad;
            tau_wb = (1.0f - b_w) * tau_quad - b_w * 0.4f * wb;
        } else if (cmd->pivot_hint == -1 || (cmd->pivot_hint == 0 && back_low)) {
            tau_wb = b_w * tau_bal + (1.0f - b_w) * tau_quad;
            tau_wf = (1.0f - b_w) * tau_quad - b_w * 0.4f * wf;
        } else {
            tau_wf = tau_wb = b_w * tau_bal + (1.0f - b_w) * tau_quad;
        }
    }

    const float res_w_scale = 6.0f * (0.25f + 0.75f * b_w);
    tau_wf = (tau_wf + res_w_scale * act_cmd[2]) * ctrl->trim.wheel_gain;
    tau_wb = (tau_wb + res_w_scale * act_cmd[3]) * ctrl->trim.wheel_gain;
    const float yaw_sign = (g_b[2] > 0.0f) ? -1.0f : 1.0f;
    const float tau_yaw = clampf(ctrl->yaw_kp * (cmd->cmd_wz - yaw_sign * s->gyro[2]), -8.0f, 8.0f);

    out->leg_pos_target[0] = qf_des; out->leg_pos_target[1] = qb_des;
    out->leg_torque[0] = tau_fl;     out->leg_torque[1] = tau_bl;
    out->wheel_torque[0] = clampf(tau_wf - tau_yaw, -ctrl->wheel_max_torque, ctrl->wheel_max_torque);
    out->wheel_torque[1] = clampf(tau_wf + tau_yaw, -ctrl->wheel_max_torque, ctrl->wheel_max_torque);
    out->wheel_torque[2] = clampf(tau_wb - tau_yaw, -ctrl->wheel_max_torque, ctrl->wheel_max_torque);
    out->wheel_torque[3] = clampf(tau_wb + tau_yaw, -ctrl->wheel_max_torque, ctrl->wheel_max_torque);
    memcpy(out->raw_action, action, sizeof(action));
    memcpy(out->latent, ctrl->last_latent, sizeof(ctrl->last_latent));

    // Slow bounded online self-tuning observer (frozen during agile maneuvers)
    if (ctrl->trim.enable_online_adapt) {
        const float effort = (use_front ? tau_wf : tau_wb) / ctrl->wheel_max_torque;
        ctrl->trim.vel_lpf += 0.05f * ((v_est - cmd->cmd_vx) - ctrl->trim.vel_lpf);
        ctrl->trim.effort_lpf += 0.05f * (effort - ctrl->trim.effort_lpf);
        const bool quasi_static = fabsf(cmd->cmd_pitch_dot) < 0.10f && fabsf(cmd->cmd_vx) < 0.30f;
        if (quasi_static && cmd->balance_mode > 0.5f && fabsf(s->gyro[1]) < 0.45f &&
            fabsf(quad_perr) < 0.22f && fabsf(v_est - cmd->cmd_vx) < 1.8f) {
            const float res = clampf(ctrl->trim.vel_lpf, -0.45f, 0.45f);
            if (fabsf(res) > 0.05f) {
                const float eff_res = res - ((res > 0.0f) ? 0.05f : -0.05f);
                ctrl->trim.pitch_trim = clampf(ctrl->trim.pitch_trim - 0.045f * eff_res * SLAB_DT, -0.175f, 0.175f);
            }
            if (fabsf(quad_perr) > 0.04f && fabsf(effort) > 0.15f) {
                const float grad = fminf(1.0f, fabsf(quad_perr) * 2.5f) - 0.35f;
                ctrl->trim.wheel_gain = clampf(ctrl->trim.wheel_gain + 0.05f * grad * SLAB_DT, 0.75f, 1.40f);
            }
        }
        if (quasi_static && cmd->balance_mode < 0.5f && fabsf(s->gyro[1]) < 0.5f && fabsf(v_est) < 0.15f &&
            !f_stop && !b_stop) {
            ctrl->trim.leg_trim_f = clampf(ctrl->trim.leg_trim_f + 0.08f * (qf_des - s->q_f) * SLAB_DT, -0.18f, 0.18f);
            ctrl->trim.leg_trim_b = clampf(ctrl->trim.leg_trim_b + 0.08f * (qb_des - s->q_b) * SLAB_DT, -0.18f, 0.18f);
        }
    }

    memcpy(ctrl->prev_action, action, sizeof(action));
    ctrl->tick++;
}

// ---------------------------------------------------------------------------
// 4. High-Level Stateful 100 Hz Planner (Full Mission Autonomy in Pure C99)
// ---------------------------------------------------------------------------

// Use low-profile upright front-lift for moderate heights; automatically escalate taller obstacles/steps to somersault.
static bool use_front_lift(const SlabAiPlanner* p, SlabPlannerGoal goal) {
    if (goal == SLAB_GOAL_VAULT_OBSTACLE) return p->step_height <= 0.185f;
    if (goal == SLAB_GOAL_CLIMB_STEP) return p->step_height <= 0.205f;
    return false;
}

static void start_goal_from_quad(SlabAiPlanner* p, SlabPlannerGoal goal) {
    p->goal = (int32_t)goal;
    p->next_goal = -1;
    p->t = 0;
    p->stage = 0;
    p->z2_sym = p->inverted;
    if (goal == SLAB_GOAL_COMPACT) {
        p->state = SLAB_STATE_FOLD; p->dur = 420; set_label(p->phase_label, "fold_to_compact");
    } else if (goal == SLAB_GOAL_QUAD_LOW) {
        p->state = SLAB_STATE_STEADY; set_label(p->phase_label, "quad_low");
    } else if (goal == SLAB_GOAL_QUAD_TALL) {
        p->state = SLAB_STATE_STEADY; set_label(p->phase_label, "quad_tall");
    } else if (goal == SLAB_GOAL_BALANCE_FRONT || goal == SLAB_GOAL_BALANCE_BACK) {
        p->support_front = (goal == SLAB_GOAL_BALANCE_FRONT);
        p->state = SLAB_STATE_STANDUP; p->dur = 260; p->pos_odom = 0.0f;
        set_label(p->phase_label, p->support_front ? "standup_front" : "standup_back");
    } else if (goal == SLAB_GOAL_SOMERSAULT_180_FWD || goal == SLAB_GOAL_SOMERSAULT_360_FWD ||
               goal == SLAB_GOAL_SOMERSAULT_180_BWD || goal == SLAB_GOAL_SOMERSAULT_CONT) {
        p->state = SLAB_STATE_SOMERSAULT; p->dur = 380;
        p->flips_remaining = (goal == SLAB_GOAL_SOMERSAULT_CONT) ? 4 : ((goal == SLAB_GOAL_SOMERSAULT_360_FWD) ? 2 : 1);
        p->flip_dir = (goal == SLAB_GOAL_SOMERSAULT_180_BWD) ? -1 : 1;
        set_label(p->phase_label, goal == SLAB_GOAL_SOMERSAULT_CONT ? "somersault_cont_720"
                                  : (goal == SLAB_GOAL_SOMERSAULT_360_FWD ? "somersault_360_fwd"
                                     : (goal == SLAB_GOAL_SOMERSAULT_180_BWD ? "somersault_180_bwd" : "somersault_180_fwd")));
    } else if (goal == SLAB_GOAL_VAULT_OBSTACLE) {
        p->state = SLAB_STATE_VAULT;
        set_label(p->phase_label, use_front_lift(p, goal) ? "front_lift_obstacle" : "vault_obstacle_flip");
    } else if (goal == SLAB_GOAL_CLIMB_STEP) {
        p->state = SLAB_STATE_CLIMB;
        set_label(p->phase_label, use_front_lift(p, goal) ? "front_lift_step" : "climb_step_flip");
    }
}

static RefPose quad_target(const SlabAiPlanner* p, const SlabAiController* c, SlabPlannerGoal goal) {
    const float pitch = p->inverted ? SLAB_PI : 0.0f;
    if (goal == SLAB_GOAL_COMPACT) {
        RefPose r = {pitch, c->min_leg_pos, c->min_leg_pos, 0.0f}; return r;
    }
    if (goal == SLAB_GOAL_QUAD_LOW) {
        RefPose r = {pitch, p->inverted ? 0.30f : -0.30f, p->inverted ? -0.30f : 0.30f, 0.0f}; return r;
    }
    RefPose r = {pitch, p->inverted ? SLAB_HALF_PI : -SLAB_HALF_PI, p->inverted ? -SLAB_HALF_PI : SLAB_HALF_PI, 0.0f};
    return r;
}

static void fill_cmd(SlabAiCommand* out, float pitch, float pdot, float qf, float qb,
                     float vx, float wz, float bal, int8_t piv, bool z2) {
    out->cmd_vx = vx; out->cmd_wz = wz; out->cmd_pitch = pitch; out->cmd_pitch_dot = pdot;
    out->cmd_qf = qf; out->cmd_qb = qb; out->cmd_qdf = 0.0f; out->cmd_qdb = 0.0f;
    out->balance_mode = bal; out->pivot_hint = piv; out->z2_sym = z2;
}

static void slew_to_quad(SlabAiPlanner* p, RefPose targ, float vx, float wz, SlabAiCommand* out) {
    const float max_dq = 2.2f * SLAB_DT;
    p->cur_qf += clampf(targ.qf - p->cur_qf, -max_dq, max_dq);
    p->cur_qb += clampf(targ.qb - p->cur_qb, -max_dq, max_dq);
    p->cur_pitch = targ.pitch;
    fill_cmd(out, p->cur_pitch, 0.0f, p->cur_qf, p->cur_qb, vx, wz, 0.0f, 0, p->z2_sym);
}

void slab_planner_reset(SlabAiPlanner* p, const SlabAiController* ctrl, SlabAiMode initial_mode) {
    memset(p, 0, sizeof(*p));
    p->goal = (int32_t)SLAB_GOAL_QUAD_TALL;
    if (initial_mode == SLAB_AI_MODE_COMPACT) p->goal = (int32_t)SLAB_GOAL_COMPACT;
    else if (initial_mode == SLAB_AI_MODE_QUAD_LOW) p->goal = (int32_t)SLAB_GOAL_QUAD_LOW;
    else if (initial_mode == SLAB_AI_MODE_BALANCE_FRONT) p->goal = (int32_t)SLAB_GOAL_BALANCE_FRONT;
    else if (initial_mode == SLAB_AI_MODE_BALANCE_BACK) p->goal = (int32_t)SLAB_GOAL_BALANCE_BACK;

    p->next_goal = -1;
    p->armed_goal = -1;
    p->state = SLAB_STATE_STEADY;
    p->inverted = (initial_mode == SLAB_AI_MODE_QUAD_INVERTED);
    p->z2_sym = p->inverted;
    p->support_front = (initial_mode != SLAB_AI_MODE_BALANCE_BACK);
    p->dur = 220;
    p->flip_dir = 1;
    p->step_height = 0.16f;
    set_label(p->phase_label, "ready");

    if (initial_mode == SLAB_AI_MODE_BALANCE_FRONT || initial_mode == SLAB_AI_MODE_BALANCE_BACK) {
        const RefPose r = ref_standup(ctrl, 1.0f, initial_mode == SLAB_AI_MODE_BALANCE_FRONT, false);
        p->cur_pitch = r.pitch; p->cur_qf = r.qf; p->cur_qb = r.qb;
    } else {
        const RefPose r = quad_target(p, ctrl, (SlabPlannerGoal)p->goal);
        p->cur_pitch = r.pitch; p->cur_qf = r.qf; p->cur_qb = r.qb;
    }
}

void slab_planner_set_goal(SlabAiPlanner* p, SlabPlannerGoal goal, float step_height, bool blind_trigger) {
    p->step_height = step_height;
    if (blind_trigger && (goal == SLAB_GOAL_VAULT_OBSTACLE || goal == SLAB_GOAL_CLIMB_STEP)) {
        slab_planner_set_goal(p, SLAB_GOAL_QUAD_TALL, step_height, false);
        p->armed_goal = (int32_t)goal;
        p->armed_has_moved = false;
        p->stall_ticks = 0;
        set_label(p->phase_label, goal == SLAB_GOAL_VAULT_OBSTACLE ? "approach_obstacle" : "approach_step");
        return;
    }
    p->armed_goal = -1;
    p->stall_ticks = 0;
    if (p->state == SLAB_STATE_STEADY && p->goal == (int32_t)goal) return;

    if (p->state == SLAB_STATE_STEADY &&
        (p->goal == (int32_t)SLAB_GOAL_BALANCE_FRONT || p->goal == (int32_t)SLAB_GOAL_BALANCE_BACK)) {
        p->state = SLAB_STATE_LAYDOWN; p->t = 0; p->dur = 280; p->pos_odom = 0.0f; p->z2_sym = p->inverted;
        p->start_qf = p->cur_qf; p->start_qb = p->cur_qb; p->start_pitch = p->cur_pitch; p->start_vx = 0.0f;
        p->next_goal = (int32_t)goal;
        set_label(p->phase_label, p->support_front ? "laydown_front" : "laydown_back");
        return;
    }
    if (p->state == SLAB_STATE_STEADY && p->goal == (int32_t)SLAB_GOAL_COMPACT) {
        p->state = SLAB_STATE_UNFOLD; p->t = 0; p->dur = 350; p->z2_sym = p->inverted;
        p->next_goal = (goal == SLAB_GOAL_QUAD_TALL) ? -1 : (int32_t)goal;
        set_label(p->phase_label, "unfold_from_compact");
        return;
    }
    if (p->state == SLAB_STATE_STEADY && p->goal == (int32_t)SLAB_GOAL_QUAD_LOW) {
        p->goal = (int32_t)SLAB_GOAL_QUAD_TALL;
        p->next_goal = (goal == SLAB_GOAL_QUAD_TALL) ? -1 : (int32_t)goal;
        set_label(p->phase_label, "rise_to_tall");
        return;
    }
    start_goal_from_quad(p, goal);
}

bool slab_planner_step(SlabAiPlanner* p, const SlabAiController* ctrl, const SlabAiSensors* s,
                       float vx_cmd, float wz_cmd, float tof_dist_m, SlabAiCommand* out) {
    const float wf = 0.5f * (s->w_fl + s->w_fr);
    const float wb = 0.5f * (s->w_bl + s->w_br);
    const float v_wheel = fminf(fabsf(wf), fabsf(wb)) * ctrl->wheel_radius;

    // 0. Approach detection for obstacle vault / step climb (ToF non-contact or blind stall fallback)
    if (p->armed_goal >= 0 && p->state == SLAB_STATE_STEADY && p->goal == (int32_t)SLAB_GOAL_QUAD_TALL) {
        const SlabPlannerGoal ag = (SlabPlannerGoal)p->armed_goal;
        const bool fl = use_front_lift(p, ag);
        if (tof_dist_m >= 0.0f) {
            const float standoff = fl ? ((ag == SLAB_GOAL_VAULT_OBSTACLE) ? 0.82f : 0.74f)
                                      : ((ag == SLAB_GOAL_VAULT_OBSTACLE) ? 1.88f : 1.86f);
            if (tof_dist_m <= standoff) {
                vx_cmd = 0.0f;
            } else {
                const float v_brake = fmaxf(0.06f, 0.90f * (tof_dist_m - standoff));
                vx_cmd = fminf(vx_cmd, fminf(0.50f, v_brake));
            }
            if (tof_dist_m <= standoff + 0.02f && v_wheel < 0.04f) {
                if (++p->stall_ticks >= 15) {
                    p->armed_goal = -1;
                    p->stall_ticks = 0;
                    start_goal_from_quad(p, ag);
                }
            } else {
                p->stall_ticks = 0;
            }
        } else {
            vx_cmd = fminf(vx_cmd, 0.50f);
            if (v_wheel > 0.24f) p->armed_has_moved = true;
            if (p->armed_has_moved && vx_cmd > 0.25f && v_wheel < 0.14f) p->stall_ticks++;
            else p->stall_ticks = (p->stall_ticks > 2) ? (p->stall_ticks - 2) : 0;
            if (p->stall_ticks >= 8) {
                p->next_goal = p->armed_goal;
                p->armed_goal = -1; p->armed_has_moved = false; p->stall_ticks = 0;
                p->state = SLAB_STATE_BACKOFF; p->t = 0;
                p->dur = fl ? ((ag == SLAB_GOAL_VAULT_OBSTACLE) ? 105 : 120) : 290;
                set_label(p->phase_label, "blind_contact_backoff");
            }
        }
    }

    // 1. Clean backoff (blind no-ToF fallback: backs off to launch standoff for front-lift or somersault)
    if (p->state == SLAB_STATE_BACKOFF) {
        p->t++;
        const int32_t drive_ticks = p->dur - 35;
        slew_to_quad(p, quad_target(p, ctrl, SLAB_GOAL_QUAD_TALL), (p->t <= drive_ticks) ? -0.60f : 0.0f, 0.0f, out);
        if (p->t >= p->dur) start_goal_from_quad(p, p->next_goal >= 0 ? (SlabPlannerGoal)p->next_goal : SLAB_GOAL_QUAD_TALL);
        return false;
    }

    // 2. Collision-free counterweight unfold (COMPACT -> QUAD_TALL) or fold (QUAD_TALL -> COMPACT)
    if (p->state == SLAB_STATE_UNFOLD || p->state == SLAB_STATE_FOLD) {
        p->t++;
        const bool is_unfold = (p->state == SLAB_STATE_UNFOLD);
        const float u = is_unfold ? fminf(1.0f, (float)p->t / (float)p->dur)
                                  : fmaxf(0.0f, 1.0f - (float)p->t / (float)p->dur);
        const float u2 = is_unfold ? fminf(1.0f, u + 0.01f) : fmaxf(0.0f, u - 0.01f);
        const RefPose r = is_unfold ? ref_unfold_cw(ctrl, u, p->inverted) : ref_fold(ctrl, u, p->inverted);
        const RefPose r2 = is_unfold ? ref_unfold_cw(ctrl, u2, p->inverted) : ref_fold(ctrl, u2, p->inverted);
        const float pdot = wrap_anglef(r2.pitch - r.pitch) / (0.01f * (float)p->dur * SLAB_DT);
        p->cur_qf = r.qf; p->cur_qb = r.qb; p->cur_pitch = r.pitch;
        const int8_t piv = (r.bal > 0.05f) ? (p->inverted ? -1 : 1) : 0;
        bool done = false;
        if (p->t >= p->dur) {
            p->state = SLAB_STATE_STEADY;
            p->goal = (int32_t)(is_unfold ? SLAB_GOAL_QUAD_TALL : SLAB_GOAL_COMPACT);
            set_label(p->phase_label, is_unfold ? "quad_tall" : "compact");
            done = (p->next_goal < 0);
        }
        fill_cmd(out, r.pitch, pdot, r.qf, r.qb, 0.0f, 0.0f, r.bal, piv, p->z2_sym);
        return done;
    }

    // 3. Steady 4-wheel grounded or 2-wheel upright balancing (with encoder position-hold when vx_cmd == 0)
    if (p->state == SLAB_STATE_STEADY) {
        p->z2_sym = p->inverted;
        if (p->goal == (int32_t)SLAB_GOAL_BALANCE_FRONT || p->goal == (int32_t)SLAB_GOAL_BALANCE_BACK) {
            const RefPose base = ref_standup(ctrl, 1.0f, p->support_front, p->inverted);
            const bool phys_front = (p->support_front != p->inverted);
            const float pitch = wrap_anglef(base.pitch + p->balance_pitch_offset);
            const float upper_q = clampf((phys_front ? base.qb : base.qf) + p->balance_arm_offset,
                                         ctrl->min_leg_pos + 0.1f, ctrl->max_leg_pos - 0.1f);
            const float droop_c = p->support_front ? 0.10f : -0.10f;
            float vx_eff = vx_cmd;
            float dq_x = 0.0f;
            if (fabsf(vx_cmd) < 0.05f) {
                const float v_piv = (phys_front ? wf : wb) * ctrl->wheel_radius;
                p->pos_odom = clampf(p->pos_odom + v_piv * SLAB_DT, -1.5f, 1.5f);
                dq_x = clampf(0.45f * p->pos_odom, -0.25f, 0.25f);
                vx_eff = clampf(-1.8f * p->pos_odom, -0.70f, 0.70f);
            } else {
                p->pos_odom = 0.0f;
            }
            const float sup_q = clampf(eq_support_leg(ctrl, pitch, upper_q, phys_front) + droop_c + dq_x,
                                       ctrl->min_leg_pos + 0.05f, ctrl->max_leg_pos - 0.05f);
            const float qf_t = phys_front ? sup_q : upper_q;
            const float qb_t = phys_front ? upper_q : sup_q;
            const float max_dq = 2.0f * SLAB_DT;
            p->cur_qf += clampf(qf_t - p->cur_qf, -max_dq, max_dq);
            p->cur_qb += clampf(qb_t - p->cur_qb, -max_dq, max_dq);
            p->cur_pitch = pitch;
            float wz_safe = wz_cmd;
            if (fabsf(vx_eff * wz_safe) > 0.55f) wz_safe *= 0.55f / fabsf(vx_eff * wz_safe);
            set_label(p->phase_label, p->support_front ? "balance_front" : "balance_back");
            fill_cmd(out, pitch, 0.0f, p->cur_qf, p->cur_qb, vx_eff, wz_safe, 1.0f, phys_front ? 1 : -1, p->z2_sym);
            return true;
        }
        const RefPose targ = quad_target(p, ctrl, (SlabPlannerGoal)p->goal);
        slew_to_quad(p, targ, vx_cmd, wz_cmd, out);
        const bool at_target = fabsf(p->cur_qf - targ.qf) < 0.02f && fabsf(p->cur_qb - targ.qb) < 0.02f &&
                               fabsf(s->q_f - targ.qf) < 0.32f && fabsf(s->q_b - targ.qb) < 0.32f;
        if (p->next_goal >= 0 && at_target) {
            start_goal_from_quad(p, (SlabPlannerGoal)p->next_goal);
            return false;
        }
        return at_target;
    }

    // 4. In-place 4->2 stand-up and direct-equilibrium wiggle-free 2->4 lay-down
    if (p->state == SLAB_STATE_STANDUP) {
        p->t++;
        const float u = fminf(1.0f, (float)p->t / (float)p->dur);
        const float u2 = fminf(1.0f, u + 0.01f);
        const RefPose r = ref_standup(ctrl, u, p->support_front, p->inverted);
        const RefPose r2 = ref_standup(ctrl, u2, p->support_front, p->inverted);
        const float pdot = wrap_anglef(r2.pitch - r.pitch) / (0.01f * (float)p->dur * SLAB_DT);
        const bool phys_front = (p->support_front != p->inverted);
        if (r.bal > 0.15f) {
            const float v_piv = (phys_front ? wf : wb) * ctrl->wheel_radius;
            p->pos_odom = clampf(p->pos_odom + v_piv * SLAB_DT, -1.5f, 1.5f);
        }
        const float w_dc = quinticf(fminf(1.0f, u / 0.24f));
        const float droop_c = (p->support_front ? 0.10f : -0.10f) * w_dc;
        const float dq_x = clampf(0.45f * p->pos_odom, -0.25f, 0.25f) * w_dc;
        const float qf_c = clampf(r.qf + (phys_front ? (droop_c + dq_x) : 0.0f), ctrl->min_leg_pos + 0.05f, ctrl->max_leg_pos - 0.05f);
        const float qb_c = clampf(r.qb + (phys_front ? 0.0f : (droop_c + dq_x)), ctrl->min_leg_pos + 0.05f, ctrl->max_leg_pos - 0.05f);
        const float qdf_ff = 0.85f * clampf((qf_c - p->cur_qf) / SLAB_DT, -2.5f, 2.5f);
        const float qdb_ff = 0.85f * clampf((qb_c - p->cur_qb) / SLAB_DT, -2.5f, 2.5f);
        p->cur_qf = qf_c; p->cur_qb = qb_c; p->cur_pitch = r.pitch;
        const float vx_hold = clampf(-1.8f * p->pos_odom, -0.70f, 0.70f) * r.bal;
        if (p->t >= p->dur) {
            p->state = SLAB_STATE_STEADY;
            set_label(p->phase_label, p->support_front ? "balance_front" : "balance_back");
        }
        const int8_t piv = (r.bal > 0.05f) ? (phys_front ? 1 : -1) : 0;
        fill_cmd(out, r.pitch, pdot, qf_c, qb_c, vx_hold, 0.0f, r.bal, piv, p->z2_sym);
        out->cmd_qdf = qdf_ff; out->cmd_qdb = qdb_ff;
        return p->state == SLAB_STATE_STEADY;
    }

    if (p->state == SLAB_STATE_LAYDOWN) {
        p->t++;
        const bool phys_front = (p->support_front != p->inverted);
        if (p->t == 1) {
            // Latch actual pitch & wheel velocity for seamless braking and zero step jump from arm-shifted driving
            float g_b[3];
            projected_gravity_f(s->quat, g_b);
            const float p_meas = atan2f(g_b[0], -g_b[2]);
            p->start_pitch = wrap_anglef(p_meas - (p->inverted ? SLAB_PI : 0.0f));
            p->start_vx = clampf((phys_front ? wf : wb) * ctrl->wheel_radius, -1.2f, 1.2f);
        }
        const float sgn = p->support_front ? 1.0f : -1.0f;
        const float u_prog = fminf(1.0f, (float)p->t / (float)p->dur);
        const float u_down = fmaxf(0.0f, (u_prog - 0.14f) / 0.86f);
        const float u_rem = 1.0f - u_down;
        const float s_down = quinticf(u_down);
        const float p_can = (1.0f - s_down) * p->start_pitch;
        const float u_d2 = fmaxf(0.0f, (fminf(1.0f, (float)(p->t + 2) / (float)p->dur) - 0.14f) / 0.86f);
        const float p_next = (1.0f - quinticf(u_d2)) * p->start_pitch;
        const float pdot = (p->t < p->dur) ? (wrap_anglef(p_next - p_can) / (2.0f * SLAB_DT)) : 0.0f;

        // Upper leg moves directly from latched start -> +-pi/2 while support leg tracks exact CoM equilibrium
        const float q_up_start = phys_front ? p->start_qb : p->start_qf;
        const float q_sup_start = phys_front ? p->start_qf : p->start_qb;
        const float q_up = (1.0f - s_down) * q_up_start + s_down * (sgn * SLAB_HALF_PI);
        const float bal = quinticf(fminf(1.0f, u_rem / 0.28f));
        const float q_eq = eq_support_leg(ctrl, p_can, q_up, p->support_front);
        const float w_eq = quinticf(fminf(1.0f, u_rem / 0.52f));
        const float w_in = quinticf(fminf(1.0f, u_prog / 0.16f));
        if (bal > 0.15f && u_prog > 0.14f) {
            const float v_piv = (phys_front ? wf : wb) * ctrl->wheel_radius;
            p->pos_odom = clampf(p->pos_odom + v_piv * SLAB_DT, -1.5f, 1.5f);
        }
        const float dq_x = clampf(0.06f * p->pos_odom, -0.20f, 0.20f) * w_eq;
        const float q_sup_eq = (1.0f - w_eq) * (-sgn * SLAB_HALF_PI) + w_eq * (q_eq + sgn * 0.10f + dq_x);
        const float q_sup = clampf((1.0f - w_in) * q_sup_start + w_in * q_sup_eq,
                                   ctrl->min_leg_pos + 0.05f, ctrl->max_leg_pos - 0.05f);
        const float qf_c = phys_front ? q_sup : q_up;
        const float qb_c = phys_front ? q_up : q_sup;
        const float qdf_ff = 0.55f * clampf((qf_c - p->cur_qf) / SLAB_DT, -2.5f, 2.5f);
        const float qdb_ff = 0.55f * clampf((qb_c - p->cur_qb) / SLAB_DT, -2.5f, 2.5f);
        const float pitch = wrap_anglef(p->inverted ? (SLAB_PI + p_can) : p_can);
        p->cur_qf = qf_c; p->cur_qb = qb_c; p->cur_pitch = pitch;
        const float vx_brake = p->start_vx * (1.0f - quinticf(fminf(1.0f, u_prog / 0.24f)));
        const float vx_hold = (u_prog > 0.14f) ? (clampf(-0.4f * p->pos_odom, -0.50f, 0.50f) * bal) : 0.0f;
        if (p->t >= p->dur + 35) {
            const SlabPlannerGoal nxt = p->next_goal >= 0 ? (SlabPlannerGoal)p->next_goal : SLAB_GOAL_QUAD_TALL;
            p->goal = (int32_t)SLAB_GOAL_QUAD_TALL; p->state = SLAB_STATE_STEADY; p->pos_odom = 0.0f;
            if (nxt != SLAB_GOAL_QUAD_TALL) start_goal_from_quad(p, nxt);
            else set_label(p->phase_label, "quad_tall");
        }
        const int8_t piv = (bal > 0.05f) ? (phys_front ? 1 : -1) : 0;
        fill_cmd(out, pitch, pdot, qf_c, qb_c, vx_brake + vx_hold, 0.0f, bal, piv, p->z2_sym);
        out->cmd_qdf = qdf_ff; out->cmd_qdb = qdb_ff;
        return (p->state == SLAB_STATE_STEADY) && (p->next_goal < 0);
    }

    // 5. Smooth single-wave 180-deg, 360-deg, or continuous multi-somersault (4x180 = 720 deg, zero mid-flip stops)
    if (p->state == SLAB_STATE_SOMERSAULT) {
        p->t++;
        const bool is_cont = (p->goal == (int32_t)SLAB_GOAL_SOMERSAULT_CONT);
        if (p->stage == 0) {
            const float u = fminf(1.0f, (float)p->t / (float)p->dur);
            const bool cont_in = is_cont && (p->flips_remaining < 4);
            const bool cont_out = is_cont && (p->flips_remaining > 1);
            const RefPose r = ref_somersault_smooth(ctrl, u, p->flip_dir, p->inverted, cont_in, cont_out);
            const RefPose r2 = ref_somersault_smooth(ctrl, fminf(1.0f, u + 0.01f), p->flip_dir, p->inverted, cont_in, cont_out);
            const float pdot = wrap_anglef(r2.pitch - r.pitch) / (0.01f * (float)p->dur * SLAB_DT);
            const int8_t piv = ((!p->inverted && p->flip_dir >= 0) || (p->inverted && p->flip_dir < 0)) ? 1 : -1;
            const bool z2 = p->z2_sym;
            p->cur_qf = r.qf; p->cur_qb = r.qb; p->cur_pitch = r.pitch;
            if (p->t >= p->dur) {
                p->inverted = !p->inverted; p->z2_sym = p->inverted;
                p->flips_remaining--; p->stage = 1; p->t = 0;
                set_label(p->phase_label, (is_cont && p->flips_remaining > 0) ? "somersault_cont_blend" : "somersault_settle");
            }
            fill_cmd(out, r.pitch, pdot, r.qf, r.qb, 0.0f, 0.0f, r.bal, piv, z2);
            return false;
        }
        const bool cont_handoff = is_cont && p->flips_remaining > 0;
        const int32_t settle_ticks = cont_handoff ? 12 : (is_cont ? 60 : 85);
        slew_to_quad(p, quad_target(p, ctrl, SLAB_GOAL_QUAD_TALL), cont_handoff ? 0.25f : 0.0f, 0.0f, out);
        if (p->t >= settle_ticks) {
            if (p->flips_remaining > 0) {
                p->z2_sym = p->inverted; p->stage = 0; p->t = 0;
                set_label(p->phase_label, is_cont ? "somersault_cont_720" : "somersault_360_fwd");
            } else {
                p->state = SLAB_STATE_STEADY; p->goal = (int32_t)SLAB_GOAL_QUAD_TALL;
                set_label(p->phase_label, "quad_tall");
                return true;
            }
        }
        return false;
    }

    // 6. Height-adaptive obstacle vault & step climb: upright front-lift for moderate heights, somersault for taller ones
    if (p->state == SLAB_STATE_VAULT || p->state == SLAB_STATE_CLIMB) {
        p->t++;
        const bool is_vault = (p->state == SLAB_STATE_VAULT);
        const bool fl = use_front_lift(p, (SlabPlannerGoal)p->goal);
        const float h = p->step_height;
        const float q_land = is_vault
                                 ? -0.50f
                                 : -asinf(clampf((ctrl->leg_length - h - (fl ? 0.04f : 0.05f)) / fmaxf(ctrl->leg_length, 0.1f),
                                                 fl ? -0.30f : 0.25f, 0.90f));
        if (p->stage == 0) {
            if (fl) {
                const float dur0 = 270.0f;
                const float u = fminf(1.0f, (float)p->t / dur0);
                const float u2 = fminf(1.0f, u + 0.01f);
                // Low-profile minimal-clearance lift (~28-33 deg pitch instead of sky-high wheelie)
                const float p_lift = is_vault ? 0.60f : fminf(0.62f, 0.36f + 0.85f * h);
                const float qf_lift = is_vault ? 0.05f : fminf(0.15f, -0.45f + 2.0f * h);
                const RefPose r = ref_front_lift_s0(ctrl, u, p->inverted, p_lift, qf_lift, q_land);
                const RefPose r2 = ref_front_lift_s0(ctrl, u2, p->inverted, p_lift, qf_lift, q_land);
                const float pdot = wrap_anglef(r2.pitch - r.pitch) / (0.01f * dur0 * SLAB_DT);
                const float qdf_ff = 0.80f * clampf((r.qf - p->cur_qf) / SLAB_DT, -3.5f, 3.5f);
                const float qdb_ff = 0.80f * clampf((r.qb - p->cur_qb) / SLAB_DT, -3.5f, 3.5f);
                const float vx_roll = is_vault
                                          ? ((u > 0.14f && u < 0.90f) ? (0.60f * sinf(SLAB_PI * (u - 0.14f) / 0.76f)) : 0.0f)
                                          : ((u > 0.20f && u < 0.90f) ? (0.46f * sinf(SLAB_PI * (u - 0.20f) / 0.70f)) : 0.0f);
                const int8_t piv = (r.bal > 0.05f) ? (p->inverted ? 1 : -1) : 0;
                p->cur_qf = r.qf; p->cur_qb = r.qb; p->cur_pitch = r.pitch;
                if ((float)p->t >= dur0) {
                    p->stage = 1; p->t = 0;
                    set_label(p->phase_label, is_vault ? "front_lift_obs_hurdle" : "front_lift_step_pull");
                }
                fill_cmd(out, r.pitch, pdot, r.qf, r.qb, vx_roll, 0.0f, r.bal, piv, p->z2_sym);
                out->cmd_qdf = qdf_ff; out->cmd_qdb = qdb_ff;
                return false;
            }
            const float dur0 = is_vault ? 360.0f : 340.0f;
            const float u = fminf(1.0f, (float)p->t / dur0);
            const float q_mid = is_vault ? 0.10f : -0.45f;
            const RefPose r = ref_somersault_ex(ctrl, u, 1, p->inverted, q_mid, q_land);
            const RefPose r2 = ref_somersault_ex(ctrl, fminf(1.0f, u + 0.01f), 1, p->inverted, q_mid, q_land);
            const float pdot = wrap_anglef(r2.pitch - r.pitch) / (0.01f * dur0 * SLAB_DT);
            const int8_t piv = p->inverted ? -1 : 1;
            const bool z2 = p->z2_sym;
            p->cur_qf = r.qf; p->cur_qb = r.qb; p->cur_pitch = r.pitch;
            if ((float)p->t >= dur0) {
                p->inverted = !p->inverted; p->z2_sym = p->inverted; p->stage = 1; p->t = 0;
                set_label(p->phase_label, is_vault ? "vault_obstacle_hurdle" : "climb_step_pullup");
            }
            fill_cmd(out, r.pitch, pdot, r.qf, r.qb, 0.0f, 0.0f, r.bal, piv, z2);
            return false;
        }
        if (is_vault) {
            const float dur1 = 240.0f;
            const float u = fminf(1.0f, (float)p->t / dur1);
            const float p_hurdle = fl ? fminf(1.24f, 1.00f + 0.85f * h) : 1.05f;
            const RefPose r = ref_vault_hurdle(ctrl, u, q_land, p_hurdle, p->inverted);
            const RefPose r2 = ref_vault_hurdle(ctrl, fminf(1.0f, u + 0.01f), q_land, p_hurdle, p->inverted);
            const float pdot = wrap_anglef(r2.pitch - r.pitch) / (0.01f * dur1 * SLAB_DT);
            const float vx_hurdle = (u > 0.15f) ? ((fl ? 0.90f : 0.88f) * sinf(SLAB_PI * (u - 0.15f) / 0.85f))
                                                : (fl ? 0.15f : 0.0f);
            const int8_t piv = (r.bal > 0.05f) ? (p->inverted ? -1 : 1) : 0;
            p->cur_qf = r.qf; p->cur_qb = r.qb; p->cur_pitch = r.pitch;
            fill_cmd(out, r.pitch, pdot, r.qf, r.qb, vx_hurdle, 0.0f, r.bal, piv, p->z2_sym);
            if ((float)p->t >= dur1) {
                p->state = SLAB_STATE_STEADY; p->goal = (int32_t)SLAB_GOAL_QUAD_TALL;
                set_label(p->phase_label, "quad_tall_post_obstacle");
                return true;
            }
            return false;
        }
        if (p->stage == 1) {
            float q_lead, q_trail;
            if (p->t <= 130) {
                const float st = quinticf((float)p->t / 130.0f);
                q_lead = (1.0f - st) * q_land + st * (-SLAB_HALF_PI);
                q_trail = (1.0f - st) * SLAB_HALF_PI + st * 0.90f;
            } else {
                const float st = quinticf((float)(p->t - 130) / 90.0f);
                q_lead = -SLAB_HALF_PI;
                q_trail = (1.0f - st) * 0.90f + st * SLAB_HALF_PI;
            }
            const float qf = p->inverted ? q_trail : q_lead;
            const float qb = p->inverted ? q_lead : q_trail;
            const float vx_pull = (fl && h > 0.20f) ? fminf(0.92f, 0.68f + 3.8f * (h - 0.20f)) : 0.68f;
            p->cur_qf = qf; p->cur_qb = qb; p->cur_pitch = p->inverted ? SLAB_PI : 0.0f;
            fill_cmd(out, p->cur_pitch, 0.0f, qf, qb, vx_pull, 0.0f, 0.0f, 0, p->z2_sym);
            if (p->t >= 220) {
                p->stage = 2; p->t = 0; set_label(p->phase_label, "climb_step_plateau");
            }
            return false;
        }
        slew_to_quad(p, quad_target(p, ctrl, SLAB_GOAL_QUAD_TALL), 0.68f * (1.0f - quinticf((float)p->t / 80.0f)), 0.0f, out);
        if (p->t >= 80) {
            p->state = SLAB_STATE_STEADY; p->goal = (int32_t)SLAB_GOAL_QUAD_TALL;
            set_label(p->phase_label, "quad_tall_on_step");
            return true;
        }
        return false;
    }

    slew_to_quad(p, quad_target(p, ctrl, SLAB_GOAL_QUAD_TALL), vx_cmd, wz_cmd, out);
    return true;
}

bool slab_ctrl_tick(SlabAiController* ctrl, SlabAiPlanner* planner, const SlabAiSensors* sensors,
                    float vx_cmd, float wz_cmd, float tof_dist_m, SlabAiOutput* out) {
    SlabAiCommand cmd;
    const bool done = slab_planner_step(planner, ctrl, sensors, vx_cmd, wz_cmd, tof_dist_m, &cmd);
    slab_ai_step(ctrl, sensors, &cmd, out);
    return done;
}
