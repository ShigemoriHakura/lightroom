#include "lr_posesolve.h"
#include <string.h>
#include <math.h>

void (*lr_solver_yield_hook)(void) = NULL;

/* Outlier gates of the refinement passes. Static LH2 angles scatter by ~25 urad and a good fit
 * leaves ~0.15 mrad, while reflections (wide envelopes) sit at 1-4 mrad. */
#define LR_OUTLIER_BASE   0.003f   /* base pose from averaged angles */
#define LR_OUTLIER_WORLD  0.005f   /* tracker pose from single-shot angles */

typedef struct {
    lr_pose_t            base_from_world;
    const lr_base_cal_t *cal;
    uint8_t              base;
    uint8_t              axis;
    uint8_t              sensor;
    float                angle;
    bool                 active;
} frame_obs_t;

static float obs_residual(const frame_obs_t *o, const lr_device_model_t *dev, lr_pose_t wfb, int *back_facing) {
    lr_vec3_t pw = lr_pose_apply(wfb, dev->points[o->sensor]);
    lr_vec3_t pb = lr_pose_apply(o->base_from_world, pw);
    if (pb.z > -0.02f) {
        return 1.0f;
    }
    if (back_facing) {
        lr_vec3_t nb = lr_q_rotate(o->base_from_world.rot, lr_q_rotate(wfb.rot, dev->normals[o->sensor]));
        float pbn = lr_v3_norm(pb);
        if (lr_v3_dot(nb, lr_v3_neg(pb)) < -0.15f * pbn) {
            (*back_facing)++;
        }
    }
    return lr_wrap_pi(o->angle - lr_reproject_angle(o->cal, o->axis, pb));
}

static bool mean_direction(const lr_angle_obs_t *obs, int n, const lr_base_cal_t *cal, lr_vec3_t *out_dir) {
    float sum[2] = {0.0f, 0.0f};
    int cnt[2] = {0, 0};
    for (int i = 0; i < n; i++) {
        int a = obs[i].axis & 1;
        sum[a] += obs[i].angle;
        cnt[a]++;
    }
    if (cnt[0] == 0 || cnt[1] == 0) return false;
    lr_vec3_t n0 = lr_reproject_plane_normal(cal, 0, sum[0] / (float)cnt[0]);
    lr_vec3_t n1 = lr_reproject_plane_normal(cal, 1, sum[1] / (float)cnt[1]);
    lr_vec3_t d = lr_v3_cross(n0, n1);
    float dn = lr_v3_norm(d);
    if (dn < 1e-6f) return false;
    d = lr_v3_scale(d, 1.0f / dn);
    if (d.z > 0.0f) d = lr_v3_neg(d); /* base looks along -z */
    *out_dir = d;
    return true;
}

/* Linear 12x12 seed for base_from_body: n . (R * s + t) = 0 */
static bool linear_body_in_base(const lr_angle_obs_t *obs, int n, const lr_device_model_t *dev, const lr_base_cal_t *cal, lr_pose_t *out_pose) {
    if (n < 12) return false;
    float ata[144];
    memset(ata, 0, sizeof(ata));

    for (int idx = 0; idx < n; idx++) {
        lr_vec3_t nv = lr_reproject_plane_normal(cal, obs[idx].axis, obs[idx].angle);
        lr_vec3_t sv = dev->points[obs[idx].sensor];
        float row[12];
        row[0] = nv.x * sv.x; row[1] = nv.x * sv.y; row[2] = nv.x * sv.z;
        row[3] = nv.y * sv.x; row[4] = nv.y * sv.y; row[5] = nv.y * sv.z;
        row[6] = nv.z * sv.x; row[7] = nv.z * sv.y; row[8] = nv.z * sv.z;
        row[9] = nv.x;        row[10] = nv.y;       row[11] = nv.z;
        for (int i = 0; i < 12; i++) {
            float ri = row[i];
            for (int j = i; j < 12; j++) {
                ata[i*12 + j] += ri * row[j];
            }
        }
    }
    for (int i = 0; i < 12; i++)
        for (int j = 0; j < i; j++)
            ata[i*12 + j] = ata[j*12 + i];

    float V[144], evals[12];
    lr_jacobi_eigen_sym(12, ata, V, evals, 40);

    float x[12];
    for (int i = 0; i < 12; i++) x[i] = V[i*12 + 0]; /* eigenvector for smallest eigenvalue */

    lr_mat3_t m;
    for (int r = 0; r < 3; r++)
        for (int c = 0; c < 3; c++)
            m.m[r][c] = x[r*3 + c];

    if (lr_m3_det(m) < 0.0f) {
        for (int i = 0; i < 12; i++) x[i] = -x[i];
        for (int r = 0; r < 3; r++)
            for (int c = 0; c < 3; c++)
                m.m[r][c] = -m.m[r][c];
    }

    lr_mat3_t rot;
    float scale = 0.0f;
    if (!lr_m3_nearest_rotation(m, &rot, &scale) || scale <= 1e-7f) {
        return false;
    }
    lr_vec3_t t = lr_v3(x[9] / scale, x[10] / scale, x[11] / scale);
    if (t.z > 0.0f) return false;

    out_pose->rot = lr_q_from_mat3(rot);
    out_pose->pos = t;
    return true;
}

/* 6-DOF Levenberg-Marquardt refinement with analytic/numeric Jacobian + 1 outlier pass */
static lr_pose_fit_t refine_pose_n(frame_obs_t *obs, int n, const lr_device_model_t *dev, lr_pose_t *pose, float outlier_rad, int max_iters, int passes) {
    lr_pose_fit_t fit;
    memset(&fit, 0, sizeof(fit));
    if (n < 6) return fit;

    for (int i = 0; i < n; i++) obs[i].active = true;
    int active_n = n;
    lr_pose_t cur = *pose;

    for (int pass = 0; pass < passes; pass++) {
        float lambda = 1e-3f;
        float prev_cost = 1e30f;

        /* Compute initial cost */
        float cost = 0.0f;
        for (int i = 0; i < n; i++) {
            if (!obs[i].active) continue;
            float r = obs_residual(&obs[i], dev, cur, NULL);
            cost += r * r;
        }
        prev_cost = cost;

        for (int iter = 0; iter < max_iters; iter++) {
            lr_solver_yield();
            float H[6][6];
            float g[6];
            memset(H, 0, sizeof(H));
            memset(g, 0, sizeof(g));

            lr_mat3_t R = lr_q_to_mat3(cur.rot);

            for (int i = 0; i < n; i++) {
                if (!obs[i].active) continue;
                const frame_obs_t *o = &obs[i];
                lr_vec3_t s = dev->points[o->sensor];
                lr_vec3_t pw = lr_pose_apply(cur, s);
                lr_vec3_t pb = lr_pose_apply(o->base_from_world, pw);
                float r;
                float J[6];
                if (pb.z > -0.02f) {
                    r = 1.0f;
                    memset(J, 0, sizeof(J));
                } else {
                    r = lr_wrap_pi(o->angle - lr_reproject_angle(o->cal, o->axis, pb));
                    /* d(angle)/dp_w = R_wb * grad_b */
                    lr_vec3_t gb = lr_reproject_gradient(o->cal, o->axis, pb);
                    lr_vec3_t gw = lr_q_rotate(lr_q_conj(o->base_from_world.rot), gb);
                    /* d(r)/d(pos) = -gw;  d(r)/d(rotvec) = -(R^T * gw) x s = -skew(s)*(R^T * gw)?
                     * Check sign: p_w = p + R * exp(dtheta) * s ~ p + R*s + R*(dtheta x s) = p + R*s - R*[s]_x dtheta
                     * d(angle)/d(dtheta) = gw^T * (-R [s]_x) = (R^T gw)^T * (-[s]_x) = ([s]_x R^T gw)^T = (s x (R^T gw))^T */
                    lr_vec3_t gbody = lr_m3_mul_v3(lr_m3_transpose(R), gw);
                    lr_vec3_t jr = lr_v3_cross(s, gbody);
                    /* residual r = obs - pred -> dr/dx = -d(pred)/dx */
                    J[0] = -jr.x; J[1] = -jr.y; J[2] = -jr.z;
                    J[3] = -gw.x; J[4] = -gw.y; J[5] = -gw.z;
                }
                for (int a = 0; a < 6; a++) {
                    g[a] += J[a] * r;
                    for (int b = a; b < 6; b++) {
                        H[a][b] += J[a] * J[b];
                    }
                }
            }
            for (int a = 0; a < 6; a++) {
                for (int b = 0; b < a; b++) H[a][b] = H[b][a];
                H[a][a] += lambda * (H[a][a] > 1e-6f ? H[a][a] : 1e-6f);
            }

            float rhs[6], step[6];
            for (int a = 0; a < 6; a++) rhs[a] = -g[a];
            if (!lr_solve_linear_6x6(H, rhs, step)) {
                lambda *= 10.0f;
                if (lambda > 1e4f) break;
                continue;
            }

            lr_pose_t cand = lr_pose_step(cur, step);
            float cand_cost = 0.0f;
            for (int i = 0; i < n; i++) {
                if (!obs[i].active) continue;
                float r = obs_residual(&obs[i], dev, cand, NULL);
                cand_cost += r * r;
            }

            if (cand_cost < prev_cost) {
                float improv = prev_cost - cand_cost;
                cur = cand;
                prev_cost = cand_cost;
                lambda *= 0.3f;
                if (lambda < 1e-7f) lambda = 1e-7f;
                float step_n2 = 0.0f;
                for (int a = 0; a < 6; a++) step_n2 += step[a] * step[a];
                /* converged: step below ~30 um / 30 urad, or < 0.01 % cost decrease */
                if (step_n2 < 1e-9f || improv < 1e-4f * cand_cost) break;
            } else {
                lambda *= 5.0f;
                if (lambda > 1e4f) break;   /* ~8 rejected steps in a row from 1e-3 */
            }
        }

        if (pass == passes - 1) break;

        /* Outlier rejection pass */
        int kept = 0;
        for (int i = 0; i < n; i++) {
            float r = fabsf(obs_residual(&obs[i], dev, cur, NULL));
            if (r <= outlier_rad) kept++;
        }
        if (kept < 6 || kept < (active_n * 6) / 10 || kept == active_n) {
            break;
        }
        active_n = 0;
        for (int i = 0; i < n; i++) {
            float r = fabsf(obs_residual(&obs[i], dev, cur, NULL));
            obs[i].active = (r <= outlier_rad);
            if (obs[i].active) active_n++;
        }
    }

    float sum2 = 0.0f;
    int back = 0;
    uint32_t base_mask = 0;
    int used = 0;
    for (int i = 0; i < n; i++) {
        if (!obs[i].active) continue;
        float r = obs_residual(&obs[i], dev, cur, &back);
        sum2 += r * r;
        base_mask |= (1u << obs[i].base);
        used++;
    }
    int nbases = 0;
    for (int b = 0; b < (int)LR_MAX_BASES; b++) {
        if ((base_mask >> b) & 1u) nbases++;
    }

    *pose = cur;
    fit.used = used;
    fit.rms = (used > 0) ? sqrtf(sum2 / (float)used) : 1.0f;
    fit.bases = nbases;
    fit.back_facing = back;
    fit.ok = (used >= 6);
    return fit;
}

static lr_pose_fit_t refine_pose(frame_obs_t *obs, int n, const lr_device_model_t *dev, lr_pose_t *pose, float outlier_rad, int max_iters) {
    return refine_pose_n(obs, n, dev, pose, outlier_rad, max_iters, 2);
}

static bool fit_is_better(lr_pose_fit_t a, lr_pose_fit_t b) {
    if (!b.ok) return a.ok;
    if (!a.ok) return false;
    float sa = a.rms * (1.0f + 2.0f * (float)a.back_facing / (float)(a.used > 0 ? a.used : 1)) / sqrtf((float)(a.used > 0 ? a.used : 1));
    float sb = b.rms * (1.0f + 2.0f * (float)b.back_facing / (float)(b.used > 0 ? b.used : 1)) / sqrtf((float)(b.used > 0 ? b.used : 1));
    return sa < sb;
}

/* Generate 24 cube orientation seeds (or yaw sweep around gravity alignment) */
static int build_rotation_seeds(const lr_vec3_t *up_body, const lr_vec3_t *up_target, lr_quat_t out[24]) {
    if (up_body && up_target && lr_v3_norm(*up_body) > 0.1f && lr_v3_norm(*up_target) > 0.1f) {
        lr_quat_t align = lr_q_between(*up_body, *up_target);
        lr_vec3_t axis = lr_v3_normalize(*up_target);
        int n = 12;
        for (int i = 0; i < n; i++) {
            float yaw = LR_TWO_PI * (float)i / (float)n;
            out[i] = lr_q_normalize(lr_q_mul(lr_q_from_rotvec(lr_v3_scale(axis, yaw)), align));
        }
        return n;
    }
    /* 24 octahedral cube rotations */
    static const float axes[6][3] = {
        {1,0,0}, {-1,0,0}, {0,1,0}, {0,-1,0}, {0,0,1}, {0,0,-1}
    };
    int idx = 0;
    for (int f = 0; f < 6 && idx < 24; f++) {
        lr_vec3_t z = lr_v3(axes[f][0], axes[f][1], axes[f][2]);
        lr_vec3_t ref = (fabsf(z.y) < 0.9f) ? lr_v3(0,1,0) : lr_v3(1,0,0);
        lr_vec3_t x0 = lr_v3_normalize(lr_v3_cross(ref, z));
        lr_vec3_t y0 = lr_v3_cross(z, x0);
        for (int k = 0; k < 4 && idx < 24; k++) {
            float a = LR_HALF_PI * (float)k;
            float ca = cosf(a), sa = sinf(a);
            lr_vec3_t x = lr_v3_add(lr_v3_scale(x0, ca), lr_v3_scale(y0, sa));
            lr_vec3_t y = lr_v3_cross(z, x);
            lr_mat3_t m = {{{x.x, y.x, z.x}, {x.y, y.y, z.y}, {x.z, y.z, z.z}}};
            out[idx++] = lr_q_from_mat3(m);
        }
    }
    return idx;
}

/* Coarse multi-start search, budgeted for a Cortex-M4F: every seed gets a few single-pass
 * LM steps on a subsample of at most COARSE_OBS observations, then the best COARSE_KEEP seeds
 * are refined on all observations. */
#define COARSE_OBS   24
#define COARSE_ITERS 5
#define COARSE_KEEP  3

typedef struct {
    lr_pose_t     pose[COARSE_KEEP];
    lr_pose_fit_t fit[COARSE_KEEP];
    int           n;
} coarse_top_t;

static void coarse_top_add(coarse_top_t *top, lr_pose_t pose, lr_pose_fit_t fit) {
    if (!fit.ok) return;
    int pos = top->n;
    while (pos > 0 && fit_is_better(fit, top->fit[pos - 1])) pos--;
    if (pos >= COARSE_KEEP) return;
    int last = (top->n < COARSE_KEEP) ? top->n : COARSE_KEEP - 1;
    for (int i = last; i > pos; i--) { top->pose[i] = top->pose[i - 1]; top->fit[i] = top->fit[i - 1]; }
    top->pose[pos] = pose;
    top->fit[pos] = fit;
    if (top->n < COARSE_KEEP) top->n++;
}

/* Evenly spaced subsample of obs[0..n) into sub (at most COARSE_OBS entries). */
static int coarse_subsample(const frame_obs_t *obs, int n, frame_obs_t *sub) {
    if (n <= COARSE_OBS) { memcpy(sub, obs, (size_t)n * sizeof(*obs)); return n; }
    for (int i = 0; i < COARSE_OBS; i++) sub[i] = obs[(i * n) / COARSE_OBS];
    return COARSE_OBS;
}

static void coarse_refine_top(const coarse_top_t *top, frame_obs_t *obs, int n, const lr_device_model_t *dev,
                              float outlier_rad, int iters, lr_pose_fit_t *best, lr_pose_t *best_pose) {
    for (int i = 0; i < top->n; i++) {
        lr_pose_t cand = top->pose[i];
        lr_pose_fit_t f = refine_pose(obs, n, dev, &cand, outlier_rad, iters);
        if (fit_is_better(f, *best)) { *best = f; *best_pose = cand; }
    }
}

lr_pose_fit_t lr_solve_body_in_base(
    const lr_angle_obs_t    *obs,
    int                      num_obs,
    const lr_device_model_t *dev,
    const lr_base_cal_t     *cal,
    const lr_vec3_t         *up_body,
    const lr_vec3_t         *up_base,
    lr_pose_t               *out_base_from_body
) {
    lr_pose_fit_t best;
    memset(&best, 0, sizeof(best));
    lr_pose_t best_pose = lr_pose_identity();

    if (num_obs > (int)LR_MAX_SOLVE_OBS) num_obs = (int)LR_MAX_SOLVE_OBS;
    if (num_obs < 6) {
        if (out_base_from_body) *out_base_from_body = best_pose;
        return best;
    }

    frame_obs_t frame[LR_MAX_SOLVE_OBS];
    for (int i = 0; i < num_obs; i++) {
        frame[i].base_from_world = lr_pose_identity();
        frame[i].cal    = cal;
        frame[i].base   = obs[i].channel;
        frame[i].axis   = obs[i].axis;
        frame[i].sensor = obs[i].sensor;
        frame[i].angle  = obs[i].angle;
        frame[i].active = true;
    }

    /* 1. Try linear 12x12 closed-form seed */
    lr_pose_t lin_seed;
    if (linear_body_in_base(obs, num_obs, dev, cal, &lin_seed)) {
        lr_pose_fit_t f = refine_pose(frame, num_obs, dev, &lin_seed, LR_OUTLIER_BASE, 60);
        if (fit_is_better(f, best)) { best = f; best_pose = lin_seed; }
    }

    /* 2. Coarse search along mean ray if linear seed failed or RMS > 3 mrad */
    if (!best.ok || best.rms > 0.003f) {
        lr_vec3_t dir;
        if (mean_direction(obs, num_obs, cal, &dir)) {
            lr_quat_t rots[24];
            int nrot = build_rotation_seeds(up_body, up_base, rots);
            static const float dists[6] = {0.8f, 1.4f, 2.1f, 3.0f, 4.2f, 5.5f};
            frame_obs_t sub[COARSE_OBS];
            int nsub = coarse_subsample(frame, num_obs, sub);
            coarse_top_t top;
            top.n = 0;
            for (int d = 0; d < 6; d++) {
                lr_vec3_t pos = lr_v3_scale(dir, dists[d]);
                for (int r = 0; r < nrot; r++) {
                    lr_pose_t cand = {rots[r], pos};
                    lr_pose_fit_t f = refine_pose_n(sub, nsub, dev, &cand, 0.05f, COARSE_ITERS, 1);
                    coarse_top_add(&top, cand, f);
                }
            }
            coarse_refine_top(&top, frame, num_obs, dev, LR_OUTLIER_BASE, 40, &best, &best_pose);
        }
    }

    if (out_base_from_body) *out_base_from_body = best_pose;
    return best;
}

lr_pose_fit_t lr_solve_world_pose(
    const lr_angle_obs_t    *obs,
    int                      num_obs,
    const lr_device_model_t *dev,
    const lr_base_station_t  stations[LR_MAX_BASES],
    const lr_vec3_t         *up_body,
    bool                     allow_coarse_search,
    lr_pose_t               *out_world_from_body
) {
    lr_pose_fit_t best;
    memset(&best, 0, sizeof(best));
    lr_pose_t best_pose = lr_pose_identity();

    frame_obs_t all[LR_MAX_SOLVE_OBS];
    int nall = 0;
    int per_count[LR_MAX_BASES];
    memset(per_count, 0, sizeof(per_count));

    for (int i = 0; i < num_obs && nall < (int)LR_MAX_SOLVE_OBS; i++) {
        uint8_t ch = obs[i].channel;
        if (ch >= LR_MAX_BASES || !lr_base_usable(&stations[ch])) continue;
        all[nall].base_from_world = lr_pose_inverse(stations[ch].world_from_base);
        all[nall].cal    = &stations[ch].cal;
        all[nall].base   = ch;
        all[nall].axis   = obs[i].axis;
        all[nall].sensor = obs[i].sensor;
        all[nall].angle  = obs[i].angle;
        all[nall].active = true;
        nall++;
        per_count[ch]++;
    }

    if (nall < 8) {
        if (out_world_from_body) *out_world_from_body = best_pose;
        return best;
    }

    /* Seed from each visible base via linear_body_in_base */
    lr_angle_obs_t single[LR_MAX_SOLVE_OBS];
    int top_ch = -1, top_n = 0;
    for (int ch = 0; ch < (int)LR_MAX_BASES; ch++) {
        if (per_count[ch] > top_n) { top_n = per_count[ch]; top_ch = ch; }
        if (per_count[ch] < 12) continue;
        int ns = 0;
        for (int i = 0; i < num_obs && ns < (int)LR_MAX_SOLVE_OBS; i++) {
            if (obs[i].channel == (uint8_t)ch) single[ns++] = obs[i];
        }
        lr_pose_t bfb;
        if (linear_body_in_base(single, ns, dev, &stations[ch].cal, &bfb)) {
            lr_pose_t seed = lr_pose_mul(stations[ch].world_from_base, bfb);
            lr_pose_fit_t f = refine_pose(all, nall, dev, &seed, LR_OUTLIER_WORLD, 50);
            if (fit_is_better(f, best)) { best = f; best_pose = seed; }
        }
    }

    if (allow_coarse_search && (!best.ok || best.rms > 0.004f) && top_ch >= 0) {
        int ns = 0;
        for (int i = 0; i < num_obs && ns < (int)LR_MAX_SOLVE_OBS; i++) {
            if (obs[i].channel == (uint8_t)top_ch) single[ns++] = obs[i];
        }
        lr_vec3_t dir;
        if (mean_direction(single, ns, &stations[top_ch].cal, &dir)) {
            lr_vec3_t world_up = lr_v3(0.0f, 1.0f, 0.0f);
            lr_quat_t rots[24];
            int nrot = build_rotation_seeds(up_body, &world_up, rots);
            static const float dists[4] = {1.0f, 2.0f, 3.0f, 4.5f};
            lr_pose_t wfb = stations[top_ch].world_from_base;
            frame_obs_t sub[COARSE_OBS];
            int nsub = coarse_subsample(all, nall, sub);
            coarse_top_t top;
            top.n = 0;
            for (int d = 0; d < 4; d++) {
                lr_vec3_t p = lr_pose_apply(wfb, lr_v3_scale(dir, dists[d]));
                for (int r = 0; r < nrot; r++) {
                    lr_pose_t cand = {rots[r], p};
                    lr_pose_fit_t f = refine_pose_n(sub, nsub, dev, &cand, 0.05f, COARSE_ITERS, 1);
                    coarse_top_add(&top, cand, f);
                }
            }
            coarse_refine_top(&top, all, nall, dev, LR_OUTLIER_WORLD, 40, &best, &best_pose);
        }
    }

    best.ok = best.ok && best.used >= 8 && best.rms < 0.008f;
    if (out_world_from_body) *out_world_from_body = best_pose;
    return best;
}
