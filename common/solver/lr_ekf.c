#include "lr_ekf.h"
#include <string.h>
#include <math.h>

enum { IDX_P = 0, IDX_V = 3, IDX_T = 6, IDX_BG = 9, IDX_BA = 12 };

lr_ekf_params_t lr_ekf_default_params(void) {
    lr_ekf_params_t p;
    p.gyro_noise         = 0.006f;
    p.accel_noise        = 0.12f;
    p.gyro_bias_walk     = 2e-4f;
    p.accel_bias_walk    = 3e-3f;
    p.angle_sigma        = 1.5e-3f;
    p.gate_sigma         = 4.0f;
    p.imu_hold           = 0.025f;
    p.no_imu_accel_noise = 4.0f;
    p.no_imu_gyro_noise  = 1.5f;
    p.max_backdate       = 0.03f;
    p.bridge_revs        = 40.0f;
    p.face_min_cos       = 0.15f;
    p.soft_cos           = 0.50f;
    p.dark_after         = 0.20f;
    p.vel_decay_tau      = 0.40f;
    p.max_dark_speed     = 3.0f;
    p.max_dark_accel     = 20.0f;
    p.dark_accel_noise   = 0.80f;
    p.max_step_pos       = 0.10f;
    p.max_step_att       = 0.15f;
    p.step_run_max       = 8;
    p.settled_updates    = 150;
    p.max_lost_sigma     = 0.60f;
    p.max_speed          = 15.0f;
    return p;
}

static void set_diag3(float P[LR_EKF_N][LR_EKF_N], int idx, float sigma) {
    float v = sigma * sigma;
    P[idx+0][idx+0] = v; P[idx+1][idx+1] = v; P[idx+2][idx+2] = v;
}

static void symmetrize(float P[LR_EKF_N][LR_EKF_N]) {
    for (int i = 0; i < LR_EKF_N; i++)
        for (int j = i + 1; j < LR_EKF_N; j++) {
            float v = 0.5f * (P[i][j] + P[j][i]);
            P[i][j] = P[j][i] = v;
        }
}

static void put3(float M[LR_EKF_N][LR_EKF_N], int r, int c, lr_mat3_t b, float scale) {
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            M[r+i][c+j] = b.m[i][j] * scale;
}

void lr_ekf_init(lr_ekf_t *e, lr_pose_t world_from_body, double t_sec, const lr_ekf_params_t *prm, lr_vec3_t gyro_bias, lr_vec3_t accel_bias) {
    uint32_t gap_resets = e->gap_resets;
    memset(e, 0, sizeof(*e));
    e->gap_resets = gap_resets;
    e->prm = prm ? *prm : lr_ekf_default_params();
    e->p = world_from_body.pos;
    e->q = lr_q_normalize(world_from_body.rot);
    e->v = lr_v3(0.0f, 0.0f, 0.0f);
    e->bg = gyro_bias;
    e->ba = accel_bias;
    set_diag3(e->P, IDX_P,  0.05f);
    set_diag3(e->P, IDX_V,  0.50f);
    set_diag3(e->P, IDX_T,  0.05f);
    set_diag3(e->P, IDX_BG, 0.02f);
    set_diag3(e->P, IDX_BA, 0.30f);
    e->t = t_sec;
    e->last_optical = t_sec;
    e->initialized = true;
}

void lr_ekf_clear(lr_ekf_t *e) { e->initialized = false; }

/* Covariance step over h seconds: P = F P F^T + Q with F = I + sparse blocks. Only the non-zero
 * entries of each row of F are visited (<= 7 of 15), ~1.5k multiply-adds instead of ~7k. */
static void cov_step(lr_ekf_t *e, float h, lr_mat3_t R, lr_vec3_t f, lr_vec3_t w, bool fresh, bool gyro_known, bool dark) {
    float F[LR_EKF_N][LR_EKF_N];
    memset(F, 0, sizeof(F));
    float damp = dark ? expf(-h / e->prm.vel_decay_tau) : 1.0f;
    for (int i = 0; i < LR_EKF_N; i++) F[i][i] = 1.0f;
    for (int k = 0; k < 3; k++) { F[IDX_P + k][IDX_V + k] = h; F[IDX_V + k][IDX_V + k] = damp; }
    if (fresh) {
        put3(F, IDX_V, IDX_T, lr_m3_mul(R, lr_m3_skew(f)), -h);
        put3(F, IDX_V, IDX_BA, R, -h);
    }
    lr_mat3_t I_minus_wh = lr_m3_identity();
    lr_mat3_t skw = lr_m3_skew(w);
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            I_minus_wh.m[i][j] -= skw.m[i][j] * h;
    put3(F, IDX_T, IDX_T, I_minus_wh, 1.0f);
    if (gyro_known) {
        for (int k = 0; k < 3; k++) F[IDX_T + k][IDX_BG + k] = -h;
    }

    uint8_t nz_col[LR_EKF_N][LR_EKF_N];
    float   nz_val[LR_EKF_N][LR_EKF_N];
    uint8_t nz_n[LR_EKF_N];
    for (int i = 0; i < LR_EKF_N; i++) {
        nz_n[i] = 0;
        for (int k = 0; k < LR_EKF_N; k++) {
            if (F[i][k] != 0.0f) { nz_col[i][nz_n[i]] = (uint8_t)k; nz_val[i][nz_n[i]] = F[i][k]; nz_n[i]++; }
        }
    }
    float FP[LR_EKF_N][LR_EKF_N];
    for (int i = 0; i < LR_EKF_N; i++)
        for (int j = 0; j < LR_EKF_N; j++) {
            float s = 0.0f;
            for (int m = 0; m < nz_n[i]; m++) s += nz_val[i][m] * e->P[nz_col[i][m]][j];
            FP[i][j] = s;
        }
    for (int i = 0; i < LR_EKF_N; i++)
        for (int j = i; j < LR_EKF_N; j++) {
            float s = 0.0f;
            for (int m = 0; m < nz_n[j]; m++) s += FP[i][nz_col[j][m]] * nz_val[j][m];
            e->P[i][j] = e->P[j][i] = s;
        }

    float qa = fresh ? e->prm.accel_noise : e->prm.no_imu_accel_noise;
    float qg = fresh ? e->prm.gyro_noise  : e->prm.no_imu_gyro_noise;
    if (dark && qa < e->prm.dark_accel_noise) qa = e->prm.dark_accel_noise;
    float qa2 = qa * qa, qg2 = qg * qg;
    float qbg2 = e->prm.gyro_bias_walk * e->prm.gyro_bias_walk;
    float qba2 = e->prm.accel_bias_walk * e->prm.accel_bias_walk;
    for (int k = 0; k < 3; k++) {
        e->P[IDX_P  + k][IDX_P  + k] += qa2 * h * h * h / 3.0f;
        e->P[IDX_V  + k][IDX_V  + k] += qa2 * h;
        e->P[IDX_T  + k][IDX_T  + k] += qg2 * h;
        e->P[IDX_BG + k][IDX_BG + k] += qbg2 * h;
        e->P[IDX_BA + k][IDX_BA + k] += qba2 * h;
    }
    symmetrize(e->P);
}

static void propagate(lr_ekf_t *e, double dt_total) {
    static const lr_vec3_t g_world = {0.0f, -LR_GRAVITY, 0.0f};
    while (dt_total > 1e-6) {
        float h = (dt_total > 0.01) ? 0.01f : (float)dt_total;
        double age = e->t - e->imu_t;
        bool fresh = e->have_imu && (age <= (double)e->prm.imu_hold);
        bool gyro_known = e->have_imu && (age <= 0.25);
        lr_vec3_t w = gyro_known ? lr_v3_sub(e->gyro, e->bg) : lr_v3(0, 0, 0);
        lr_vec3_t f = lr_v3_sub(e->accel, e->ba);
        lr_mat3_t R = lr_q_to_mat3(e->q);
        bool dark = (e->t - e->last_optical) > (double)e->prm.dark_after;

        lr_vec3_t acc = lr_v3(0, 0, 0);
        if (fresh) {
            acc = lr_v3_add(lr_m3_mul_v3(R, f), g_world);
            if (dark) {
                float an = lr_v3_norm(acc);
                if (an > e->prm.max_dark_accel) acc = lr_v3_scale(acc, e->prm.max_dark_accel / an);
            }
        }
        e->p = lr_v3_add(e->p, lr_v3_add(lr_v3_scale(e->v, h), lr_v3_scale(acc, 0.5f * h * h)));
        e->v = lr_v3_add(e->v, lr_v3_scale(acc, h));
        e->q = lr_q_normalize(lr_q_mul(e->q, lr_q_from_rotvec(lr_v3_scale(w, h))));

        if (dark) {
            e->v = lr_v3_scale(e->v, expf(-h / e->prm.vel_decay_tau));
            float sp = lr_v3_norm(e->v);
            if (sp > e->prm.max_dark_speed) e->v = lr_v3_scale(e->v, e->prm.max_dark_speed / sp);
        }

        /* The state is integrated every IMU sample; the covariance once LR_EKF_COV_STEP_S has
         * accumulated (P barely moves in 5 ms, and a 15x15 step every 1 ms cost ~0.8 ms on the M4F). */
        e->cov_dt += h;
        if (e->cov_dt >= LR_EKF_COV_STEP_S) {
            cov_step(e, e->cov_dt, R, f, w, fresh, gyro_known, dark);
            e->cov_dt = 0.0f;
        }
        e->t += (double)h;
        dt_total -= (double)h;
    }
}

void lr_ekf_feed_imu(lr_ekf_t *e, double t_sec, lr_vec3_t gyro_body, lr_vec3_t accel_body) {
    if (e->initialized) {
        if (t_sec < e->t - (double)e->prm.max_backdate) return;
        if (t_sec - e->t > LR_EKF_MAX_GAP_S) { e->initialized = false; e->gap_resets++; }
        else if (t_sec > e->t) propagate(e, t_sec - e->t);
    }
    e->gyro = gyro_body; e->accel = accel_body; e->imu_t = t_sec; e->have_imu = true;
    float gn = lr_v3_norm(lr_v3_sub(gyro_body, e->bg));
    float an = fabsf(lr_v3_norm(lr_v3_sub(accel_body, e->ba)) - LR_GRAVITY);
    e->still = (gn < 0.06f && an < 0.35f);
}

lr_ekf_result_t lr_ekf_update_angle(lr_ekf_t *e, double t_sec, lr_vec3_t sensor_pos, lr_vec3_t sensor_normal, lr_pose_t world_from_base, const lr_base_cal_t *cal, uint8_t axis, float measured_angle, float sigma_scale, float *out_nis) {
    if (out_nis) *out_nis = 0.0f;
    if (!e->initialized) return LR_EKF_SKIPPED;

    double back = 0.0;
    if (t_sec - e->t > LR_EKF_MAX_GAP_S) { e->initialized = false; e->gap_resets++; return LR_EKF_SKIPPED; }
    if (t_sec > e->t) propagate(e, t_sec - e->t);
    else back = e->t - t_sec;
    if (back > (double)e->prm.max_backdate) return LR_EKF_SKIPPED;

    lr_quat_t q = e->q;
    lr_vec3_t p = e->p;
    if (back > 1e-6) {
        lr_vec3_t w = e->have_imu ? lr_v3_sub(e->gyro, e->bg) : lr_v3(0, 0, 0);
        q = lr_q_normalize(lr_q_mul(q, lr_q_from_rotvec(lr_v3_scale(w, -(float)back))));
        p = lr_v3_sub(p, lr_v3_scale(e->v, (float)back));
    }

    lr_mat3_t R = lr_q_to_mat3(q);
    lr_pose_t bfw = lr_pose_inverse(world_from_base);
    lr_vec3_t pw = lr_v3_add(p, lr_m3_mul_v3(R, sensor_pos));
    lr_vec3_t pb = lr_pose_apply(bfw, pw);
    if (pb.z > -0.05f) return LR_EKF_SKIPPED;

    float y = lr_wrap_pi(measured_angle - lr_reproject_angle(cal, axis, pb));
    lr_vec3_t gb = lr_reproject_gradient(cal, axis, pb);
    lr_vec3_t gw = lr_q_rotate(world_from_base.rot, gb);
    lr_vec3_t gbody = lr_m3_mul_v3(lr_m3_transpose(R), gw);
    lr_vec3_t ht = lr_v3_cross(sensor_pos, gbody);

    float H[LR_EKF_N] = {0};
    H[0] = gw.x; H[1] = gw.y; H[2] = gw.z;
    H[6] = ht.x; H[7] = ht.y; H[8] = ht.z;

    float sig = e->prm.angle_sigma * (sigma_scale > 1.0f ? sigma_scale : 1.0f);
    float R_var = sig * sig;

    if (lr_v3_norm2(sensor_normal) > 0.25f) {
        lr_vec3_t dir_w = lr_v3_sub(world_from_base.pos, pw);
        lr_vec3_t dir_b = lr_m3_mul_v3(lr_m3_transpose(R), dir_w);
        float dist = lr_v3_norm(dir_b);
        if (dist > 1e-4f) {
            float c = lr_v3_dot(sensor_normal, dir_b) / dist;
            if (c < e->prm.face_min_cos) return LR_EKF_SKIPPED;
            if (c < e->prm.soft_cos) {
                float frac = (e->prm.soft_cos - c) / (e->prm.soft_cos - e->prm.face_min_cos);
                if (frac > 1.0f) frac = 1.0f;
                float extra = atanf(frac * 0.002f / dist);
                R_var += extra * extra;
            }
        }
    }

    float PH[LR_EKF_N];
    for (int i = 0; i < LR_EKF_N; i++) {
        PH[i] = e->P[i][0]*H[0] + e->P[i][1]*H[1] + e->P[i][2]*H[2]
              + e->P[i][6]*H[6] + e->P[i][7]*H[7] + e->P[i][8]*H[8];
    }
    float S = R_var + H[0]*PH[0] + H[1]*PH[1] + H[2]*PH[2] + H[6]*PH[6] + H[7]*PH[7] + H[8]*PH[8];
    if (S <= 1e-12f) return LR_EKF_SKIPPED;

    float nis = (y * y) / S;
    if (out_nis) *out_nis = nis;
    if (nis > e->prm.gate_sigma * e->prm.gate_sigma) {
        if (e->rejected_streak == 0u) e->first_rejected_t = t_sec;
        e->rejected_streak++;
        return LR_EKF_REJECTED;
    }

    if (e->relax_left == 0 && (t_sec - e->last_optical) > (double)e->prm.dark_after) {
        e->relax_left = 40;
        for (int k = 0; k < 3; k++) if (e->P[IDX_V + k][IDX_V + k] < 1.0f) e->P[IDX_V + k][IDX_V + k] = 1.0f;
    }
    if (e->relax_left > 0) {
        e->relax_left--;
    } else if ((int)e->accepted >= e->prm.settled_updates) {
        float lim_p = 3.0f * lr_ekf_position_sigma(e);
        if (lim_p < e->prm.max_step_pos) lim_p = e->prm.max_step_pos;
        float step_p = sqrtf(PH[0]*PH[0] + PH[1]*PH[1] + PH[2]*PH[2]) / S * fabsf(y);
        float step_a = sqrtf(PH[6]*PH[6] + PH[7]*PH[7] + PH[8]*PH[8]) / S * fabsf(y);
        if ((step_p > lim_p || step_a > e->prm.max_step_att) && e->step_run < e->prm.step_run_max) {
            e->step_run++;
            return LR_EKF_REJECTED;
        }
    }
    e->step_run = 0;

    float invS = 1.0f / S;
    float K[LR_EKF_N];
    for (int i = 0; i < LR_EKF_N; i++) K[i] = PH[i] * invS;

    e->p.x  += K[0] * y; e->p.y  += K[1] * y; e->p.z  += K[2] * y;
    e->v.x  += K[3] * y; e->v.y  += K[4] * y; e->v.z  += K[5] * y;
    e->q = lr_q_normalize(lr_q_mul(e->q, lr_q_from_rotvec(lr_v3(K[6]*y, K[7]*y, K[8]*y))));
    e->bg.x += K[9]  * y; e->bg.y += K[10] * y; e->bg.z += K[11] * y;
    e->ba.x += K[12] * y; e->ba.y += K[13] * y; e->ba.z += K[14] * y;

    for (int i = 0; i < LR_EKF_N; i++) {
        for (int j = i; j < LR_EKF_N; j++) {
            float v = e->P[i][j] - K[i] * PH[j];
            e->P[i][j] = e->P[j][i] = v;
        }
        if (e->P[i][i] < 1e-12f) e->P[i][i] = 1e-12f;
    }

    e->last_optical = t_sec;
    e->accepted++;
    e->rejected_streak = 0u;
    e->last_rms_ema = (e->accepted == 1u) ? fabsf(y) : (0.95f * e->last_rms_ema + 0.05f * fabsf(y));
    return LR_EKF_ACCEPTED;
}

float lr_ekf_position_sigma(const lr_ekf_t *e) {
    if (!e->initialized) return 10.0f;
    float tr = e->P[0][0] + e->P[1][1] + e->P[2][2];
    return (tr > 0.0f) ? sqrtf(tr) : 0.0f;
}

lr_pose_t lr_ekf_pose(const lr_ekf_t *e) { lr_pose_t r = {e->q, e->p}; return r; }

lr_pose_t lr_ekf_extrapolate(const lr_ekf_t *e, double t_sec) {
    float dt = (float)(t_sec - e->t);
    if (dt < -0.05f) dt = -0.05f;
    if (dt >  0.05f) dt =  0.05f;
    lr_pose_t r = {e->q, lr_v3_add(e->p, lr_v3_scale(e->v, dt))};
    return r;
}

bool lr_ekf_is_lost(const lr_ekf_t *e, double now_sec) {
    if (!e->initialized) return true;
    if (lr_ekf_position_sigma(e) > e->prm.max_lost_sigma) return true;
    if (lr_v3_norm(e->v) > e->prm.max_speed) return true;
    if (e->rejected_streak >= 30u && (now_sec - e->first_rejected_t) > 0.5) return true;
    if (!e->still && (now_sec - e->last_optical) > 5.0) return true;
    return false;
}
