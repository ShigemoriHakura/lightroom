#ifndef LIGHTROOM_MATH_H
#define LIGHTROOM_MATH_H

#include <stdint.h>
#include <stdbool.h>
#include <math.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifndef LR_PI
#define LR_PI       3.14159265358979323846f
#endif
#ifndef LR_TWO_PI
#define LR_TWO_PI   6.28318530717958647692f
#endif
#ifndef LR_HALF_PI
#define LR_HALF_PI  1.57079632679489661923f
#endif
#define LR_GRAVITY  9.80665f

typedef struct {
    float x, y, z;
} lr_vec3_t;

typedef struct {
    float w, x, y, z;
} lr_quat_t;

typedef struct {
    float m[3][3];
} lr_mat3_t;

typedef struct {
    lr_quat_t rot;
    lr_vec3_t pos;
} lr_pose_t;

static inline float lr_clampf(float v, float lo, float hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

static inline float lr_wrap_pi(float a) {
    a = fmodf(a + LR_PI, LR_TWO_PI);
    if (a < 0.0f) a += LR_TWO_PI;
    return a - LR_PI;
}

static inline lr_vec3_t lr_v3(float x, float y, float z) {
    lr_vec3_t v = {x, y, z};
    return v;
}

static inline lr_vec3_t lr_v3_add(lr_vec3_t a, lr_vec3_t b) {
    return lr_v3(a.x + b.x, a.y + b.y, a.z + b.z);
}

static inline lr_vec3_t lr_v3_sub(lr_vec3_t a, lr_vec3_t b) {
    return lr_v3(a.x - b.x, a.y - b.y, a.z - b.z);
}

static inline lr_vec3_t lr_v3_scale(lr_vec3_t a, float s) {
    return lr_v3(a.x * s, a.y * s, a.z * s);
}

static inline lr_vec3_t lr_v3_neg(lr_vec3_t a) {
    return lr_v3(-a.x, -a.y, -a.z);
}

static inline float lr_v3_dot(lr_vec3_t a, lr_vec3_t b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

static inline lr_vec3_t lr_v3_cross(lr_vec3_t a, lr_vec3_t b) {
    return lr_v3(
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x
    );
}

static inline float lr_v3_norm2(lr_vec3_t a) {
    return lr_v3_dot(a, a);
}

static inline float lr_v3_norm(lr_vec3_t a) {
    return sqrtf(lr_v3_norm2(a));
}

static inline lr_vec3_t lr_v3_normalize(lr_vec3_t a) {
    float n = lr_v3_norm(a);
    if (n < 1e-12f) return lr_v3(0.0f, 0.0f, 0.0f);
    return lr_v3_scale(a, 1.0f / n);
}

static inline lr_quat_t lr_q_identity(void) {
    lr_quat_t q = {1.0f, 0.0f, 0.0f, 0.0f};
    return q;
}

static inline lr_quat_t lr_q_conj(lr_quat_t q) {
    lr_quat_t r = {q.w, -q.x, -q.y, -q.z};
    return r;
}

static inline lr_quat_t lr_q_normalize(lr_quat_t q) {
    float n = sqrtf(q.w*q.w + q.x*q.x + q.y*q.y + q.z*q.z);
    if (n < 1e-12f) return lr_q_identity();
    float inv = 1.0f / n;
    lr_quat_t r = {q.w * inv, q.x * inv, q.y * inv, q.z * inv};
    if (r.w < 0.0f) {
        r.w = -r.w; r.x = -r.x; r.y = -r.y; r.z = -r.z;
    }
    return r;
}

static inline lr_quat_t lr_q_mul(lr_quat_t a, lr_quat_t b) {
    lr_quat_t r;
    r.w = a.w*b.w - a.x*b.x - a.y*b.y - a.z*b.z;
    r.x = a.w*b.x + a.x*b.w + a.y*b.z - a.z*b.y;
    r.y = a.w*b.y - a.x*b.z + a.y*b.w + a.z*b.x;
    r.z = a.w*b.z + a.x*b.y - a.y*b.x + a.z*b.w;
    return r;
}

static inline lr_vec3_t lr_q_rotate(lr_quat_t q, lr_vec3_t v) {
    lr_vec3_t u = lr_v3(q.x, q.y, q.z);
    lr_vec3_t t = lr_v3_scale(lr_v3_cross(u, v), 2.0f);
    return lr_v3_add(lr_v3_add(v, lr_v3_scale(t, q.w)), lr_v3_cross(u, t));
}

lr_quat_t lr_q_from_rotvec(lr_vec3_t rv);
lr_vec3_t lr_q_to_rotvec(lr_quat_t q);
lr_mat3_t lr_q_to_mat3(lr_quat_t q);
lr_quat_t lr_q_from_mat3(lr_mat3_t m);
lr_quat_t lr_q_between(lr_vec3_t a, lr_vec3_t b);

static inline lr_mat3_t lr_m3_identity(void) {
    lr_mat3_t r = {{{1,0,0},{0,1,0},{0,0,1}}};
    return r;
}

static inline lr_mat3_t lr_m3_skew(lr_vec3_t v) {
    lr_mat3_t r = {{{0.0f, -v.z, v.y}, {v.z, 0.0f, -v.x}, {-v.y, v.x, 0.0f}}};
    return r;
}

lr_mat3_t lr_m3_mul(lr_mat3_t a, lr_mat3_t b);
lr_mat3_t lr_m3_transpose(lr_mat3_t a);
lr_vec3_t lr_m3_mul_v3(lr_mat3_t a, lr_vec3_t v);
float     lr_m3_det(lr_mat3_t m);
bool      lr_m3_nearest_rotation(lr_mat3_t m, lr_mat3_t *out_r, float *out_scale);

static inline lr_pose_t lr_pose_identity(void) {
    lr_pose_t p = {lr_q_identity(), lr_v3(0.0f, 0.0f, 0.0f)};
    return p;
}

static inline lr_vec3_t lr_pose_apply(lr_pose_t p, lr_vec3_t v) {
    return lr_v3_add(lr_q_rotate(p.rot, v), p.pos);
}

static inline lr_pose_t lr_pose_mul(lr_pose_t a, lr_pose_t b) {
    lr_pose_t r;
    r.rot = lr_q_normalize(lr_q_mul(a.rot, b.rot));
    r.pos = lr_v3_add(lr_q_rotate(a.rot, b.pos), a.pos);
    return r;
}

static inline lr_pose_t lr_pose_inverse(lr_pose_t p) {
    lr_pose_t r;
    r.rot = lr_q_conj(p.rot);
    r.pos = lr_v3_neg(lr_q_rotate(r.rot, p.pos));
    return r;
}

static inline lr_pose_t lr_pose_step(lr_pose_t base, const float delta[6]) {
    lr_pose_t r;
    r.rot = lr_q_normalize(lr_q_mul(base.rot, lr_q_from_rotvec(lr_v3(delta[0], delta[1], delta[2]))));
    r.pos = lr_v3_add(base.pos, lr_v3(delta[3], delta[4], delta[5]));
    return r;
}

/* Linear algebra helpers (zero-malloc, fixed-size) */
bool lr_solve_linear_6x6(float A[6][6], float b[6], float x[6]);
bool lr_jacobi_eigen_sym(int n, float *A, float *V, float *evals, int max_sweeps);

#ifdef __cplusplus
}
#endif

#endif /* LIGHTROOM_MATH_H */
