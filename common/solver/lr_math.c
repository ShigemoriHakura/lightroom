#include "lr_math.h"
#include <string.h>

lr_quat_t lr_q_from_rotvec(lr_vec3_t rv) {
    float ang = lr_v3_norm(rv);
    if (ang < 1e-7f) {
        lr_quat_t q = {1.0f, 0.5f * rv.x, 0.5f * rv.y, 0.5f * rv.z};
        return lr_q_normalize(q);
    }
    float half = 0.5f * ang;
    float s = sinf(half) / ang;
    lr_quat_t q = {cosf(half), rv.x * s, rv.y * s, rv.z * s};
    return q;
}

lr_vec3_t lr_q_to_rotvec(lr_quat_t q) {
    q = lr_q_normalize(q);
    float vnorm = sqrtf(q.x*q.x + q.y*q.y + q.z*q.z);
    if (vnorm < 1e-7f) {
        return lr_v3(2.0f * q.x, 2.0f * q.y, 2.0f * q.z);
    }
    float ang = 2.0f * atan2f(vnorm, q.w);
    float s = ang / vnorm;
    return lr_v3(q.x * s, q.y * s, q.z * s);
}

lr_mat3_t lr_q_to_mat3(lr_quat_t q) {
    q = lr_q_normalize(q);
    float w = q.w, x = q.x, y = q.y, z = q.z;
    lr_mat3_t m;
    m.m[0][0] = 1.0f - 2.0f*(y*y + z*z);
    m.m[0][1] = 2.0f*(x*y - w*z);
    m.m[0][2] = 2.0f*(x*z + w*y);
    m.m[1][0] = 2.0f*(x*y + w*z);
    m.m[1][1] = 1.0f - 2.0f*(x*x + z*z);
    m.m[1][2] = 2.0f*(y*z - w*x);
    m.m[2][0] = 2.0f*(x*z - w*y);
    m.m[2][1] = 2.0f*(y*z + w*x);
    m.m[2][2] = 1.0f - 2.0f*(x*x + y*y);
    return m;
}

lr_quat_t lr_q_from_mat3(lr_mat3_t m) {
    lr_quat_t q;
    float tr = m.m[0][0] + m.m[1][1] + m.m[2][2];
    if (tr > 0.0f) {
        float s = 0.5f / sqrtf(tr + 1.0f);
        q.w = 0.25f / s;
        q.x = (m.m[2][1] - m.m[1][2]) * s;
        q.y = (m.m[0][2] - m.m[2][0]) * s;
        q.z = (m.m[1][0] - m.m[0][1]) * s;
    } else if (m.m[0][0] > m.m[1][1] && m.m[0][0] > m.m[2][2]) {
        float s = 2.0f * sqrtf(1.0f + m.m[0][0] - m.m[1][1] - m.m[2][2]);
        q.w = (m.m[2][1] - m.m[1][2]) / s;
        q.x = 0.25f * s;
        q.y = (m.m[0][1] + m.m[1][0]) / s;
        q.z = (m.m[0][2] + m.m[2][0]) / s;
    } else if (m.m[1][1] > m.m[2][2]) {
        float s = 2.0f * sqrtf(1.0f + m.m[1][1] - m.m[0][0] - m.m[2][2]);
        q.w = (m.m[0][2] - m.m[2][0]) / s;
        q.x = (m.m[0][1] + m.m[1][0]) / s;
        q.y = 0.25f * s;
        q.z = (m.m[1][2] + m.m[2][1]) / s;
    } else {
        float s = 2.0f * sqrtf(1.0f + m.m[2][2] - m.m[0][0] - m.m[1][1]);
        q.w = (m.m[1][0] - m.m[0][1]) / s;
        q.x = (m.m[0][2] + m.m[2][0]) / s;
        q.y = (m.m[1][2] + m.m[2][1]) / s;
        q.z = 0.25f * s;
    }
    return lr_q_normalize(q);
}

lr_quat_t lr_q_between(lr_vec3_t a, lr_vec3_t b) {
    a = lr_v3_normalize(a);
    b = lr_v3_normalize(b);
    lr_vec3_t axis = lr_v3_cross(a, b);
    float s = lr_v3_norm(axis);
    float c = lr_v3_dot(a, b);
    if (s < 1e-6f) {
        if (c > 0.0f) return lr_q_identity();
        lr_vec3_t ortho = (fabsf(a.x) < 0.9f) ? lr_v3(1.0f, 0.0f, 0.0f) : lr_v3(0.0f, 1.0f, 0.0f);
        return lr_q_from_rotvec(lr_v3_scale(lr_v3_normalize(lr_v3_cross(a, ortho)), LR_PI));
    }
    return lr_q_from_rotvec(lr_v3_scale(axis, atan2f(s, c) / s));
}

lr_mat3_t lr_m3_mul(lr_mat3_t a, lr_mat3_t b) {
    lr_mat3_t r;
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            r.m[i][j] = a.m[i][0]*b.m[0][j] + a.m[i][1]*b.m[1][j] + a.m[i][2]*b.m[2][j];
        }
    }
    return r;
}

lr_mat3_t lr_m3_transpose(lr_mat3_t a) {
    lr_mat3_t r;
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            r.m[i][j] = a.m[j][i];
    return r;
}

lr_vec3_t lr_m3_mul_v3(lr_mat3_t a, lr_vec3_t v) {
    return lr_v3(
        a.m[0][0]*v.x + a.m[0][1]*v.y + a.m[0][2]*v.z,
        a.m[1][0]*v.x + a.m[1][1]*v.y + a.m[1][2]*v.z,
        a.m[2][0]*v.x + a.m[2][1]*v.y + a.m[2][2]*v.z
    );
}

float lr_m3_det(lr_mat3_t m) {
    return m.m[0][0]*(m.m[1][1]*m.m[2][2] - m.m[1][2]*m.m[2][1])
         - m.m[0][1]*(m.m[1][0]*m.m[2][2] - m.m[1][2]*m.m[2][0])
         + m.m[0][2]*(m.m[1][0]*m.m[2][1] - m.m[1][1]*m.m[2][0]);
}

bool lr_jacobi_eigen_sym(int n, float *A, float *V, float *evals, int max_sweeps) {
    /* Initialize V = I */
    memset(V, 0, (size_t)(n * n) * sizeof(float));
    for (int i = 0; i < n; i++) V[i*n + i] = 1.0f;

    for (int sweep = 0; sweep < max_sweeps; sweep++) {
        float off_max = 0.0f;
        for (int p = 0; p < n - 1; p++) {
            for (int q = p + 1; q < n; q++) {
                float apq = A[p*n + q];
                float abs_apq = fabsf(apq);
                if (abs_apq > off_max) off_max = abs_apq;
                if (abs_apq < 1e-12f) continue;

                float app = A[p*n + p];
                float aqq = A[q*n + q];
                float tau = (aqq - app) / (2.0f * apq);
                float t = (tau >= 0.0f)
                    ? (1.0f / (tau + sqrtf(1.0f + tau*tau)))
                    : (-1.0f / (-tau + sqrtf(1.0f + tau*tau)));
                float c = 1.0f / sqrtf(1.0f + t*t);
                float s = t * c;

                A[p*n + p] = app - t * apq;
                A[q*n + q] = aqq + t * apq;
                A[p*n + q] = 0.0f;
                A[q*n + p] = 0.0f;

                for (int k = 0; k < n; k++) {
                    if (k == p || k == q) continue;
                    float akp = A[k*n + p];
                    float akq = A[k*n + q];
                    float np = c * akp - s * akq;
                    float nq = s * akp + c * akq;
                    A[k*n + p] = A[p*n + k] = np;
                    A[k*n + q] = A[q*n + k] = nq;
                }
                for (int k = 0; k < n; k++) {
                    float vkp = V[k*n + p];
                    float vkq = V[k*n + q];
                    V[k*n + p] = c * vkp - s * vkq;
                    V[k*n + q] = s * vkp + c * vkq;
                }
            }
        }
        if (off_max < 1e-9f) break;
    }

    for (int i = 0; i < n; i++) evals[i] = A[i*n + i];

    /* Sort eigenvalues ascending and reorder eigenvectors (columns of V) */
    for (int i = 0; i < n - 1; i++) {
        int min_idx = i;
        for (int j = i + 1; j < n; j++) {
            if (evals[j] < evals[min_idx]) min_idx = j;
        }
        if (min_idx != i) {
            float tmp = evals[i];
            evals[i] = evals[min_idx];
            evals[min_idx] = tmp;
            for (int r = 0; r < n; r++) {
                float vt = V[r*n + i];
                V[r*n + i] = V[r*n + min_idx];
                V[r*n + min_idx] = vt;
            }
        }
    }
    return true;
}

bool lr_m3_nearest_rotation(lr_mat3_t m, lr_mat3_t *out_r, float *out_scale) {
    /* Polar decomposition via symmetric eigendecomposition of M^T M = V D V^T.
     * R = M * V * D^(-1/2) * V^T, scale = mean(sqrt(D_i)). */
    lr_mat3_t mt = lr_m3_transpose(m);
    lr_mat3_t mtm = lr_m3_mul(mt, m);
    float A[9], V[9], evals[3];
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            A[i*3 + j] = mtm.m[i][j];

    lr_jacobi_eigen_sym(3, A, V, evals, 30);

    float inv_s[3];
    float scale_sum = 0.0f;
    for (int i = 0; i < 3; i++) {
        if (evals[i] <= 1e-12f) return false;
        float s = sqrtf(evals[i]);
        scale_sum += s;
        inv_s[i] = 1.0f / s;
    }

    /* S_inv = V * diag(inv_s) * V^T */
    lr_mat3_t sinv;
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            sinv.m[i][j] = V[i*3+0]*inv_s[0]*V[j*3+0]
                         + V[i*3+1]*inv_s[1]*V[j*3+1]
                         + V[i*3+2]*inv_s[2]*V[j*3+2];
        }
    }
    lr_mat3_t r = lr_m3_mul(m, sinv);
    if (lr_m3_det(r) < 0.0f) {
        /* Flip smallest singular direction to enforce det(R) = +1 */
        inv_s[0] = -inv_s[0];
        for (int i = 0; i < 3; i++) {
            for (int j = 0; j < 3; j++) {
                sinv.m[i][j] = V[i*3+0]*inv_s[0]*V[j*3+0]
                             + V[i*3+1]*inv_s[1]*V[j*3+1]
                             + V[i*3+2]*inv_s[2]*V[j*3+2];
            }
        }
        r = lr_m3_mul(m, sinv);
    }
    *out_r = r;
    if (out_scale) *out_scale = scale_sum / 3.0f;
    return true;
}

bool lr_solve_linear_6x6(float A[6][6], float b[6], float x[6]) {
    float M[6][7];
    for (int i = 0; i < 6; i++) {
        for (int j = 0; j < 6; j++) M[i][j] = A[i][j];
        M[i][6] = b[i];
    }
    for (int col = 0; col < 6; col++) {
        int piv = col;
        float maxv = fabsf(M[col][col]);
        for (int r = col + 1; r < 6; r++) {
            float v = fabsf(M[r][col]);
            if (v > maxv) { maxv = v; piv = r; }
        }
        if (maxv < 1e-12f) return false;
        if (piv != col) {
            for (int j = col; j < 7; j++) {
                float t = M[col][j]; M[col][j] = M[piv][j]; M[piv][j] = t;
            }
        }
        float inv_p = 1.0f / M[col][col];
        for (int r = col + 1; r < 6; r++) {
            float f = M[r][col] * inv_p;
            for (int j = col + 1; j < 7; j++) M[r][j] -= f * M[col][j];
        }
    }
    for (int i = 5; i >= 0; i--) {
        float s = M[i][6];
        for (int j = i + 1; j < 6; j++) s -= M[i][j] * x[j];
        x[i] = s / M[i][i];
    }
    return true;
}
