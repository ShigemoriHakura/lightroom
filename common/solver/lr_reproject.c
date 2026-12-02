#include "lr_reproject.h"

static void cal_series(float s, float *out_m, float *out_a) {
    static const float f[6] = {
        -8.0108022e-06f, 0.0028679863f, 5.36852550e-06f,
         0.0076069798f,  0.0f,          0.0f
    };
    float m = f[0];
    float a = 0.0f;
    for (int i = 1; i < 6; i++) {
        a = a * s + m;
        m = m * s + f[i];
    }
    *out_m = m;
    *out_a = a;
}

static float angle_lh1(const lr_axis_cal_t *c, int axis, lr_vec3_t p) {
    float X = p.x;
    float Y = p.y;
    float Z = -p.z;
    if (axis == 1) {
        X = -p.y;
        Y = p.x;
    }
    float h = atan2f(Z, X) - c->phase;
    float r = hypotf(X, Z);
    if (r > 1e-9f) {
        h -= asinf(lr_clampf(tanf(c->tilt) * Y / r, -1.0f, 1.0f));
    }
    h -= c->gib_mag * cosf(h + c->gib_phase);
    float e = atan2f(Y, Z);
    return h + c->curve * e * e - LR_HALF_PI;
}

float lr_reproject_angle(const lr_base_cal_t *cal, int axis, lr_vec3_t p) {
    const lr_axis_cal_t *c = &cal->axis[axis & 1];
    if (c->gen1) {
        return angle_lh1(c, axis & 1, p);
    }
    float X = p.x;
    float Y = p.y;
    float Z = -p.z;
    float B = atan2f(Z, X);
    float sign = (axis == 0) ? 1.0f : -1.0f;
    float ydeg = c->tilt + sign * (LR_PI / 6.0f);
    float tanA = tanf(ydeg);
    float normXZ = sqrtf(X*X + Z*Z);
    float asinArg = (normXZ > 1e-9f) ? (tanA * Y / normXZ) : 0.0f;
    float sinY = sinf(ydeg);
    float cosY = cosf(ydeg);
    float sinPart = sinf(B - asinf(lr_clampf(asinArg, -1.0f, 1.0f)) + c->ogee_phase) * c->ogee_mag;
    float normXYZ = sqrtf(X*X + Y*Y + Z*Z);
    float elevation = (normXYZ > 1e-9f) ? (Y / normXYZ / cosY) : 0.0f;
    float mod = 0.0f, acc = 0.0f;
    cal_series(asinf(lr_clampf(elevation, -1.0f, 1.0f)), &mod, &acc);
    float curved = sinPart + c->curve;
    float denom = cosY - acc * curved * sinY;
    float asinOut2 = asinf(lr_clampf(asinArg + (fabsf(denom) > 1e-9f ? mod * curved / denom : 0.0f), -1.0f, 1.0f));
    float sinOut2 = sinf(B - asinOut2 + c->gib_phase);
    return B - asinOut2 + sinOut2 * c->gib_mag - c->phase - LR_HALF_PI;
}

/* d(angle)/dp of the ideal sweep-plane model angle = atan2(Z, X) - asin(tanA * Y / |XZ|):
 * the gibbous / curvature / ogee terms are milliradian-level, so Gauss-Newton with this Jacobian
 * converges to the same minimum (residuals always use the exact model above) at a fraction of
 * the cost of central differences (6 full reprojections, ~11 transcendental calls each). */
lr_vec3_t lr_reproject_gradient(const lr_base_cal_t *cal, int axis, lr_vec3_t p) {
    const lr_axis_cal_t *c = &cal->axis[axis & 1];
    bool swap = c->gen1 && (axis & 1);
    float X = swap ? -p.y : p.x;
    float Y = swap ?  p.x : p.y;
    float Z = -p.z;
    float tanA = c->gen1 ? tanf(c->tilt)
                         : tanf(c->tilt + (((axis & 1) == 0) ? 1.0f : -1.0f) * (LR_PI / 6.0f));
    float r2 = X * X + Z * Z;
    if (r2 < 1e-12f) return lr_v3(0.0f, 0.0f, 0.0f);
    float inv_r2 = 1.0f / r2;
    float inv_r = sqrtf(inv_r2);
    float u = tanA * Y * inv_r;
    /* outside the fan the exact model clamps the asin argument, so that term is constant */
    float k = (fabsf(u) < 0.999f) ? 1.0f / sqrtf(1.0f - u * u) : 0.0f;
    /* B = atan2(Z, X), C = asin(u), angle = B - C */
    float dX = -Z * inv_r2 + k * u * X * inv_r2;
    float dY = -k * tanA * inv_r;
    float dZ =  X * inv_r2 + k * u * Z * inv_r2;
    if (swap) return lr_v3(dY, -dX, -dZ);
    return lr_v3(dX, dY, -dZ);
}

lr_vec3_t lr_reproject_plane_normal(const lr_base_cal_t *cal, int axis, float angle) {
    const lr_axis_cal_t *c = &cal->axis[axis & 1];
    if (c->gen1) {
        float h0 = angle + LR_HALF_PI;
        for (int k = 0; k < 4; k++) {
            h0 = angle + LR_HALF_PI + c->gib_mag * cosf(h0 + c->gib_phase);
        }
        float s = sinf(h0 + c->phase);
        float co = cosf(h0 + c->phase);
        float tn = tanf(c->tilt);
        if ((axis & 1) == 1) {
            return lr_v3(-tn, s, -co);
        }
        return lr_v3(s, tn, co);
    }
    float theta = angle + c->phase + LR_HALF_PI;
    for (int k = 0; k < 4; k++) {
        theta = angle + c->phase + LR_HALF_PI - c->gib_mag * sinf(theta + c->gib_phase);
    }
    float sign = ((axis & 1) == 0) ? 1.0f : -1.0f;
    float tanA = tanf(c->tilt + sign * (LR_PI / 6.0f));
    return lr_v3(sinf(theta), tanA, cosf(theta));
}
