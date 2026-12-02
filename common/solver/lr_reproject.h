#ifndef LIGHTROOM_REPROJECT_H
#define LIGHTROOM_REPROJECT_H

#include "lr_math.h"
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float phase;
    float tilt;
    float curve;
    float gib_phase;
    float gib_mag;
    float ogee_phase;
    float ogee_mag;
    bool  gen1;       /* true = Lighthouse 1.0, false = Lighthouse 2.0 */
} lr_axis_cal_t;

typedef struct {
    lr_axis_cal_t axis[2];
} lr_base_cal_t;

/* Exact sweep angle (radians) produced by point p in base frame (-z forward) */
float     lr_reproject_angle(const lr_base_cal_t *cal, int axis, lr_vec3_t p);

/* Gradient d(angle)/dp in base frame (ideal sweep-plane model, analytic) */
lr_vec3_t lr_reproject_gradient(const lr_base_cal_t *cal, int axis, lr_vec3_t p);

/* Approximate plane normal n (n . p = 0) through base origin for linear pose seeding */
lr_vec3_t lr_reproject_plane_normal(const lr_base_cal_t *cal, int axis, float angle);

#ifdef __cplusplus
}
#endif

#endif /* LIGHTROOM_REPROJECT_H */
