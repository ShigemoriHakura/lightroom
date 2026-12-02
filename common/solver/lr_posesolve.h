#ifndef LIGHTROOM_POSESOLVE_H
#define LIGHTROOM_POSESOLVE_H

#include "lr_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define LR_MAX_SOLVE_OBS  128u

typedef struct {
    bool    ok;
    int     used;
    int     bases;
    int     back_facing;
    float   rms;
} lr_pose_fit_t;

/* Solve base_from_body for ONE base station (used for automatic base station calibration).
 * up_body / up_base are optional unit "up" vectors in body/base frames (may be NULL). */
lr_pose_fit_t lr_solve_body_in_base(
    const lr_angle_obs_t    *obs,
    int                      num_obs,
    const lr_device_model_t *dev,
    const lr_base_cal_t     *cal,
    const lr_vec3_t         *up_body,
    const lr_vec3_t         *up_base,
    lr_pose_t               *out_base_from_body
);

/* Solve world_from_body from observations of one or more calibrated base stations. */
lr_pose_fit_t lr_solve_world_pose(
    const lr_angle_obs_t    *obs,
    int                      num_obs,
    const lr_device_model_t *dev,
    const lr_base_station_t  stations[LR_MAX_BASES],
    const lr_vec3_t         *up_body,
    bool                     allow_coarse_search,
    lr_pose_t               *out_world_from_body
);

#ifdef __cplusplus
}
#endif

#endif /* LIGHTROOM_POSESOLVE_H */
