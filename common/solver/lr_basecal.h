#ifndef LIGHTROOM_BASECAL_H
#define LIGHTROOM_BASECAL_H

#include "lr_types.h"
#include "lr_posesolve.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Still-window base observations (Zero-Malloc, Cortex-M4F Friendly). Historical notes below
 * describe the overall flow, now implemented by the engine's universe maintenance.
 *
 * Collects per-base (axis, sensor) running median/trimmed-mean optical angle
 * snapshots while the tracker is still (or during a short burst window), then:
 * 1. For the FIRST uncalibrated base station with OOTX calibration (or default
 *    zero cal if OOTX hasn't finished yet):
 *    - Solves BaseFromBody via lr_solve_body_in_base().
 *    - Aligns the world frame Y-up using the base station's OOTX accel_dir
 *      (or Tracker IMU gravity vector), placing the tracker at world origin
 *      (0, 0, 0) (or base at height +2m if desired) -> yields exact WorldFromBase!
 * 2. For ANY ADDITIONAL base station seen simultaneously with an already-calibrated
 *    base (or while EKF tracking is valid):
 *    - Solves NewBaseFromBody via lr_solve_body_in_base().
 *    - Registers WorldFromNewBase = WorldFromBody * inverse(NewBaseFromBody)!
 *    - Works identically for LH 1.0, LH 2.0, or mixed LH 1.0 + LH 2.0 setups!
 */

#define LR_BASECAL_MAX_SAMPLES_PER_PAIR  12u

typedef struct {
    float    sum;
    uint16_t count;
    float    last_angle;
} lr_pair_accum_t;

typedef struct {
    lr_pair_accum_t pairs[2][LR_MAX_SENSORS]; /* [axis][sensor] */
    uint32_t        total_samples;
    double          last_t;
} lr_basecal_channel_t;

typedef struct {
    lr_basecal_channel_t ch[LR_MAX_BASES];
    lr_vec3_t            accel_sum;
    lr_vec3_t            gyro_sum;
    uint32_t             imu_count;
    bool                 world_established;
    double               window_start_t;
} lr_basecal_t;

void lr_basecal_init(lr_basecal_t *bc);
void lr_basecal_reset_window(lr_basecal_t *bc);
void lr_basecal_add_imu(lr_basecal_t *bc, lr_vec3_t gyro_body, lr_vec3_t accel_body);
void lr_basecal_add_angle(lr_basecal_t *bc, const lr_angle_obs_t *obs);

/* One channel's BaseFromBody solved from the averaged angles of the current still window. */
typedef struct {
    bool      ok;
    lr_pose_t base_from_body;
    float     rms;
    int       used;
} lr_basecal_fit_t;

/* Gravity "up" in the body frame from the still window's mean accelerometer (false if unknown). */
bool lr_basecal_up_body(const lr_basecal_t *bc, lr_vec3_t *up);

/*
 * Solve BaseFromBody for every channel in want_mask that has a calibration and enough averaged
 * observations. Returns the number of channels solved. Turning these into base poses (world
 * creation, relationships, merges) is the engine's universe maintenance (lr_engine.c).
 */
int lr_basecal_solve_channels(
    lr_basecal_t            *bc,
    const lr_device_model_t *dev,
    const lr_base_station_t  stations[LR_MAX_BASES],
    uint32_t                 want_mask,
    lr_basecal_fit_t         out[LR_MAX_BASES]
);

#ifdef __cplusplus
}
#endif

#endif /* LIGHTROOM_BASECAL_H */
