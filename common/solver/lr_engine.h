#ifndef LIGHTROOM_ENGINE_H
#define LIGHTROOM_ENGINE_H

#include "lr_types.h"
#include "lr_lh1_tdm.h"
#include "lr_lh2_sob.h"
#include "lr_basecal.h"
#include "lr_ekf.h"
#include "../protocol/lightroom_proto.h"
#include "../protocol/watchman_proto.h"

#ifdef __cplusplus
extern "C" {
#endif

#define LR_BOOT_OBS_CAP  40u

typedef struct {
    lr_device_model_t dev;
    lr_lh1_tdm_t      lh1;
    lr_lh2_sob_t      lh2;
    lr_base_station_t stations[LR_MAX_BASES];
    lr_basecal_t      basecal;
    lr_ekf_t          ekf;

    lr_angle_obs_t    boot_obs[LR_BOOT_OBS_CAP];
    uint16_t          boot_count;
    double            boot_window_t;

    lr_vec3_t         last_gyro_body;
    lr_vec3_t         last_accel_body;
    double            last_imu_t;
    bool              have_imu;

    lr_output_mode_t  output_mode;
    uint8_t           pose_seq;
    uint32_t          total_imu;
    uint32_t          total_lh1_angles;
    uint32_t          total_lh2_angles;
    uint32_t          total_base_solves;
    double            last_basecal_try_t;
    double            last_solve_try_t;
    double            last_coarse_try_t;   /* coarse pose search is ~100x a seeded solve: rate-limit it */

    /* Universe maintenance (SteamVR lighthouse DB semantics, see lr_engine.c) */
    bool              rel_done[LR_MAX_BASES];  /* relationship produced in this tracking session */
    double            last_angle_t[LR_MAX_BASES];
    double            rel_rearm_t;
    double            last_sanity_t;
    uint32_t          total_relationships;
    uint32_t          total_base_moves;        /* relationships that moved an already placed base */
    uint32_t          misattributions;         /* channel now carries another base (OOTX id) */
    uint32_t          base_bumps;              /* OOTX reset count changed */
    uint32_t          tracking_resets;         /* sanity-check resets (optical timeout, range, NaN) */
    uint32_t          inconsistent_events;     /* a placed base disagreed with the track */
    uint16_t          win_acc[LR_MAX_BASES], win_rej[LR_MAX_BASES];  /* EKF updates, this window */
    uint8_t           bad_windows[LR_MAX_BASES];
    bool              suspect[LR_MAX_BASES];   /* placed base whose angles the track rejects */
    double            win_t0;
    bool              db_dirty;                /* base poses changed since the last save */
    double            db_change_t;

    /* optional observer of every decoded angle (diagnostics) */
    void            (*angle_hook)(void *ctx, const lr_angle_obs_t *obs);
    void             *angle_hook_ctx;
} lr_engine_t;

void lr_engine_init(lr_engine_t *eng, const lr_device_model_t *dev);
void lr_engine_set_output_mode(lr_engine_t *eng, lr_output_mode_t mode);
void lr_engine_clear_base_poses(lr_engine_t *eng);
void lr_engine_reset_ekf(lr_engine_t *eng);
void lr_engine_set_base(lr_engine_t *eng, uint8_t slot, const lr_base_station_t *st);
/* After loading stations from storage: clear run-time fields, keep poses / calibration. */
void lr_engine_stations_loaded(lr_engine_t *eng);
/* Stations as they should be persisted: pending (not yet committed) poses replace the
 * committed ones, as SteamVR saves the persisted slot. */
void lr_engine_export_stations(const lr_engine_t *eng, lr_base_station_t out[LR_MAX_BASES]);

void lr_engine_feed_imu_raw(lr_engine_t *eng, double t_sec, const int16_t acc[3], const int16_t gyro[3]);
bool lr_engine_feed_lh1_pulse(lr_engine_t *eng, uint8_t port, int64_t start_t48, uint16_t length_ticks);
bool lr_engine_feed_lh2_sync(lr_engine_t *eng, int64_t t96, uint8_t channel, uint8_t ootx_bit);
bool lr_engine_feed_lh2_sweep(lr_engine_t *eng, int64_t t96, uint8_t channel, uint8_t port);
/* One iCE40 demod record (window of 32 BMC bits) plus the centre of the light envelope it lies
 * in (96 MHz ticks, from the pulse FIFO; < 0 = unknown: the record then only updates the sync). */
bool lr_engine_feed_lh2_demod(lr_engine_t *eng, uint8_t port, uint8_t half_clock, int64_t t48, uint32_t lfsr_bits,
                              uint32_t valid_mask, int64_t sweep_t96);
void lr_engine_feed_angle(lr_engine_t *eng, const lr_angle_obs_t *obs);

void lr_engine_build_pose_report(lr_engine_t *eng, uint8_t battery_pct, uint8_t buttons, lr_pose_hid_report_t *out);
void lr_engine_build_base_report(const lr_engine_t *eng, uint8_t slot, lr_base_hid_report_t *out);
uint8_t lr_engine_calibrated_base_count(const lr_engine_t *eng);

#ifdef __cplusplus
}
#endif

#endif /* LIGHTROOM_ENGINE_H */

