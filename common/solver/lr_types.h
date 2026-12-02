#ifndef LIGHTROOM_TYPES_H
#define LIGHTROOM_TYPES_H

#include "lr_math.h"
#include "lr_reproject.h"
#include "lr_ootx.h"
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define LR_MAX_SENSORS        32u
#define LR_MAX_LH2_CHANNELS   16u
#define LR_FIRST_LH1_SLOT     16u
#define LR_MAX_LH1_BASES       2u
#define LR_MAX_BASES          (LR_MAX_LH2_CHANNELS + LR_MAX_LH1_BASES) /* 18 slots */

/* Tracker rigid geometry & IMU calibration (loaded from stored_conf JSON) */
typedef struct {
    uint8_t   num_sensors;
    int8_t    port_to_sensor[LR_MAX_SENSORS]; /* FPGA channel -> index into points[] (-1 if unused) */
    lr_vec3_t points[LR_MAX_SENSORS];         /* Sensor 3D coordinates in body frame (meters) */
    lr_vec3_t normals[LR_MAX_SENSORS];        /* Sensor outward unit normals in body frame */

    /* IMU calibration (from stored_conf JSON) */
    lr_vec3_t acc_bias;
    lr_vec3_t acc_scale;
    lr_vec3_t gyro_bias;
    lr_vec3_t gyro_scale;
    lr_mat3_t body_from_imu;                  /* Rotation from IMU frame to body frame */
    lr_vec3_t imu_pos_in_body;                /* IMU origin in body frame (meters) */
    float     acc_lsb;                        /* m/s^2 per raw int16 LSB */
    float     gyro_lsb;                       /* rad/s per raw int16 LSB */
    uint8_t   gyro_range_mode;                /* 0..3 -> 250/500/1000/2000 dps */
    uint8_t   accel_range_mode;               /* 0..3 -> 2/4/8/16 g */
} lr_device_model_t;

/* One calibrated sweep angle observation (unified for LH 1.0 & LH 2.0) */
typedef struct {
    double  t_sec;     /* Tracker time in seconds (high precision) */
    uint8_t channel;   /* 0..15 = LH2 ch1..16, 16..17 = LH1 Base 0/1 */
    uint8_t axis;      /* Laser plane 0 or 1 */
    uint8_t sensor;    /* Index into lr_device_model_t.points[] */
    uint8_t revs;      /* Bridged revolutions since last sync (0 = fresh) */
    float   angle;     /* Calibrated sweep angle in radians */
} lr_angle_obs_t;

/* State of one Base Station (LH1 or LH2) */
typedef struct {
    uint8_t       slot;             /* 0..17 */
    uint8_t       gen;              /* 1 = LH1, 2 = LH2 */
    uint32_t      id;               /* Serial ID from OOTX */
    uint16_t      fw_version;
    uint8_t       model;
    int8_t        accel_dir[3];     /* Gravity direction in base frame (OOTX) */
    lr_base_cal_t cal;              /* Factory optical calibration */
    lr_pose_t     world_from_base;  /* Solved base pose in world frame (Y-up); the committed pose
                                       the tracker computes with */
    float         calib_rms;        /* Base pose fit RMS (rad) */
    bool          has_cal;          /* True once OOTX decoded (or default cal loaded) */
    bool          has_pose;         /* True once world_from_base is solved */
    bool          active;           /* Currently seen */
    uint32_t      sync_count;
    uint32_t      angle_count;
    /* Universe maintenance (SteamVR lighthouse DB semantics, see lr_engine.c) */
    lr_pose_t     pending_pose;     /* persisted pose not committed yet (small move of the base
                                       being tracked from: applied at the next pose bootstrap) */
    bool          has_pending;
    bool          has_reset_count;
    uint8_t       reset_count;      /* OOTX sys_unlock_count: changes when the base was power
                                       cycled or bumped */
    float         pose_var;         /* accumulated variance of the pose (rad^2-ish, as SteamVR) */
    uint16_t      pose_updates;     /* times a relationship moved this base */
} lr_base_station_t;

static inline bool lr_base_usable(const lr_base_station_t *b) {
    return b && b->has_cal && b->has_pose;
}

static inline void lr_device_set_imu_ranges(lr_device_model_t *dev, uint8_t gyro_mode, uint8_t accel_mode) {
    static const float gyro_dps[4]  = {250.0f, 500.0f, 1000.0f, 2000.0f};
    static const float accel_g[4]   = {2.0f, 4.0f, 8.0f, 16.0f};
    dev->gyro_range_mode  = gyro_mode & 3u;
    dev->accel_range_mode = accel_mode & 3u;
    dev->gyro_lsb  = (LR_PI / 180.0f) * gyro_dps[dev->gyro_range_mode] / 32768.0f;
    dev->acc_lsb   = LR_GRAVITY * accel_g[dev->accel_range_mode] / 32768.0f;
}

/* Optional hook called from long solver loops (base-pose search, pose bootstrap).
 * Firmware points it at its watchdog feed; NULL on the host. */
extern void (*lr_solver_yield_hook)(void);
static inline void lr_solver_yield(void) { if (lr_solver_yield_hook) lr_solver_yield_hook(); }

#ifdef __cplusplus
}
#endif

#endif /* LIGHTROOM_TYPES_H */
