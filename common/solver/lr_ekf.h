#ifndef LIGHTROOM_EKF_H
#define LIGHTROOM_EKF_H

#include "lr_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define LR_EKF_MAX_GAP_S 0.5   /* longer propagation = time-base jump or stall: re-bootstrap */
#define LR_EKF_COV_STEP_S 0.005f  /* covariance propagation step */
#define LR_EKF_N 15 /* p[3], v[3], theta[3], bg[3], ba[3] */

typedef enum {
    LR_EKF_ACCEPTED = 0,
    LR_EKF_REJECTED = 1,
    LR_EKF_SKIPPED  = 2
} lr_ekf_result_t;

typedef struct {
    float gyro_noise;
    float accel_noise;
    float gyro_bias_walk;
    float accel_bias_walk;
    float angle_sigma;
    float gate_sigma;
    float imu_hold;
    float no_imu_accel_noise;
    float no_imu_gyro_noise;
    float max_backdate;
    float bridge_revs;
    float face_min_cos;
    float soft_cos;
    float dark_after;
    float vel_decay_tau;
    float max_dark_speed;
    float max_dark_accel;
    float dark_accel_noise;
    float max_step_pos;
    float max_step_att;
    int   step_run_max;
    int   settled_updates;
    float max_lost_sigma;
    float max_speed;
} lr_ekf_params_t;

typedef struct {
    lr_vec3_t       p, v, bg, ba;
    lr_quat_t       q;
    float           P[LR_EKF_N][LR_EKF_N];
    double          t;
    bool            initialized;
    bool            have_imu;
    double          imu_t;
    lr_vec3_t       gyro, accel;
    double          last_optical;
    uint32_t        accepted;
    uint32_t        rejected_streak;
    uint32_t        gap_resets;
    float           cov_dt;          /* propagation time not yet applied to P */      /* times a > LR_EKF_MAX_GAP_S time jump dropped the track */
    double          first_rejected_t;
    int             step_run;
    int             relax_left;
    float           last_rms_ema;
    bool            still;
    lr_ekf_params_t prm;
} lr_ekf_t;

lr_ekf_params_t lr_ekf_default_params(void);
void lr_ekf_init(lr_ekf_t *e, lr_pose_t world_from_body, double t_sec, const lr_ekf_params_t *prm, lr_vec3_t gyro_bias, lr_vec3_t accel_bias);
void lr_ekf_clear(lr_ekf_t *e);
void lr_ekf_feed_imu(lr_ekf_t *e, double t_sec, lr_vec3_t gyro_body, lr_vec3_t accel_body);
lr_ekf_result_t lr_ekf_update_angle(lr_ekf_t *e, double t_sec, lr_vec3_t sensor_pos, lr_vec3_t sensor_normal, lr_pose_t world_from_base, const lr_base_cal_t *cal, uint8_t axis, float measured_angle, float sigma_scale, float *out_nis);
float     lr_ekf_position_sigma(const lr_ekf_t *e);
lr_pose_t lr_ekf_pose(const lr_ekf_t *e);
lr_pose_t lr_ekf_extrapolate(const lr_ekf_t *e, double t_sec);
bool      lr_ekf_is_lost(const lr_ekf_t *e, double now_sec);

#ifdef __cplusplus
}
#endif

#endif /* LIGHTROOM_EKF_H */
