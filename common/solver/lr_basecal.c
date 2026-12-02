#include "lr_basecal.h"
#include <string.h>
#include <math.h>

void lr_basecal_init(lr_basecal_t *bc) {
    memset(bc, 0, sizeof(*bc));
}

void lr_basecal_reset_window(lr_basecal_t *bc) {
    bool est = bc->world_established;
    memset(bc, 0, sizeof(*bc));
    bc->world_established = est;
}

void lr_basecal_add_imu(lr_basecal_t *bc, lr_vec3_t gyro_body, lr_vec3_t accel_body) {
    /* If tracker moves significantly (> 0.25 rad/s), reset static calibration accumulator */
    if (lr_v3_norm(gyro_body) > 0.25f) {
        lr_basecal_reset_window(bc);
        return;
    }
    bc->gyro_sum = lr_v3_add(bc->gyro_sum, gyro_body);
    bc->accel_sum = lr_v3_add(bc->accel_sum, accel_body);
    bc->imu_count++;
}

void lr_basecal_add_angle(lr_basecal_t *bc, const lr_angle_obs_t *obs) {
    if (obs->channel >= LR_MAX_BASES || obs->sensor >= LR_MAX_SENSORS) return;
    lr_basecal_channel_t *c = &bc->ch[obs->channel];
    lr_pair_accum_t *p = &c->pairs[obs->axis & 1u][obs->sensor];

    /* Guard against wrap discontinuity or reflection spike */
    if (p->count > 0 && fabsf(lr_wrap_pi(obs->angle - p->last_angle)) > 0.05f) {
        p->sum = obs->angle;
        p->count = 1;
        p->last_angle = obs->angle;
    } else if (p->count < 200u) {
        p->sum += obs->angle;
        p->count++;
        p->last_angle = obs->angle;
    }
    c->total_samples++;
    c->last_t = obs->t_sec;
}

static int extract_channel_obs(const lr_basecal_channel_t *c, uint8_t ch, uint16_t min_cnt, lr_angle_obs_t out[LR_MAX_SOLVE_OBS]) {
    int n = 0;
    for (int a = 0; a < 2; a++) {
        for (int s = 0; s < (int)LR_MAX_SENSORS && n < (int)LR_MAX_SOLVE_OBS; s++) {
            const lr_pair_accum_t *p = &c->pairs[a][s];
            if (p->count >= min_cnt) {
                out[n].t_sec   = c->last_t;
                out[n].channel = ch;
                out[n].axis    = (uint8_t)a;
                out[n].sensor  = (uint8_t)s;
                out[n].revs    = 0;
                out[n].angle   = p->sum / (float)p->count;
                n++;
            }
        }
    }
    return n;
}

bool lr_basecal_up_body(const lr_basecal_t *bc, lr_vec3_t *up) {
    if (bc->imu_count < 10u) return false;
    lr_vec3_t mean_acc = lr_v3_scale(bc->accel_sum, 1.0f / (float)bc->imu_count);
    float an = lr_v3_norm(mean_acc);
    if (an < 6.0f || an > 14.0f) return false;
    *up = lr_v3_scale(mean_acc, 1.0f / an);
    return true;
}

int lr_basecal_solve_channels(
    lr_basecal_t            *bc,
    const lr_device_model_t *dev,
    const lr_base_station_t  stations[LR_MAX_BASES],
    uint32_t                 want_mask,
    lr_basecal_fit_t         out[LR_MAX_BASES]
) {
    lr_vec3_t up_body;
    const lr_vec3_t *up_body_ptr = lr_basecal_up_body(bc, &up_body) ? &up_body : NULL;
    lr_angle_obs_t obs_buf[LR_MAX_SOLVE_OBS];
    int n_ok = 0;
    for (int ch = 0; ch < (int)LR_MAX_BASES; ch++) {
        memset(&out[ch], 0, sizeof(out[ch]));
        if (!((want_mask >> ch) & 1u) || !stations[ch].has_cal) continue;
        if (bc->ch[ch].total_samples < 30u) continue;
        int n = extract_channel_obs(&bc->ch[ch], (uint8_t)ch, 3u, obs_buf);
        if (n < 10) continue;

        lr_vec3_t up_base = lr_v3((float)stations[ch].accel_dir[0], (float)stations[ch].accel_dir[1], (float)stations[ch].accel_dir[2]);
        const lr_vec3_t *up_base_ptr = (lr_v3_norm(up_base) > 5.0f) ? &up_base : NULL;
        if (up_base_ptr) up_base = lr_v3_normalize(up_base);

        lr_pose_t bfb;
        lr_pose_fit_t fit = lr_solve_body_in_base(obs_buf, n, dev, &stations[ch].cal, up_body_ptr, up_base_ptr, &bfb);
        if (fit.ok && fit.used >= 10) {
            out[ch].ok = true;
            out[ch].base_from_body = bfb;
            out[ch].rms = fit.rms;
            out[ch].used = fit.used;
            n_ok++;
        }
    }
    return n_ok;
}
