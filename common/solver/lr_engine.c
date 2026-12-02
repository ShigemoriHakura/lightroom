#include "lr_engine.h"
#include <string.h>
#include <math.h>

#define LR_BASECAL_RETRY_S  0.5   /* universe maintenance attempts while something is to do */
#define LR_COARSE_RETRY_S   2.0   /* coarse world-pose search after a failed one */

/*
 * Universe maintenance, after SteamVR driver_lighthouse (NekoVR docs/steamvr-re/
 * universe_runtime.md, bootstrap_universe.md):
 *  - The world ("universe") is created from the first base solved while the tracker is still:
 *    gravity-aligned from the base accelerometer (OOTX), tracker at the origin.
 *  - Relationships: in each tracking session every further visible base yields one
 *    relationship (its pose relative to the reference / primary base, from a still window).
 *    Not-yet-placed bases learn their global pose from it. When both are placed, the base
 *    FARTHER from the world origin is overwritten (no averaging, "last observation wins"),
 *    variance = near.var + relationship.var. This is also how a moved base gets re-placed.
 *  - If the overwritten base is the primary being tracked from and it moved < 10 cm, only the
 *    persisted pose changes (pending), committed at the next pose bootstrap, to avoid a pop.
 *  - A channel that now decodes another OOTX serial drops the stored pose (misattribution);
 *    an OOTX reset-count change (power cycle / bump) is noted and re-arms that base.
 *  - Tracking sanity checks (no optical data for 2 s, tracker out of a base's range, NaN)
 *    reset tracking; every new tracking session re-arms the relationships.
 *  - Changes set db_dirty; the firmware persists the stations (rate-limited for the flash).
 * Extensions (the spec allows explicit checks, section 3.5):
 *  - relationships are also re-armed every LR_REL_REARM_S while tracking, because a single
 *    tracker on a desk may never reset;
 *  - per-base consistency: a placed base whose angles the EKF rejects (> 50 % for 2 s) while
 *    tracking is marked suspect and re-armed at once; it stops feeding the EKF until it has
 *    been re-placed. In a merge a suspect base is the one
 *    overwritten; only between two consistent bases the "farther from the origin" rule decides
 *    (with similar distances that rule would otherwise move the base that stayed put).
 */
#define LR_REL_REARM_S       60.0
#define LR_NEW_BASE_RMS      0.006f  /* first placement of a base: fit rms gate */
#define LR_REL_RMS           0.0015f /* relationship between placed bases: both fits */
#define LR_POP_METRIC_M      0.1f    /* SteamVR "pop" threshold (Diff metric) */
#define LR_MOVE_PERSIST_M    0.003f  /* smaller re-placements are not written to flash */
#define LR_OPTICAL_TIMEOUT_S 2.0
#define LR_SANITY_PERIOD_S   0.1
#define LR_CONSIST_WINDOW_S  1.0
#define LR_CONSIST_MIN_N     20u
#define LR_CONSIST_BAD_WIN   2u

static void mark_dirty(lr_engine_t *eng, double t) {
    eng->db_dirty = true;
    eng->db_change_t = t;
}

static void rearm_relationships(lr_engine_t *eng, double t) {
    memset(eng->rel_done, 0, sizeof(eng->rel_done));
    eng->rel_rearm_t = t;
}

static void clear_consistency(lr_engine_t *eng, double t) {
    memset(eng->win_acc, 0, sizeof(eng->win_acc));
    memset(eng->win_rej, 0, sizeof(eng->win_rej));
    memset(eng->bad_windows, 0, sizeof(eng->bad_windows));
    eng->win_t0 = t;
}

/* Tracking session ends: SteamVR's full reset (all slots, listener state). */
static void reset_tracking(lr_engine_t *eng, double t) {
    lr_ekf_clear(&eng->ekf);
    eng->boot_count = 0;
    eng->tracking_resets++;
    rearm_relationships(eng, t);
    clear_consistency(eng, t);
    memset(eng->suspect, 0, sizeof(eng->suspect));  /* the bootstrap solve re-checks every base */
}

static void apply_ootx_to_station(lr_engine_t *eng, lr_base_station_t *st, const lr_ootx_info_t *info, uint8_t slot, uint8_t gen) {
    double t = eng->last_imu_t;
    if (st->has_pose && st->id != 0u && info->id != st->id) {
        /* Misattribution: this channel's stored pose belongs to another base. */
        bool used = eng->ekf.initialized;
        st->has_pose = false;
        st->has_pending = false;
        st->pose_updates = 0;
        eng->misattributions++;
        mark_dirty(eng, t);
        if (used) reset_tracking(eng, t);
        st->has_reset_count = false;
    }
    if (st->has_reset_count && st->reset_count != info->unlock) {
        /* "Base may have been bumped or power cycled": re-place it at the next chance. */
        eng->base_bumps++;
        eng->rel_done[slot] = false;
        mark_dirty(eng, t);
    }
    if (!st->has_reset_count) mark_dirty(eng, t);
    st->reset_count     = info->unlock;
    st->has_reset_count = true;
    st->slot       = slot;
    st->gen        = gen;
    st->id         = info->id;
    st->fw_version = info->fw_version;
    st->model      = info->model;
    st->cal        = info->cal;
    st->cal.axis[0].gen1 = (gen == 1u);
    st->cal.axis[1].gen1 = (gen == 1u);
    memcpy(st->accel_dir, info->accel_dir, 3);
    st->has_cal    = true;
    st->active     = true;
}

static int ekf_plane_hint(void *ctx, uint8_t channel, uint8_t sensor, float rotor_angle) {
    const lr_engine_t *eng = (const lr_engine_t *)ctx;
    if (!eng->ekf.initialized || channel >= LR_MAX_BASES || sensor >= LR_MAX_SENSORS) return -1;
    const lr_base_station_t *st = &eng->stations[channel];
    if (!lr_base_usable(st)) return -1;

    lr_pose_t wfb_body = lr_ekf_pose(&eng->ekf);
    lr_vec3_t pw = lr_pose_apply(wfb_body, eng->dev.points[sensor]);
    lr_vec3_t pb = lr_pose_apply(lr_pose_inverse(st->world_from_base), pw);
    if (pb.z > -0.05f) return -1;

    float a0 = lr_reproject_angle(&st->cal, 0, pb);
    float a1 = lr_reproject_angle(&st->cal, 1, pb);
    float m0 = rotor_angle - 2.0f * LR_PI / 3.0f;
    float m1 = rotor_angle - 4.0f * LR_PI / 3.0f;
    float e0 = fabsf(lr_wrap_pi(m0 - a0));
    float e1 = fabsf(lr_wrap_pi(m1 - a1));
    if (e0 < e1 && e0 < 0.15f) return 0;
    if (e1 < e0 && e1 < 0.15f) return 1;
    return -1;
}

void lr_engine_init(lr_engine_t *eng, const lr_device_model_t *dev) {
    memset(eng, 0, sizeof(*eng));
    if (dev) {
        eng->dev = *dev;
    } else {
        for (int i = 0; i < (int)LR_MAX_SENSORS; i++) eng->dev.port_to_sensor[i] = -1;
        eng->dev.body_from_imu = lr_m3_identity();
        eng->dev.acc_scale = lr_v3(1.0f, 1.0f, 1.0f);
        eng->dev.gyro_scale = lr_v3(1.0f, 1.0f, 1.0f);
        lr_device_set_imu_ranges(&eng->dev, WATCHMAN_GYRO_RANGE_2000DPS, WATCHMAN_ACCEL_RANGE_8G);
    }

    lr_lh1_init(&eng->lh1, eng->dev.port_to_sensor, 70);
    lr_lh2_init(&eng->lh2, eng->dev.port_to_sensor);
    lr_basecal_init(&eng->basecal);

    for (int i = 0; i < (int)LR_MAX_BASES; i++) {
        eng->stations[i].slot = (uint8_t)i;
        eng->stations[i].gen  = (i >= (int)LR_FIRST_LH1_SLOT) ? 1u : 2u;
        eng->stations[i].cal.axis[0].gen1 = (i >= (int)LR_FIRST_LH1_SLOT);
        eng->stations[i].cal.axis[1].gen1 = (i >= (int)LR_FIRST_LH1_SLOT);
    }
    eng->output_mode = LR_OUTPUT_DUAL;
}

void lr_engine_set_output_mode(lr_engine_t *eng, lr_output_mode_t mode) { eng->output_mode = mode; }

void lr_engine_clear_base_poses(lr_engine_t *eng) {
    for (int i = 0; i < (int)LR_MAX_BASES; i++) {
        eng->stations[i].has_pose = false;
        eng->stations[i].has_pending = false;
        eng->stations[i].calib_rms = 0.0f;
        eng->stations[i].pose_var = 0.0f;
        eng->stations[i].pose_updates = 0u;
    }
    memset(eng->suspect, 0, sizeof(eng->suspect));
    clear_consistency(eng, eng->last_imu_t);
    lr_basecal_init(&eng->basecal);
    lr_ekf_clear(&eng->ekf);
    eng->boot_count = 0;
    rearm_relationships(eng, eng->last_imu_t);
    mark_dirty(eng, eng->last_imu_t);
}

void lr_engine_reset_ekf(lr_engine_t *eng) {
    lr_ekf_clear(&eng->ekf);
    eng->boot_count = 0;
}

void lr_engine_set_base(lr_engine_t *eng, uint8_t slot, const lr_base_station_t *st) {
    if (slot >= LR_MAX_BASES || !st) return;
    eng->stations[slot] = *st;
    eng->stations[slot].slot = slot;
}

void lr_engine_stations_loaded(lr_engine_t *eng) {
    for (int i = 0; i < (int)LR_MAX_BASES; i++) {
        lr_base_station_t *st = &eng->stations[i];
        st->slot = (uint8_t)i;
        st->active = false;
        st->sync_count = 0u;
        st->angle_count = 0u;
        if (st->has_pending) { st->world_from_base = st->pending_pose; st->has_pending = false; }
    }
    eng->db_dirty = false;
}

void lr_engine_export_stations(const lr_engine_t *eng, lr_base_station_t out[LR_MAX_BASES]) {
    for (int i = 0; i < (int)LR_MAX_BASES; i++) {
        out[i] = eng->stations[i];
        if (out[i].has_pending) { out[i].world_from_base = out[i].pending_pose; out[i].has_pending = false; }
        out[i].active = false;
    }
}

/* SteamVR tracker sanity checks (universe_runtime.md 3.2) on the running state. */
static void check_tracking_sanity(lr_engine_t *eng, double t) {
    if (!eng->ekf.initialized || (t - eng->last_sanity_t) < LR_SANITY_PERIOD_S) return;
    eng->last_sanity_t = t;
    const lr_ekf_t *e = &eng->ekf;
    bool bad = !(isfinite(e->p.x) && isfinite(e->p.y) && isfinite(e->p.z) && isfinite(e->q.w) &&
                 isfinite(e->v.x) && isfinite(e->v.y) && isfinite(e->v.z));
    if (!bad && (t - e->last_optical) > LR_OPTICAL_TIMEOUT_S) bad = true;      /* no optical samples */
    for (int i = 0; i < (int)LR_MAX_BASES && !bad; i++) {
        const lr_base_station_t *st = &eng->stations[i];
        if (!lr_base_usable(st) || (t - eng->last_angle_t[i]) > 1.0) continue;
        lr_vec3_t pb = lr_pose_apply(lr_pose_inverse(st->world_from_base), e->p);
        if (pb.z > -0.1f || lr_v3_norm2(pb) > 49.0f) bad = true;              /* position out of bounds */
    }
    if (bad) reset_tracking(eng, t);
}

/* Diff 18005ef10: metric = |delta base position| + |delta t of base_from_world| (m). */
static float pose_move_metric(lr_pose_t a, lr_pose_t b) {
    lr_vec3_t ta = lr_pose_inverse(a).pos, tb = lr_pose_inverse(b).pos;
    return lr_v3_norm(lr_v3_sub(a.pos, b.pos)) + lr_v3_norm(lr_v3_sub(ta, tb));
}

/* World rotation for the first base: gravity "up" (base accelerometer, else the tracker IMU)
 * becomes world +Y. */
static lr_quat_t gravity_aligned_world_from_base(const lr_base_station_t *st, const lr_pose_t *base_from_body, const lr_vec3_t *up_body) {
    lr_vec3_t up_base = lr_v3((float)st->accel_dir[0], (float)st->accel_dir[1], (float)st->accel_dir[2]);
    if (lr_v3_norm(up_base) > 5.0f) {
        up_base = lr_v3_normalize(up_base);
    } else if (up_body && lr_v3_norm(*up_body) > 0.1f) {
        up_base = lr_v3_normalize(lr_q_rotate(base_from_body->rot, *up_body));
    } else {
        return lr_q_identity();
    }
    return lr_q_between(up_base, lr_v3(0.0f, 1.0f, 0.0f));
}

/* Per-base agreement with the running track, evaluated once per window. */
static void note_consistency(lr_engine_t *eng, uint8_t ch, lr_ekf_result_t r, double t) {
    if (r == LR_EKF_ACCEPTED) { if (eng->win_acc[ch] < 0xFFFFu) eng->win_acc[ch]++; }
    else if (r == LR_EKF_REJECTED) { if (eng->win_rej[ch] < 0xFFFFu) eng->win_rej[ch]++; }
    if ((t - eng->win_t0) < LR_CONSIST_WINDOW_S) return;
    eng->win_t0 = t;
    for (int i = 0; i < (int)LR_MAX_BASES; i++) {
        uint32_t n = (uint32_t)eng->win_acc[i] + eng->win_rej[i];
        if (n >= LR_CONSIST_MIN_N) {
            if (eng->win_rej[i] * 2u > n) {
                if (eng->bad_windows[i] < 255u) eng->bad_windows[i]++;
            } else {
                eng->bad_windows[i] = 0u;   /* suspicion itself only ends with a re-placement */
            }
            if (eng->bad_windows[i] >= LR_CONSIST_BAD_WIN && !eng->suspect[i]) {
                eng->suspect[i] = true;
                eng->rel_done[i] = false;
                eng->inconsistent_events++;
            }
        }
        eng->win_acc[i] = eng->win_rej[i] = 0u;
    }
}

/* Bases the universe maintenance still has to do something for. */
static uint32_t universe_work(const lr_engine_t *eng, double t, uint32_t *want_out) {
    uint32_t work = 0u, want = 0u;
    for (int ch = 0; ch < (int)LR_MAX_BASES; ch++) {
        const lr_base_station_t *st = &eng->stations[ch];
        if (!st->has_cal || (t - eng->last_angle_t[ch]) > 1.0) continue;
        want |= 1u << ch;
        if (!st->has_pose || !eng->rel_done[ch]) work |= 1u << ch;
    }
    if (want_out) *want_out = want;
    return work;
}

static void universe_step(lr_engine_t *eng, double t) {
    uint32_t want = 0u;
    if (universe_work(eng, t, &want) == 0u) return;

    lr_basecal_fit_t fit[LR_MAX_BASES];
    int nfit = lr_basecal_solve_channels(&eng->basecal, &eng->dev, eng->stations, want, fit);
    if (nfit == 0) return;
    lr_vec3_t up_body;
    const lr_vec3_t *up_ptr = lr_basecal_up_body(&eng->basecal, &up_body) ? &up_body : NULL;
    bool changed = false;

    bool any_posed = false;
    for (int ch = 0; ch < (int)LR_MAX_BASES; ch++) any_posed = any_posed || eng->stations[ch].has_pose;

    /* No universe yet: create it from the best-fitting visible base. */
    if (!any_posed) {
        int anchor = -1;
        for (int ch = 0; ch < (int)LR_MAX_BASES; ch++) {
            if (fit[ch].ok && fit[ch].rms < LR_NEW_BASE_RMS && (anchor < 0 || fit[ch].rms < fit[anchor].rms)) anchor = ch;
        }
        if (anchor < 0) return;
        lr_base_station_t *st = &eng->stations[anchor];
        lr_quat_t rot = gravity_aligned_world_from_base(st, &fit[anchor].base_from_body, up_ptr);
        st->world_from_base.rot = rot;
        st->world_from_base.pos = lr_v3_neg(lr_q_rotate(rot, fit[anchor].base_from_body.pos)); /* tracker at origin */
        st->calib_rms = fit[anchor].rms;
        st->pose_var = fit[anchor].rms * fit[anchor].rms;
        st->has_pose = true;
        st->has_pending = false;
        eng->rel_done[anchor] = true;
        eng->total_base_solves++;
        changed = true;
    }

    /* Reference = the placed base with the best fit in this window (SteamVR: the primary). */
    int ref = -1;
    for (int pass = 0; pass < 2 && ref < 0; pass++) {
        for (int ch = 0; ch < (int)LR_MAX_BASES; ch++) {
            if (!fit[ch].ok || !eng->stations[ch].has_pose || (pass == 0 && eng->suspect[ch])) continue;
            if (ref < 0 || fit[ch].rms < fit[ref].rms) ref = ch;
        }
    }
    if (ref >= 0) {
        lr_base_station_t *rs = &eng->stations[ref];
        lr_pose_t ref_world = rs->has_pending ? rs->pending_pose : rs->world_from_base;
        lr_pose_t world_from_body = lr_pose_mul(ref_world, fit[ref].base_from_body);
        for (int ch = 0; ch < (int)LR_MAX_BASES; ch++) {
            if (ch == ref || !fit[ch].ok || eng->rel_done[ch]) continue;
            lr_base_station_t *xs = &eng->stations[ch];
            float var = fit[ch].rms * fit[ch].rms + fit[ref].rms * fit[ref].rms;
            if (!xs->has_pose) {
                /* "learning to get to global" through the reference */
                if (fit[ch].rms >= LR_NEW_BASE_RMS) continue;
                xs->world_from_base = lr_pose_mul(world_from_body, lr_pose_inverse(fit[ch].base_from_body));
                xs->pose_var = rs->pose_var + var;
                xs->calib_rms = fit[ch].rms;
                xs->has_pose = true;
                xs->has_pending = false;
                eng->total_base_solves++;
                changed = true;
            } else {
                if (fit[ch].rms >= LR_REL_RMS || fit[ref].rms >= LR_REL_RMS) continue;
                /* both global: the base farther from the world origin is overwritten */
                lr_pose_t x_world = xs->has_pending ? xs->pending_pose : xs->world_from_base;
                lr_pose_t m = lr_pose_mul(fit[ch].base_from_body, lr_pose_inverse(fit[ref].base_from_body)); /* x_from_ref */
                bool x_far = lr_v3_norm2(x_world.pos) >= lr_v3_norm2(ref_world.pos);
                if (eng->suspect[ch] != eng->suspect[ref]) x_far = eng->suspect[ch];  /* re-place the inconsistent one */
                lr_base_station_t *far = x_far ? xs : rs;
                const lr_base_station_t *near = x_far ? rs : xs;
                lr_pose_t old = x_far ? x_world : ref_world;
                lr_pose_t neu = x_far ? lr_pose_mul(ref_world, lr_pose_inverse(m)) : lr_pose_mul(x_world, m);
                float metric = pose_move_metric(old, neu);
                far->pose_var = near->pose_var + var;
                far->calib_rms = fit[x_far ? ch : ref].rms;
                /* the reference is what we are tracking from: small moves wait (no pop) */
                bool tracked = !x_far && eng->ekf.initialized;
                if (!tracked || metric > LR_POP_METRIC_M) {
                    far->world_from_base = neu;
                    far->has_pending = false;
                } else {
                    far->pending_pose = neu;
                    far->has_pending = true;
                }
                {
                    int fi = x_far ? ch : ref;
                    eng->suspect[fi] = false;
                    eng->bad_windows[fi] = 0u;
                }
                if (metric > LR_MOVE_PERSIST_M) {
                    far->pose_updates++;
                    eng->total_base_moves++;
                    changed = true;
                }
                if (!x_far) { ref_world = neu; world_from_body = lr_pose_mul(ref_world, fit[ref].base_from_body); }
            }
            eng->rel_done[ch] = true;
            eng->total_relationships++;
        }
        eng->rel_done[ref] = true;
    }
    if (changed) {
        mark_dirty(eng, t);
        lr_basecal_reset_window(&eng->basecal);
    }
}

void lr_engine_feed_imu_raw(lr_engine_t *eng, double t_sec, const int16_t acc[3], const int16_t gyro[3]) {
    lr_vec3_t a_raw = lr_v3((float)acc[0] * eng->dev.acc_lsb,
                            (float)acc[1] * eng->dev.acc_lsb,
                            (float)acc[2] * eng->dev.acc_lsb);
    lr_vec3_t g_raw = lr_v3((float)gyro[0] * eng->dev.gyro_lsb,
                            (float)gyro[1] * eng->dev.gyro_lsb,
                            (float)gyro[2] * eng->dev.gyro_lsb);

    lr_vec3_t a_cal = lr_v3((a_raw.x - eng->dev.acc_bias.x) * eng->dev.acc_scale.x,
                            (a_raw.y - eng->dev.acc_bias.y) * eng->dev.acc_scale.y,
                            (a_raw.z - eng->dev.acc_bias.z) * eng->dev.acc_scale.z);
    lr_vec3_t g_cal = lr_v3((g_raw.x - eng->dev.gyro_bias.x) * eng->dev.gyro_scale.x,
                            (g_raw.y - eng->dev.gyro_bias.y) * eng->dev.gyro_scale.y,
                            (g_raw.z - eng->dev.gyro_bias.z) * eng->dev.gyro_scale.z);

    lr_vec3_t a_body = lr_m3_mul_v3(eng->dev.body_from_imu, a_cal);
    lr_vec3_t g_body = lr_m3_mul_v3(eng->dev.body_from_imu, g_cal);

    eng->last_accel_body = a_body;
    eng->last_gyro_body  = g_body;
    eng->last_imu_t      = t_sec;
    eng->have_imu        = true;
    eng->total_imu++;

    lr_basecal_add_imu(&eng->basecal, g_body, a_body);
    /* the still window also ends when the tracked body translates (no rotation needed) */
    if (eng->ekf.initialized && lr_v3_norm(eng->ekf.v) > 0.05f) lr_basecal_reset_window(&eng->basecal);
    lr_ekf_feed_imu(&eng->ekf, t_sec, g_body, a_body);
    check_tracking_sanity(eng, t_sec);
}

static void maybe_bootstrap_ekf(lr_engine_t *eng, double now_sec) {
    if (eng->ekf.initialized) {
        if (!lr_ekf_is_lost(&eng->ekf, now_sec)) return;
        reset_tracking(eng, now_sec);
    }
    if (eng->boot_count < 12u) return;
    /* a new tracking session starts from the persisted poses (SteamVR commits them here) */
    for (int i = 0; i < (int)LR_MAX_BASES; i++) {
        lr_base_station_t *st = &eng->stations[i];
        if (st->has_pending) { st->world_from_base = st->pending_pose; st->has_pending = false; }
    }
    if (now_sec - eng->last_solve_try_t < 0.08) return;
    eng->last_solve_try_t = now_sec;

    const lr_vec3_t *up_ptr = NULL;
    lr_vec3_t up_body;
    if (eng->have_imu && lr_v3_norm(eng->last_gyro_body) < 0.25f) {
        float an = lr_v3_norm(eng->last_accel_body);
        if (an > 6.0f && an < 14.0f) {
            up_body = lr_v3_scale(eng->last_accel_body, 1.0f / an);
            up_ptr = &up_body;
        }
    }

    bool coarse = (now_sec - eng->last_coarse_try_t) >= LR_COARSE_RETRY_S;
    lr_pose_t solved_pose;
    lr_pose_fit_t fit = lr_solve_world_pose(
        eng->boot_obs, (int)eng->boot_count,
        &eng->dev, eng->stations, up_ptr, coarse, &solved_pose
    );
    if (coarse && !fit.ok) eng->last_coarse_try_t = now_sec;
    if (fit.ok) {
        lr_ekf_params_t prm = lr_ekf_default_params();
        lr_ekf_init(&eng->ekf, solved_pose, now_sec, &prm, lr_v3(0, 0, 0), lr_v3(0, 0, 0));
        if (eng->have_imu) {
            lr_ekf_feed_imu(&eng->ekf, now_sec, eng->last_gyro_body, eng->last_accel_body);
        }
        eng->boot_count = 0;
        rearm_relationships(eng, now_sec);
    }
}

void lr_engine_feed_angle(lr_engine_t *eng, const lr_angle_obs_t *obs) {
    if (!obs || obs->channel >= LR_MAX_BASES || obs->sensor >= LR_MAX_SENSORS) return;
    if (eng->angle_hook) eng->angle_hook(eng->angle_hook_ctx, obs);
    lr_base_station_t *st = &eng->stations[obs->channel];
    st->active = true;
    st->angle_count++;

    eng->last_angle_t[obs->channel] = obs->t_sec;

    if (eng->ekf.initialized && (obs->t_sec - eng->rel_rearm_t) > LR_REL_REARM_S) rearm_relationships(eng, obs->t_sec);
    if (universe_work(eng, obs->t_sec, NULL) != 0u) {
        lr_basecal_add_angle(&eng->basecal, obs);
        if (obs->t_sec - eng->last_basecal_try_t >= LR_BASECAL_RETRY_S) {
            eng->last_basecal_try_t = obs->t_sec;
            universe_step(eng, obs->t_sec);
        }
    }

    if (lr_base_usable(st)) {
        /* a suspect base no longer steers the track; if it was the only one, tracking is lost
           and the next session starts over from all bases */
        if (eng->ekf.initialized && !eng->suspect[obs->channel]) {
            float sigma_scale = 1.0f + (float)obs->revs / eng->ekf.prm.bridge_revs;
            lr_ekf_result_t r = lr_ekf_update_angle(
                &eng->ekf, obs->t_sec,
                eng->dev.points[obs->sensor], eng->dev.normals[obs->sensor],
                st->world_from_base, &st->cal, obs->axis, obs->angle, sigma_scale, NULL
            );
            note_consistency(eng, obs->channel, r, obs->t_sec);
        }

        if (!eng->ekf.initialized || lr_ekf_is_lost(&eng->ekf, obs->t_sec)) {
            if (eng->boot_count > 0 && (obs->t_sec - eng->boot_window_t) > 0.12) {
                eng->boot_count = 0;
            }
            if (eng->boot_count == 0) eng->boot_window_t = obs->t_sec;
            if (eng->boot_count < LR_BOOT_OBS_CAP) {
                eng->boot_obs[eng->boot_count++] = *obs;
            }
            maybe_bootstrap_ekf(eng, obs->t_sec);
        }
    }
}

bool lr_engine_feed_lh1_pulse(lr_engine_t *eng, uint8_t port, int64_t start_t48, uint16_t length_ticks) {
    lr_angle_obs_t obs;
    int ootx_base = -1;
    bool got_obs = lr_lh1_feed_pulse(&eng->lh1, port, start_t48, length_ticks, &obs, &ootx_base);

    if (ootx_base >= 0 && ootx_base < (int)LR_MAX_LH1_BASES) {
        uint8_t slot = (uint8_t)(LR_FIRST_LH1_SLOT + ootx_base);
        apply_ootx_to_station(eng, &eng->stations[slot], &eng->lh1.base[ootx_base].ootx.info, slot, 1u);
    }
    for (int b = 0; b < (int)LR_MAX_LH1_BASES; b++) {
        uint8_t slot = (uint8_t)(LR_FIRST_LH1_SLOT + b);
        eng->stations[slot].sync_count = eng->lh1.base[b].sync_count;
    }

    if (got_obs) {
        eng->total_lh1_angles++;
        lr_engine_feed_angle(eng, &obs);
        return true;
    }
    return false;
}

bool lr_engine_feed_lh2_sync(lr_engine_t *eng, int64_t t96, uint8_t channel, uint8_t ootx_bit) {
    if (channel >= LR_MAX_LH2_CHANNELS) return false;
    bool ootx_done = false;
    bool ok = lr_lh2_feed_sync(&eng->lh2, t96, channel, ootx_bit, &ootx_done);
    eng->stations[channel].sync_count = eng->lh2.ch[channel].sync_count;
    if (ok) eng->stations[channel].active = true;
    if (ootx_done) {
        apply_ootx_to_station(eng, &eng->stations[channel], &eng->lh2.ch[channel].ootx.info, channel, 2u);
    }
    return ok;
}

bool lr_engine_feed_lh2_sweep(lr_engine_t *eng, int64_t t96, uint8_t channel, uint8_t port) {
    lr_angle_obs_t obs;
    if (!lr_lh2_feed_sweep(&eng->lh2, t96, channel, port, ekf_plane_hint, eng, &obs)) {
        return false;
    }
    eng->total_lh2_angles++;
    lr_engine_feed_angle(eng, &obs);
    return true;
}

bool lr_engine_feed_lh2_demod(lr_engine_t *eng, uint8_t port, uint8_t half_clock, int64_t t48, uint32_t lfsr_bits,
                              uint32_t valid_mask, int64_t sweep_t96) {
    uint8_t ch = 0, ootx_bit = 0, bit_off = 0;
    uint32_t st17 = 0;
    if (!lr_lh2_match_lfsr_bits(&eng->lh2, lfsr_bits, valid_mask, &ch, &ootx_bit, &st17, &bit_off)) {
        return false;
    }
    int32_t bit_pos = lr_lh2_lfsr_bit_pos(&eng->lh2, ch, ootx_bit, st17);
    if (bit_pos < 0) return false;

    /* 1 LFSR bit = 8 ticks @ 48 MHz = 16 ticks @ 96 MHz. The record time is the window's first
     * bit; the bit at bit_off has LFSR index bit_pos, so the rotation started at
     * t_sync = t_win + bit_off * 16 - bit_pos * 16 (96 MHz ticks). */
    int64_t t_win96  = (t48 << 1) | (int64_t)(half_clock & 1u);
    int64_t t_sync96 = t_win96 - ((int64_t)(bit_pos - (int32_t)bit_off) * 16);
    lr_engine_feed_lh2_sync(eng, t_sync96, ch, ootx_bit);

    /* The window sits anywhere in the 7-45 us light envelope (~50-100 bits after its rising
     * edge), so its own time is no sweep time: that is the envelope centre, measured from
     * the pulse FIFO (static jitter ~1 mrad -> ~25 urad). Without it only the sync is used. */
    if (sweep_t96 < 0) return false;
    return lr_engine_feed_lh2_sweep(eng, sweep_t96, ch, port);
}

uint8_t lr_engine_calibrated_base_count(const lr_engine_t *eng) {
    uint8_t cnt = 0;
    for (int i = 0; i < (int)LR_MAX_BASES; i++) {
        if (lr_base_usable(&eng->stations[i])) cnt++;
    }
    return cnt;
}

void lr_engine_build_pose_report(lr_engine_t *eng, uint8_t battery_pct, uint8_t buttons, lr_pose_hid_report_t *out) {
    memset(out, 0, sizeof(*out));
    out->report_id   = LR_HID_IN_POSE_6DOF;
    out->seq         = eng->pose_seq++;
    out->output_mode = (uint8_t)eng->output_mode;

    uint8_t flags = 0;
    if (eng->have_imu) flags |= LR_FLAG_IMU_VALID;
    if (eng->ekf.initialized) flags |= LR_FLAG_TRACKING_VALID;
    if (eng->ekf.still) flags |= LR_FLAG_STILL;
    if (eng->total_lh1_angles > 0u) flags |= LR_FLAG_LH1_ACTIVE;
    if (eng->total_lh2_angles > 0u) flags |= LR_FLAG_LH2_ACTIVE;
    if (eng->output_mode != LR_OUTPUT_6DOF_ONLY) flags |= LR_FLAG_DUAL_RAW_ENABLED;

    uint8_t cal_bases = 0, vis_bases = 0;
    for (int i = 0; i < (int)LR_MAX_BASES; i++) {
        if (lr_base_usable(&eng->stations[i])) {
            cal_bases++;
            if (eng->stations[i].active) vis_bases++;
        }
    }
    if (cal_bases > 0u) flags |= LR_FLAG_BASE_CALIBRATED;
    if (eng->ekf.initialized && (eng->last_imu_t - eng->ekf.last_optical) > (double)eng->ekf.prm.dark_after) {
        flags |= LR_FLAG_OPTICAL_DARK;
    }

    out->flags         = flags;
    out->timestamp_us  = (uint32_t)(eng->ekf.t * 1e6);
    out->pos[0]        = eng->ekf.p.x;
    out->pos[1]        = eng->ekf.p.y;
    out->pos[2]        = eng->ekf.p.z;
    out->quat[0]       = eng->ekf.q.w;
    out->quat[1]       = eng->ekf.q.x;
    out->quat[2]       = eng->ekf.q.y;
    out->quat[3]       = eng->ekf.q.z;
    out->vel[0]        = eng->ekf.v.x;
    out->vel[1]        = eng->ekf.v.y;
    out->vel[2]        = eng->ekf.v.z;

    lr_vec3_t w = lr_v3_sub(eng->last_gyro_body, eng->ekf.bg);
    for (int k = 0; k < 3; k++) {
        float v = ((k == 0) ? w.x : ((k == 1) ? w.y : w.z)) * 1000.0f;
        if (v > 32767.0f) v = 32767.0f;
        if (v < -32768.0f) v = -32768.0f;
        out->ang_vel_mrad[k] = (int16_t)v;
    }

    float rms_u = eng->ekf.last_rms_ema * 1e6f;
    if (rms_u > 65535.0f) rms_u = 65535.0f;
    out->rms_urad      = (uint16_t)rms_u;
    out->visible_bases = vis_bases;
    out->total_bases   = cal_bases;
    out->battery_pct   = battery_pct;
    out->buttons       = buttons;
    out->optical_count = eng->ekf.accepted;
}

void lr_engine_build_base_report(const lr_engine_t *eng, uint8_t slot, lr_base_hid_report_t *out) {
    memset(out, 0, sizeof(*out));
    out->report_id = LR_HID_IN_BASE_POSE;
    out->slot = slot;
    if (slot >= LR_MAX_BASES) return;

    const lr_base_station_t *st = &eng->stations[slot];
    out->gen       = st->gen;
    out->state     = (uint8_t)((st->has_cal ? 1u : 0u) | (st->has_pose ? 2u : 0u) | (st->active ? 4u : 0u));
    out->serial_id = st->id;
    out->pos[0]    = st->world_from_base.pos.x;
    out->pos[1]    = st->world_from_base.pos.y;
    out->pos[2]    = st->world_from_base.pos.z;
    out->quat[0]   = st->world_from_base.rot.w;
    out->quat[1]   = st->world_from_base.rot.x;
    out->quat[2]   = st->world_from_base.rot.y;
    out->quat[3]   = st->world_from_base.rot.z;
    memcpy(out->accel_dir, st->accel_dir, 3);
    if (slot < LR_MAX_LH2_CHANNELS) {
        out->ootx_pct = lr_ootx_progress_pct(&eng->lh2.ch[slot].ootx);
    } else {
        out->ootx_pct = lr_ootx_progress_pct(&eng->lh1.base[slot - LR_FIRST_LH1_SLOT].ootx);
    }
    float rms_u = st->calib_rms * 1e6f;
    if (rms_u > 65535.0f) rms_u = 65535.0f;
    out->calib_rms_urad = (uint16_t)rms_u;
    out->fw_version     = st->fw_version;
    out->sync_count     = st->sync_count;
    out->angle_count    = st->angle_count;
    out->pose_updates   = st->pose_updates;
    out->reset_count    = st->has_reset_count ? st->reset_count : 0xFFu;
    out->db_flags       = (uint8_t)((st->has_pending ? 1u : 0u) | (eng->suspect[slot] ? 2u : 0u) |
                                    (eng->rel_done[slot] ? 4u : 0u));
    float sig_u = sqrtf(st->pose_var > 0.0f ? st->pose_var : 0.0f) * 1e6f;
    out->pose_sigma_urad = (uint16_t)(sig_u > 65535.0f ? 65535.0f : sig_u);
}

