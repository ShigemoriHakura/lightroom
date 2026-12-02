#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <assert.h>

#include "lr_engine.h"

/* Real Vive Tracker 3.0 (LHR-2FBFF859) 20-sensor geometry subset/synthetic test model */
static void init_tracker3_model(lr_device_model_t *dev) {
    memset(dev, 0, sizeof(*dev));
    for (int i = 0; i < (int)LR_MAX_SENSORS; i++) dev->port_to_sensor[i] = -1;
    dev->body_from_imu = lr_m3_identity();
    dev->acc_scale = lr_v3(1.0f, 1.0f, 1.0f);
    dev->gyro_scale = lr_v3(1.0f, 1.0f, 1.0f);
    lr_device_set_imu_ranges(dev, WATCHMAN_GYRO_RANGE_2000DPS, WATCHMAN_ACCEL_RANGE_8G);

    /* 20 realistic photodiode positions distributed on a ~8cm hemisphere/puck (like Tracker 3.0) */
    const int N = 20;
    dev->num_sensors = (uint8_t)N;
    for (int i = 0; i < N; i++) {
        float phi = (float)i * 2.3999632f; /* golden angle */
        float z_u = 0.15f + 0.80f * ((float)i / (float)(N - 1));
        float r_xy = sqrtf(1.0f - z_u * z_u);
        lr_vec3_t nrm = lr_v3(r_xy * cosf(phi), z_u, r_xy * sinf(phi));
        dev->normals[i] = lr_v3_normalize(nrm);
        dev->points[i]  = lr_v3_scale(dev->normals[i], 0.042f); /* 4.2 cm radius */
        dev->port_to_sensor[i] = (int8_t)i;
    }
}

/* Encode OOTX payload into bit stream (17 zeros, 1, 16-bit stuffed words, CRC32) */
static int build_ootx_bits(const uint8_t *payload, uint16_t plen, uint8_t *out_bits, int max_bits) {
    uint8_t raw[64];
    raw[0] = (uint8_t)(plen & 0xFFu);
    raw[1] = (uint8_t)(plen >> 8);
    memcpy(raw + 2, payload, plen);
    uint16_t padded = (uint16_t)((plen + 1u) & ~1u);
    if (padded > plen) raw[2 + plen] = 0;
    uint32_t crc = lr_crc32_ieee(payload, plen);
    raw[2 + padded + 0] = (uint8_t)(crc & 0xFFu);
    raw[2 + padded + 1] = (uint8_t)((crc >> 8) & 0xFFu);
    raw[2 + padded + 2] = (uint8_t)((crc >> 16) & 0xFFu);
    raw[2 + padded + 3] = (uint8_t)((crc >> 24) & 0xFFu);
    int total_bytes = 2 + padded + 4;

    int k = 0;
    for (int i = 0; i < 17 && k < max_bits; i++) out_bits[k++] = 0;
    if (k < max_bits) out_bits[k++] = 1;
    for (int i = 0; i + 1 < total_bytes; i += 2) {
        for (int b = 7; b >= 0 && k < max_bits; b--) out_bits[k++] = (uint8_t)((raw[i] >> b) & 1u);
        for (int b = 7; b >= 0 && k < max_bits; b--) out_bits[k++] = (uint8_t)((raw[i+1] >> b) & 1u);
        if (k < max_bits) out_bits[k++] = 1; /* sync stuffing bit */
    }
    return k;
}

static uint16_t f32_to_f16(float v) {
    uint32_t bits;
    memcpy(&bits, &v, 4);
    uint16_t sign = (uint16_t)((bits >> 16) & 0x8000u);
    int exp = (int)((bits >> 23) & 0xFFu) - 127 + 15;
    uint32_t mant = bits & 0x7FFFFFu;
    if (exp <= 0) return sign;
    if (exp >= 31) return (uint16_t)(sign | 0x7C00u);
    return (uint16_t)(sign | ((uint16_t)exp << 10) | (uint16_t)(mant >> 13));
}

static void make_ootx_payload(uint8_t *p, uint16_t plen, uint32_t id, const lr_base_cal_t *cal, const int8_t acc[3]) {
    memset(p, 0, plen);
    p[0] = 0x20; p[1] = 0x01;
    p[2] = (uint8_t)(id & 0xFFu); p[3] = (uint8_t)((id >> 8) & 0xFFu);
    p[4] = (uint8_t)((id >> 16) & 0xFFu); p[5] = (uint8_t)((id >> 24) & 0xFFu);
    for (int a = 0; a < 2; a++) {
        uint16_t ph = f32_to_f16(cal->axis[a].phase);
        uint16_t ti = f32_to_f16(cal->axis[a].tilt);
        uint16_t cu = f32_to_f16(cal->axis[a].curve);
        uint16_t gp = f32_to_f16(cal->axis[a].gib_phase);
        uint16_t gm = f32_to_f16(cal->axis[a].gib_mag);
        p[6 + 2*a]  = (uint8_t)(ph & 0xFFu); p[7 + 2*a]  = (uint8_t)(ph >> 8);
        p[10 + 2*a] = (uint8_t)(ti & 0xFFu); p[11 + 2*a] = (uint8_t)(ti >> 8);
        p[16 + 2*a] = (uint8_t)(cu & 0xFFu); p[17 + 2*a] = (uint8_t)(cu >> 8);
        p[23 + 2*a] = (uint8_t)(gp & 0xFFu); p[24 + 2*a] = (uint8_t)(gp >> 8);
        p[27 + 2*a] = (uint8_t)(gm & 0xFFu); p[28 + 2*a] = (uint8_t)(gm >> 8);
        if (plen >= 41u) {
            uint16_t op = f32_to_f16(cal->axis[a].ogee_phase);
            uint16_t om = f32_to_f16(cal->axis[a].ogee_mag);
            p[33 + 2*a] = (uint8_t)(op & 0xFFu); p[34 + 2*a] = (uint8_t)(op >> 8);
            p[37 + 2*a] = (uint8_t)(om & 0xFFu); p[38 + 2*a] = (uint8_t)(om >> 8);
        }
    }
    p[20] = (uint8_t)acc[0]; p[21] = (uint8_t)acc[1]; p[22] = (uint8_t)acc[2];
}

static void test_ootx_and_lfsr(void) {
    printf("[1] Testing OOTX (LH1 33B & LH2 43B with packet drops) + LH2 16-ch LFSR...\n");
    lr_base_cal_t cal;
    memset(&cal, 0, sizeof(cal));
    cal.axis[0].phase = 0.015f; cal.axis[0].tilt = -0.008f; cal.axis[0].gib_mag = 0.003f;
    cal.axis[1].phase = -0.012f; cal.axis[1].tilt = 0.006f; cal.axis[1].gib_mag = -0.002f;
    int8_t acc[3] = {0, 120, 40};

    uint8_t payload[43], bits[512];
    make_ootx_payload(payload, 43, 0xAABBCCDDu, &cal, acc);
    int nbits = build_ootx_bits(payload, 43, bits, 512);
    assert(nbits == 443);

    lr_ootx_decoder_t dec;
    lr_ootx_init(&dec, false);
    /* Feed 2.5 frames while dropping every 13th bit to force folded majority-vote decoding! */
    for (int r = 0; r < nbits * 3; r++) {
        if (r % 13 == 0) continue;
        lr_ootx_push_bit(&dec, r, bits[r % nbits]);
    }
    assert(dec.decoded);
    assert(dec.info.id == 0xAABBCCDDu);
    assert(fabsf(dec.info.cal.axis[0].phase - 0.015f) < 0.0005f);
    assert(dec.info.accel_dir[1] == 120);

    /* Test all 16 LH2 channels x 2 halves MSB-first LFSR matcher + bit-pos resolver */
    lr_lh2_sob_t sob_test;
    int8_t dummy_map[LR_MAX_SENSORS];
    for (int i = 0; i < (int)LR_MAX_SENSORS; i++) dummy_map[i] = (int8_t)i;
    lr_lh2_init(&sob_test, dummy_map);
    for (int ch = 0; ch < 16; ch++) {
        for (int half = 0; half < 2; half++) {
            uint32_t poly = lr_lh2_poly17((uint8_t)ch, (uint8_t)half);
            uint32_t st = 1u;
            for (int step = 0; step < 1234; step++) {
                uint32_t v = st & poly;
                v ^= v >> 16; v ^= v >> 8; v ^= v >> 4; v &= 0xFu;
                uint32_t fb = (0x6996u >> v) & 1u;
                st = ((st << 1) & 0x1FFFFu) | fb;
            }
            uint32_t init_st = st;
            uint32_t word = st << 15;
            for (int i = 17; i < 30; i++) {
                uint32_t v = st & poly;
                v ^= v >> 16; v ^= v >> 8; v ^= v >> 4; v &= 0xFu;
                uint32_t fb = (0x6996u >> v) & 1u;
                word |= (fb << (31 - i));
                st = ((st << 1) & 0x1FFFFu) | fb;
            }
            uint8_t got_ch = 99, got_half = 99, got_off = 99;
            uint32_t got_st = 0;
            bool matched = lr_lh2_match_lfsr_bits(NULL, word, 0xFFFFFFFCu, &got_ch, &got_half, &got_st, &got_off);
            assert(matched && got_ch == (uint8_t)ch && got_half == (uint8_t)half && got_st == init_st && got_off == 0u);
            if (ch < 2) {
                int32_t pos = lr_lh2_lfsr_bit_pos(&sob_test, got_ch, got_half, got_st);
                assert(pos == 1234);
            }
        }
    }
    printf("    PASS (OOTX folded CRC OK, 32/32 LH2 LFSR polynomials matched!)\n");
}

static void test_end_to_end_lh2_auto_basecal_and_6dof(void) {
    printf("[2] Testing LH 2.0 Auto Base-Station Discovery (2 bases) + 6DOF EKF...\n");
    lr_device_model_t dev;
    init_tracker3_model(&dev);
    lr_engine_t eng;
    lr_engine_init(&eng, &dev);

    /* Ground truth: 2 LH2 bases mounted at (-1.5, 2.0, -1.8) and (+1.6, 2.1, -1.5) looking toward origin */
    lr_pose_t true_wfb[2];
    true_wfb[0].pos = lr_v3(-1.5f, 2.0f, -1.8f);
    true_wfb[0].rot = lr_q_between(lr_v3(0, 0, -1), lr_v3_normalize(lr_v3_neg(true_wfb[0].pos)));
    true_wfb[1].pos = lr_v3( 1.6f, 2.1f, -1.5f);
    true_wfb[1].rot = lr_q_between(lr_v3(0, 0, -1), lr_v3_normalize(lr_v3_neg(true_wfb[1].pos)));

    lr_base_cal_t true_cal[2];
    memset(true_cal, 0, sizeof(true_cal));
    true_cal[0].axis[0].phase = 0.01f; true_cal[0].axis[1].tilt = -0.005f;
    true_cal[1].axis[0].tilt  = 0.008f; true_cal[1].axis[1].phase = -0.01f;

    uint8_t ootx_bits[2][512];
    int ootx_len[2];
    for (int b = 0; b < 2; b++) {
        lr_vec3_t up_in_base = lr_q_rotate(lr_q_conj(true_wfb[b].rot), lr_v3(0, 1, 0));
        int8_t acc[3] = {
            (int8_t)(up_in_base.x * 120.0f),
            (int8_t)(up_in_base.y * 120.0f),
            (int8_t)(up_in_base.z * 120.0f)
        };
        uint8_t pl[43];
        make_ootx_payload(pl, 43, 0x20000001u + (uint32_t)b, &true_cal[b], acc);
        ootx_len[b] = build_ootx_bits(pl, 43, ootx_bits[b], 512);
    }

    /* Simulate 10 seconds still (to decode OOTX + auto-solve both base stations), then 3 seconds moving! */
    lr_pose_t body_pose = { lr_q_from_rotvec(lr_v3(0.15f, -0.3f, 0.05f)), lr_v3(0.0f, 0.0f, 0.0f) };
    double dt = 0.004; /* 250 Hz IMU */
    int64_t next_sync96[2] = { 100000, 350000 };
    int64_t per96[2] = { 2 * (int64_t)lr_lh2_nominal_period48(0), 2 * (int64_t)lr_lh2_nominal_period48(1) };
    int rot_cnt[2] = { 0, 0 };

    float max_pos_err = 0.0f;
    int moving_checks = 0;

    for (int step = 0; step < 3250; step++) {
        double t = step * dt;
        
        lr_vec3_t acc_w = lr_v3(0, 0, 0);
        lr_vec3_t omega = lr_v3(0, 0, 0);
        if (t > 10.0) {
            double tm = t - 10.0;
            body_pose.pos = lr_v3(0.25f * sinf((float)(1.5 * tm)), 0.15f * sinf((float)(2.0 * tm)), 0.20f * (1.0f - cosf((float)(1.5 * tm))));
            
            acc_w = lr_v3(-0.25f * 2.25f * sinf((float)(1.5 * tm)), -0.15f * 4.0f * sinf((float)(2.0 * tm)), 0.20f * 2.25f * cosf((float)(1.5 * tm)));
            omega = lr_v3(0.0f, 0.3f * cosf((float)tm), 0.0f);
            body_pose.rot = lr_q_normalize(lr_q_mul(body_pose.rot, lr_q_from_rotvec(lr_v3_scale(omega, (float)dt))));
        }

        /* Synthesize IMU raw sample */
        lr_vec3_t spec_force_w = lr_v3_sub(acc_w, lr_v3(0.0f, -LR_GRAVITY, 0.0f));
        lr_vec3_t spec_force_b = lr_q_rotate(lr_q_conj(body_pose.rot), spec_force_w);
        int16_t acc_raw[3]  = { (int16_t)(spec_force_b.x / dev.acc_lsb), (int16_t)(spec_force_b.y / dev.acc_lsb), (int16_t)(spec_force_b.z / dev.acc_lsb) };
        int16_t gyro_raw[3] = { (int16_t)(omega.x / dev.gyro_lsb), (int16_t)(omega.y / dev.gyro_lsb), (int16_t)(omega.z / dev.gyro_lsb) };
        lr_engine_feed_imu_raw(&eng, t, acc_raw, gyro_raw);

        /* Synthesize LH2 syncs & sweeps */
        int64_t t96_now = (int64_t)(t * 96e6);
        for (int b = 0; b < 2; b++) {
            while (next_sync96[b] <= t96_now) {
                uint8_t bit = ootx_bits[b][rot_cnt[b] % ootx_len[b]];
                lr_engine_feed_lh2_sync(&eng, next_sync96[b], (uint8_t)b, bit);

                /* Emit visible sensors for plane 0 & plane 1 during this revolution */
                lr_pose_t bfw = lr_pose_inverse(true_wfb[b]);
                for (int s = 0; s < dev.num_sensors; s++) {
                    lr_vec3_t pw = lr_pose_apply(body_pose, dev.points[s]);
                    lr_vec3_t pb = lr_pose_apply(bfw, pw);
                    lr_vec3_t nb = lr_q_rotate(bfw.rot, lr_q_rotate(body_pose.rot, dev.normals[s]));
                    if (lr_v3_dot(nb, lr_v3_neg(pb)) < 0.25f * lr_v3_norm(pb)) continue;
                    for (int ax = 0; ax < 2; ax++) {
                        float ang = lr_reproject_angle(&true_cal[b], ax, pb);
                        float rotor_ang = ang + (float)(2 + 2 * ax) * (LR_PI / 3.0f);
                        if (rotor_ang < 0.0f) rotor_ang += LR_TWO_PI;
                        int64_t sw_t96 = next_sync96[b] + (int64_t)((double)rotor_ang / (2.0 * 3.14159265358979323846) * (double)per96[b]);
                        lr_engine_feed_lh2_sweep(&eng, sw_t96, (uint8_t)b, (uint8_t)s);
                    }
                }
                next_sync96[b] += per96[b];
                rot_cnt[b]++;
            }
        }

        if (t > 10.5 && eng.ekf.initialized) {
            /* Compare relative displacement from t=10.0 origin (up to global yaw around Y) */
            float r_true = lr_v3_norm(body_pose.pos);
            float r_est  = lr_v3_norm(eng.ekf.p);
            float err = fabsf(r_true - r_est);
            if (err > max_pos_err) max_pos_err = err;
            moving_checks++;
        }
    }

    assert(lr_engine_calibrated_base_count(&eng) == 2);
    assert(eng.ekf.initialized);
    assert(moving_checks > 100);
    /* Verify solved distance between Base 0 and Base 1 matches ground truth! */
    float true_base_dist = lr_v3_norm(lr_v3_sub(true_wfb[0].pos, true_wfb[1].pos));
    float est_base_dist  = lr_v3_norm(lr_v3_sub(eng.stations[0].world_from_base.pos, eng.stations[1].world_from_base.pos));
    float base_dist_err  = fabsf(true_base_dist - est_base_dist);
    printf("    Auto-solved 2 LH2 bases! Inter-base distance: true=%.4fm, solved=%.4fm (err=%.2f mm)\n",
           true_base_dist, est_base_dist, base_dist_err * 1000.0f);
    printf("    EKF moving trajectory radius max error: %.2f mm (accepted=%u, rms=%.3f mrad)\n",
           max_pos_err * 1000.0f, eng.ekf.accepted, eng.ekf.last_rms_ema * 1000.0f);
    assert(base_dist_err < 0.01f); /* < 1 cm */
    assert(max_pos_err < 0.01f);   /* < 1 cm */
    printf("    PASS!\n");
}

static void test_end_to_end_lh1_tdm_auto_basecal_and_6dof(void) {
    printf("[3] Testing LH 1.0 TDM Pulse Decode + Auto Base-Station Discovery + 6DOF EKF...\n");
    lr_device_model_t dev;
    init_tracker3_model(&dev);
    lr_engine_t eng;
    lr_engine_init(&eng, &dev);

    lr_pose_t true_wfb;
    true_wfb.pos = lr_v3(0.0f, 1.8f, -2.0f);
    true_wfb.rot = lr_q_between(lr_v3(0, 0, -1), lr_v3_normalize(lr_v3_neg(true_wfb.pos)));
    lr_base_cal_t true_cal;
    memset(&true_cal, 0, sizeof(true_cal));
    true_cal.axis[0].gen1 = true; true_cal.axis[1].gen1 = true;
    true_cal.axis[0].phase = 0.012f; true_cal.axis[1].tilt = -0.007f;

    lr_vec3_t up_in_base = lr_q_rotate(lr_q_conj(true_wfb.rot), lr_v3(0, 1, 0));
    int8_t acc[3] = { (int8_t)(up_in_base.x * 120.0f), (int8_t)(up_in_base.y * 120.0f), (int8_t)(up_in_base.z * 120.0f) };
    uint8_t pl[33], ootx_bits[400];
    make_ootx_payload(pl, 33, 0x10000001u, &true_cal, acc);
    int ootx_len = build_ootx_bits(pl, 33, ootx_bits, 400);
    assert(ootx_len == 358);

    lr_pose_t body_pose = { lr_q_from_rotvec(lr_v3(-0.1f, 0.2f, 0.08f)), lr_v3(0, 0, 0) };
    lr_pose_t bfw = lr_pose_inverse(true_wfb);
    int64_t slot_t48 = 100000;
    const int64_t half_per = 400000; /* 1/120 s @ 48 MHz */
    static const uint16_t bins[8] = { 3000, 4000, 5000, 6000, 3500, 4500, 5500, 6500 };

    /* 720 slots = 6 seconds (2 full LH1 OOTX frames + auto base solve + EKF lock) */
    for (int slot = 0; slot < 720; slot++) {
        uint8_t axis = (uint8_t)(slot & 1);
        uint8_t data = ootx_bits[slot % ootx_len];
        uint16_t sync_w = (uint16_t)(bins[(axis ? 4 : 0) + data] + 70);

        /* Feed IMU */
        double t_sec = (double)slot_t48 / 48e6;
        lr_vec3_t sf_b = lr_q_rotate(lr_q_conj(body_pose.rot), lr_v3(0, LR_GRAVITY, 0));
        int16_t acc_r[3] = { (int16_t)(sf_b.x / dev.acc_lsb), (int16_t)(sf_b.y / dev.acc_lsb), (int16_t)(sf_b.z / dev.acc_lsb) };
        int16_t gyr_r[3] = { 0, 0, 0 };
        lr_engine_feed_imu_raw(&eng, t_sec, acc_r, gyr_r);

        /* Sync flash on first 4 sensors */
        for (int s = 0; s < 4; s++) {
            lr_engine_feed_lh1_pulse(&eng, (uint8_t)s, slot_t48, sync_w);
        }
        /* Sweep hits for visible sensors */
        for (int s = 0; s < dev.num_sensors; s++) {
            lr_vec3_t pw = lr_pose_apply(body_pose, dev.points[s]);
            lr_vec3_t pb = lr_pose_apply(bfw, pw);
            lr_vec3_t nb = lr_q_rotate(bfw.rot, lr_q_rotate(body_pose.rot, dev.normals[s]));
            if (lr_v3_dot(nb, lr_v3_neg(pb)) < 0.25f * lr_v3_norm(pb)) continue;
            float ang = lr_reproject_angle(&true_cal, axis, pb);
            double rotor_ang = (double)ang + 1.57079632679489661923;
            int64_t dt_mid = (int64_t)(rotor_ang / (2.0 * 3.14159265358979323846) * 800000.0);
            uint16_t sw_len = 250;
            lr_engine_feed_lh1_pulse(&eng, (uint8_t)s, slot_t48 + dt_mid - sw_len / 2, sw_len);
        }
        slot_t48 += half_per;
    }

    assert(eng.stations[LR_FIRST_LH1_SLOT].has_cal);
    assert(eng.stations[LR_FIRST_LH1_SLOT].has_pose);
    assert(eng.ekf.initialized);
    float dist_true = lr_v3_norm(true_wfb.pos);
    float dist_est  = lr_v3_norm(eng.stations[LR_FIRST_LH1_SLOT].world_from_base.pos);
    printf("    LH1 Base auto-solved! ID=0x%08X, dist: true=%.4fm, solved=%.4fm (err=%.2f mm, rms=%.3f mrad)\n",
           eng.stations[LR_FIRST_LH1_SLOT].id, dist_true, dist_est, fabsf(dist_true - dist_est) * 1000.0f,
           eng.stations[LR_FIRST_LH1_SLOT].calib_rms * 1000.0f);
    assert(fabsf(dist_true - dist_est) < 0.01f);
    printf("    PASS!\n");
}

/* ---- [4] Universe maintenance: moved base, reload, replaced base (SteamVR DB semantics) ---- */
typedef struct {
    lr_pose_t     wfb[2];
    lr_base_cal_t cal[2];
    uint8_t       bits[2][512];
    int           len[2];
    int64_t       next96[2];
    int           rot[2];
} sim2_t;

static void sim2_set_base(sim2_t *sm, int b, lr_vec3_t pos, float yaw, uint32_t id) {
    sm->wfb[b].pos = pos;
    lr_quat_t look = lr_q_between(lr_v3(0, 0, -1), lr_v3_normalize(lr_v3_neg(pos)));
    sm->wfb[b].rot = lr_q_normalize(lr_q_mul(lr_q_from_rotvec(lr_v3(0, yaw, 0)), look));
    lr_vec3_t up_in_base = lr_q_rotate(lr_q_conj(sm->wfb[b].rot), lr_v3(0, 1, 0));
    int8_t acc[3] = { (int8_t)(up_in_base.x * 120.0f), (int8_t)(up_in_base.y * 120.0f), (int8_t)(up_in_base.z * 120.0f) };
    uint8_t pl[43];
    make_ootx_payload(pl, 43, id, &sm->cal[b], acc);
    sm->len[b] = build_ootx_bits(pl, 43, sm->bits[b], 512);
}

/* Still tracker at body_pose for [t0, t1): IMU at 250 Hz and both bases' syncs + sweeps. */
static void sim2_run(lr_engine_t *eng, const lr_device_model_t *dev, sim2_t *sm, lr_pose_t body, double t0, double t1) {
    const double dt = 0.004;
    for (double t = t0; t < t1; t += dt) {
        lr_vec3_t f_b = lr_q_rotate(lr_q_conj(body.rot), lr_v3(0.0f, LR_GRAVITY, 0.0f));
        int16_t acc[3] = { (int16_t)(f_b.x / dev->acc_lsb), (int16_t)(f_b.y / dev->acc_lsb), (int16_t)(f_b.z / dev->acc_lsb) };
        int16_t gyr[3] = { 0, 0, 0 };
        lr_engine_feed_imu_raw(eng, t, acc, gyr);
        int64_t now96 = (int64_t)(t * 96e6);
        for (int b = 0; b < 2; b++) {
            int64_t per96 = 2 * (int64_t)lr_lh2_nominal_period48((uint8_t)b);
            while (sm->next96[b] <= now96) {
                lr_engine_feed_lh2_sync(eng, sm->next96[b], (uint8_t)b, sm->bits[b][sm->rot[b] % sm->len[b]]);
                lr_pose_t bfw = lr_pose_inverse(sm->wfb[b]);
                for (int s = 0; s < dev->num_sensors; s++) {
                    lr_vec3_t pb = lr_pose_apply(bfw, lr_pose_apply(body, dev->points[s]));
                    lr_vec3_t nb = lr_q_rotate(bfw.rot, lr_q_rotate(body.rot, dev->normals[s]));
                    if (lr_v3_dot(nb, lr_v3_neg(pb)) < 0.25f * lr_v3_norm(pb)) continue;
                    for (int ax = 0; ax < 2; ax++) {
                        float rotor = lr_reproject_angle(&sm->cal[b], ax, pb) + (float)(2 + 2 * ax) * (LR_PI / 3.0f);
                        if (rotor < 0.0f) rotor += LR_TWO_PI;
                        int64_t sw = sm->next96[b] + (int64_t)((double)rotor / (2.0 * 3.14159265358979323846) * (double)per96);
                        lr_engine_feed_lh2_sweep(eng, sw, (uint8_t)b, (uint8_t)s);
                    }
                }
                sm->next96[b] += per96;
                sm->rot[b]++;
            }
        }
    }
}

/* Error of the solved base-1-in-base-0 pose against the truth (position m, angle rad). */
static void rel_err(const lr_engine_t *eng, const sim2_t *sm, float *dpos, float *dang) {
    lr_pose_t est = lr_pose_mul(lr_pose_inverse(eng->stations[0].world_from_base), eng->stations[1].world_from_base);
    lr_pose_t tru = lr_pose_mul(lr_pose_inverse(sm->wfb[0]), sm->wfb[1]);
    *dpos = lr_v3_norm(lr_v3_sub(est.pos, tru.pos));
    lr_quat_t dq = lr_q_mul(lr_q_conj(est.rot), tru.rot);
    *dang = 2.0f * acosf(fminf(1.0f, fabsf(dq.w)));
}

static void test_universe_maintenance(void) {
    printf("[4] Testing base pose maintenance (moved base, reload, replaced base)...\n");
    lr_device_model_t dev;
    init_tracker3_model(&dev);
    static sim2_t sm;
    memset(&sm, 0, sizeof(sm));
    sm.cal[0].axis[0].phase = 0.01f; sm.cal[0].axis[1].tilt = -0.005f;
    sm.cal[1].axis[0].tilt  = 0.008f; sm.cal[1].axis[1].phase = -0.01f;
    sm.next96[0] = 100000; sm.next96[1] = 350000;
    sim2_set_base(&sm, 0, lr_v3(-1.5f, 2.0f, -1.8f), 0.0f, 0x20000001u);
    sim2_set_base(&sm, 1, lr_v3( 1.6f, 2.1f, -1.5f), 0.0f, 0x20000002u);
    static lr_engine_t eng;
    lr_engine_init(&eng, &dev);
    lr_pose_t body = { lr_q_from_rotvec(lr_v3(0.15f, -0.3f, 0.05f)), lr_v3(0, 0, 0) };
    float dp, da;

    sim2_run(&eng, &dev, &sm, body, 0.0, 12.0);
    rel_err(&eng, &sm, &dp, &da);
    printf("    initial: bases placed %d, relationships %u, base1-in-base0 error %.2f mm %.3f deg, dirty %d\n",
           lr_engine_calibrated_base_count(&eng), eng.total_relationships, dp * 1e3f, da * 57.2958f, eng.db_dirty);
    assert(lr_engine_calibrated_base_count(&eng) == 2 && dp < 0.005f && eng.db_dirty);
    eng.db_dirty = false;

    /* Base 1 (the one farther from the origin) is moved 30 cm and turned 10 degrees. */
    sim2_set_base(&sm, 1, lr_v3(1.9f, 2.1f, -1.5f), 0.1745f, 0x20000002u);
    uint32_t moves0 = eng.total_base_moves;
    double t = 12.0;
    while (t < 90.0 && eng.total_base_moves == moves0) { sim2_run(&eng, &dev, &sm, body, t, t + 1.0); t += 1.0; }
    sim2_run(&eng, &dev, &sm, body, t, t + 3.0); t += 3.0;
    rel_err(&eng, &sm, &dp, &da);
    printf("    moved base re-placed after %.0f s: error %.2f mm %.3f deg, moves %u, inconsistent %u, resets %u, "
           "tracking %d pos (%.4f %.4f %.4f)\n", t - 12.0, dp * 1e3f, da * 57.2958f, eng.total_base_moves - moves0,
           eng.inconsistent_events, eng.tracking_resets, eng.ekf.initialized, eng.ekf.p.x, eng.ekf.p.y, eng.ekf.p.z);
    assert(eng.total_base_moves > moves0 && dp < 0.005f && da < 0.002f && eng.db_dirty);
    assert(t - 12.0 < 20.0);                                    /* well before the 60 s re-arm */
    assert(eng.ekf.initialized && lr_v3_norm(eng.ekf.p) < 0.01f); /* world stayed with base 0 */

    /* Reload (as from flash): tracking starts from the stored poses, nothing is re-solved. */
    static lr_base_station_t saved[LR_MAX_BASES];
    lr_engine_export_stations(&eng, saved);
    static lr_engine_t eng2;
    lr_engine_init(&eng2, &dev);
    memcpy(eng2.stations, saved, sizeof(saved));
    lr_engine_stations_loaded(&eng2);
    sm.next96[0] = (int64_t)(t * 96e6); sm.next96[1] = sm.next96[0] + 250000;
    sim2_run(&eng2, &dev, &sm, body, t, t + 2.0);
    printf("    reloaded: tracking %d after 2 s, base solves %u, pos (%.4f %.4f %.4f)\n", eng2.ekf.initialized,
           eng2.total_base_solves, eng2.ekf.p.x, eng2.ekf.p.y, eng2.ekf.p.z);
    assert(eng2.ekf.initialized && eng2.total_base_solves == 0 && lr_v3_norm(eng2.ekf.p) < 0.01f);
    t += 2.0;

    /* Channel 1 now carries another base (different OOTX id) somewhere else. */
    sim2_set_base(&sm, 1, lr_v3(0.5f, 2.3f, -2.6f), -0.2f, 0x20000077u);
    uint32_t mis0 = eng2.misattributions;
    double t_rep = t;
    while (t < t_rep + 40.0 && !(eng2.misattributions > mis0 && eng2.stations[1].has_pose)) {
        sim2_run(&eng2, &dev, &sm, body, t, t + 1.0); t += 1.0;
    }
    rel_err(&eng2, &sm, &dp, &da);
    printf("    replaced base: misattributions %u, id %08x, re-placed after %.0f s, error %.2f mm %.3f deg\n",
           eng2.misattributions - mis0, eng2.stations[1].id, t - t_rep, dp * 1e3f, da * 57.2958f);
    assert(eng2.misattributions > mis0 && eng2.stations[1].id == 0x20000077u && eng2.stations[1].has_pose && dp < 0.005f);
    printf("    PASS!\n");
}

int main(void) {
    setvbuf(stdout, NULL, _IONBF, 0);
    printf("=== Lightroom C99 On-MCU Solver Unit & End-to-End Tests ===\n");
    printf("  sizeof(lr_engine_t) = %u bytes (fits easily in SAMG55 160 KB SRAM!)\n", (unsigned)sizeof(lr_engine_t));
    test_ootx_and_lfsr();
    test_end_to_end_lh2_auto_basecal_and_6dof();
    test_end_to_end_lh1_tdm_auto_basecal_and_6dof();
    test_universe_maintenance();
    printf("=== ALL TESTS PASSED ===\n");
    return 0;
}

