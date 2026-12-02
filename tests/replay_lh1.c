/* Replay a pulse + IMU dump (NekoVR trace decoded by its own Watchman decoder) through the
 * Lightroom engine: checks the LH1 TDM decoder, OOTX, automatic base placement and the EKF on
 * real Tracker 3.0 data.
 *   replay_lh1 <device.txt: "s <port> px py pz nx ny nz" lines> <dump.txt: "P sensor t48 width" / "I t48 ax ay az gx gy gz">
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "lr_engine.h"

typedef struct { int64_t t; int kind; int a; int16_t v[6]; } ev_t;

static int cmp_ev(const void *x, const void *y) {
    const ev_t *a = x, *b = y;
    return (a->t < b->t) ? -1 : (a->t > b->t);
}

int main(int argc, char **argv) {
    if (argc < 3) { fprintf(stderr, "usage: replay_lh1 device.txt dump.txt\n"); return 2; }
    lr_device_model_t dev; memset(&dev, 0, sizeof dev);
    for (int i = 0; i < 32; i++) dev.port_to_sensor[i] = -1;
    dev.body_from_imu = lr_m3_identity();
    dev.acc_scale = dev.gyro_scale = lr_v3(1, 1, 1);
    lr_device_set_imu_ranges(&dev, WATCHMAN_GYRO_RANGE_2000DPS, WATCHMAN_ACCEL_RANGE_8G);
    dev.acc_lsb = LR_GRAVITY / 5196.0f;      /* Tracker 3.0 MPU-6500 counts per g (measured) */
    char line[256];
    FILE *f = fopen(argv[1], "r");
    while (f && fgets(line, sizeof line, f)) {
        int port; float x[6];
        if (line[0] == 's' && sscanf(line + 2, "%d %f %f %f %f %f %f", &port, &x[0], &x[1], &x[2], &x[3], &x[4], &x[5]) == 7) {
            int i = dev.num_sensors++;
            dev.points[i] = lr_v3(x[0], x[1], x[2]);
            dev.normals[i] = lr_v3_normalize(lr_v3(x[3], x[4], x[5]));
            dev.port_to_sensor[port] = (int8_t)i;
        }
    }
    if (f) fclose(f);
    int cap = 1 << 17, n = 0;
    ev_t *ev = malloc(sizeof(ev_t) * cap);
    f = fopen(argv[2], "r");
    while (f && fgets(line, sizeof line, f) && n < cap) {
        long long t; int a, b, c, d, e, g, h;
        if (line[0] == 'P' && sscanf(line + 2, "%d %lld %d", &a, &t, &b) == 3) {
            ev[n].t = t; ev[n].kind = 0; ev[n].a = a; ev[n].v[0] = (int16_t)(b > 65535 ? 65535 : b); n++;
        } else if (line[0] == 'I' && sscanf(line + 2, "%lld %d %d %d %d %d %d", &t, &a, &b, &c, &d, &e, &g) == 7) {
            ev[n].t = t; ev[n].kind = 1; ev[n].v[0] = a; ev[n].v[1] = b; ev[n].v[2] = c;
            ev[n].v[3] = d; ev[n].v[4] = e; ev[n].v[5] = g; n++;
        }
        (void)h;
    }
    if (f) fclose(f);
    qsort(ev, n, sizeof(ev_t), cmp_ev);
    printf("%d sensors, %d events over %.1f s\n", dev.num_sensors, n, (ev[n - 1].t - ev[0].t) / 48e6);

    static lr_engine_t eng;
    lr_engine_init(&eng, &dev);
    double next = ev[0].t / 48e6 + 1.0;
    int lost_events = 0; bool was_tracking = false; double first_track = -1;
    for (int i = 0; i < n; i++) {
        double ts = ev[i].t / 48e6;
        if (ev[i].kind == 0) {
            lr_engine_feed_lh1_pulse(&eng, (uint8_t)ev[i].a, ev[i].t, (uint16_t)ev[i].v[0]);
        } else {
            int16_t acc[3] = {ev[i].v[0], ev[i].v[1], ev[i].v[2]}, gyr[3] = {ev[i].v[3], ev[i].v[4], ev[i].v[5]};
            lr_engine_feed_imu_raw(&eng, ts, acc, gyr);
        }
        if (eng.ekf.initialized && !was_tracking && first_track < 0) first_track = ts - ev[0].t / 48e6;
        if (!eng.ekf.initialized && was_tracking) lost_events++;
        was_tracking = eng.ekf.initialized;
        if (ts >= next || i == n - 1) {
            next += 2.0;
            printf("t=%5.1f lh1 angles %6u", ts - ev[0].t / 48e6, eng.total_lh1_angles);
            for (int b = 0; b < (int)LR_MAX_LH1_BASES; b++) {
                const lr_lh1_base_t *lb = &eng.lh1.base[b];
                const lr_base_station_t *st = &eng.stations[LR_FIRST_LH1_SLOT + b];
                if (!st->active && !lb->sync_count) continue;
                printf(" | base %c syncs %u ootx %u%% id %08x cal %d pose %d rms %.0furad", 'B' + b, lb->sync_count,
                       lr_ootx_progress_pct(&lb->ootx), st->id, st->has_cal, st->has_pose, st->calib_rms * 1e6);
            }
            if (eng.ekf.initialized)
                printf(" | EKF pos (%.3f %.3f %.3f) rms %.0furad acc %u", eng.ekf.p.x, eng.ekf.p.y, eng.ekf.p.z,
                       eng.ekf.last_rms_ema * 1e6, eng.ekf.accepted);
            printf("\n");
        }
    }
    printf("first tracking at %.1f s, track losses %d, base solves %u\n", first_track, lost_events, eng.total_base_solves);
    return 0;
}
