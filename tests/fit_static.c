/* Offline check of the LH2 sweep-time convention: reads capture_static.py output (mean angle
 * and envelope width per sensor plane, computed with sweep time = envelope centre) and fits the
 * base pose with the on-tracker solver for sweep time = rise + alpha * width, alpha = 0..1. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "lr_posesolve.h"
#include "lr_reproject.h"

static const double k_period48[16] = {959000, 957000, 953000, 949000, 947000, 943000, 941000, 939000,
                                      937000, 929000, 919000, 911000, 907000, 901000, 893000, 887000};

int main(int argc, char **argv) {
    if (argc < 2) { fprintf(stderr, "usage: fit_static <capture.txt>\n"); return 2; }
    FILE *f = fopen(argv[1], "r");
    if (!f) { perror(argv[1]); return 2; }
    lr_device_model_t dev; memset(&dev, 0, sizeof dev);
    for (int i = 0; i < 32; i++) dev.port_to_sensor[i] = -1;
    lr_base_cal_t cal; memset(&cal, 0, sizeof cal);
    int ch = 5, nobs = 0;
    int osens[64], oaxis[64]; float oang[64], owid[64];
    char line[512];
    while (fgets(line, sizeof line, f)) {
        if (!strncmp(line, "channel", 7)) sscanf(line + 7, "%d", &ch);
        else if (!strncmp(line, "cal", 3)) {
            float v[14]; char *p = line + 3;
            for (int i = 0; i < 14; i++) v[i] = strtof(p, &p);
            for (int a = 0; a < 2; a++) {
                lr_axis_cal_t *c = &cal.axis[a];
                c->phase = v[7*a]; c->tilt = v[7*a+1]; c->curve = v[7*a+2]; c->gib_phase = v[7*a+3];
                c->gib_mag = v[7*a+4]; c->ogee_phase = v[7*a+5]; c->ogee_mag = v[7*a+6]; c->gen1 = false;
            }
        } else if (line[0] == 's' && line[1] == ' ') {
            int port; float x[6];
            sscanf(line + 2, "%d %f %f %f %f %f %f", &port, &x[0], &x[1], &x[2], &x[3], &x[4], &x[5]);
            int i = dev.num_sensors++;
            dev.points[i] = lr_v3(x[0], x[1], x[2]);
            dev.normals[i] = lr_v3_normalize(lr_v3(x[3], x[4], x[5]));
            if (port >= 0 && port < 32) dev.port_to_sensor[port] = (int8_t)i;
        } else if (line[0] == 'o' && nobs < 64) {
            sscanf(line + 2, "%d %d %f %f", &osens[nobs], &oaxis[nobs], &oang[nobs], &owid[nobs]);
            nobs++;
        }
    }
    fclose(f);
    printf("%d sensors, %d sensor planes, channel %d\n", dev.num_sensors, nobs, ch + 1);
    printf("cal ax0 phase %+.5f tilt %+.5f curve %+.5f gib %+.5f/%+.5f ogee %+.5f/%+.5f\n", cal.axis[0].phase,
           cal.axis[0].tilt, cal.axis[0].curve, cal.axis[0].gib_phase, cal.axis[0].gib_mag, cal.axis[0].ogee_phase, cal.axis[0].ogee_mag);
    printf("cal ax1 phase %+.5f tilt %+.5f curve %+.5f gib %+.5f/%+.5f ogee %+.5f/%+.5f\n", cal.axis[1].phase,
           cal.axis[1].tilt, cal.axis[1].curve, cal.axis[1].gib_phase, cal.axis[1].gib_mag, cal.axis[1].ogee_phase, cal.axis[1].ogee_mag);
    double best_rms = 1e9, best_alpha = 0;
    lr_pose_t best_pose = lr_pose_identity();
    for (int variant = 0; variant < 2; variant++) {
        const lr_base_cal_t *use = &cal;
        lr_base_cal_t zero; memset(&zero, 0, sizeof zero);
        if (variant == 1) { use = &zero; printf("--- without OOTX calibration\n"); }
        else printf("--- with OOTX calibration\n");
        for (int ai = 0; ai <= 10; ai++) {
            double alpha = ai / 10.0;
            lr_angle_obs_t obs[64];
            for (int i = 0; i < nobs; i++) {
                obs[i].t_sec = 0; obs[i].channel = (uint8_t)ch; obs[i].axis = (uint8_t)oaxis[i];
                obs[i].sensor = (uint8_t)osens[i]; obs[i].revs = 0;
                obs[i].angle = oang[i] + (float)((alpha - 0.5) * owid[i] * 2.0 * LR_PI / k_period48[ch]);
            }
            lr_pose_t pose;
            lr_pose_fit_t fit = lr_solve_body_in_base(obs, nobs, &dev, use, NULL, NULL, &pose);
            printf("alpha %.1f: ok %d used %2d rms %7.1f urad  dist %.3f m\n", alpha, fit.ok, fit.used, fit.rms * 1e6,
                   lr_v3_norm(pose.pos));
            if (variant == 0 && fit.ok && fit.rms < best_rms) { best_rms = fit.rms; best_alpha = alpha; best_pose = pose; }
        }
    }
    printf("best alpha %.1f rms %.1f urad; residuals:\n", best_alpha, best_rms * 1e6);
    for (int i = 0; i < nobs; i++) {
        float ang = oang[i] + (float)((best_alpha - 0.5) * owid[i] * 2.0 * LR_PI / k_period48[ch]);
        lr_vec3_t pb = lr_pose_apply(best_pose, dev.points[osens[i]]);
        float r = lr_wrap_pi(ang - lr_reproject_angle(&cal, oaxis[i], pb));
        printf("  sensor %2d plane %d width %6.0f ticks  residual %+8.1f urad\n", osens[i], oaxis[i], owid[i], r * 1e6);
    }
    return 0;
}
