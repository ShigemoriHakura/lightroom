#include "lr_lh1_tdm.h"
#include <string.h>
#include <math.h>

/* Nominal LH1 sync pulse widths (48MHz ticks): 3000 + 500*(4*skip + 2*data + axis)
 * Wait: SteamVR order from NekoVR tdm.go:
 *   tdmSyncBins = {3000, 4000, 5000, 6000, 3500, 4500, 5500, 6500}
 *   i=0: 3000 -> axis=0, data=0, skip=0
 *   i=1: 4000 -> axis=0, data=1, skip=0
 *   i=2: 5000 -> axis=0, data=0, skip=1
 *   i=3: 6000 -> axis=0, data=1, skip=1
 *   i=4: 3500 -> axis=1, data=0, skip=0
 *   i=5: 4500 -> axis=1, data=1, skip=0
 *   i=6: 5500 -> axis=1, data=0, skip=1
 *   i=7: 6500 -> axis=1, data=1, skip=1
 */
static const int32_t k_sync_bins[8] = {
    3000, 4000, 5000, 6000,
    3500, 4500, 5500, 6500
};

static bool decode_sync_width(int32_t width, int32_t offset, uint8_t *axis, uint8_t *data, bool *skip) {
    int32_t w = width - offset;
    for (int i = 0; i < 8; i++) {
        if (w >= k_sync_bins[i] - 300 && w <= k_sync_bins[i] + 150) {
            *skip = (((i >> 1) & 1) != 0);
            *data = (uint8_t)(i & 1);
            *axis = (uint8_t)(i >= 4 ? 1 : 0);
            return true;
        }
    }
    return false;
}

void lr_lh1_init(lr_lh1_tdm_t *tdm, const int8_t port_to_sensor[LR_MAX_SENSORS], int32_t width_offset_ticks) {
    memset(tdm, 0, sizeof(*tdm));
    memcpy(tdm->port_to_sensor, port_to_sensor, LR_MAX_SENSORS);
    tdm->width_offset_ticks = width_offset_ticks;
    tdm->sweeping_base = -1;
    for (int b = 0; b < (int)LR_MAX_LH1_BASES; b++) {
        tdm->base[b].period_t48 = LR_LH1_NOMINAL_PERIOD;
        lr_ootx_init(&tdm->base[b].ootx, true);
    }
}

void lr_lh1_reset(lr_lh1_tdm_t *tdm) {
    int8_t map[LR_MAX_SENSORS];
    int32_t off = tdm->width_offset_ticks;
    memcpy(map, tdm->port_to_sensor, LR_MAX_SENSORS);
    lr_lh1_init(tdm, map, off);
}

int64_t lr_lh1_unwrap_time(lr_lh1_tdm_t *tdm, uint32_t t32) {
    if (!tdm->has_time) {
        tdm->has_time = true;
        tdm->last_t32 = t32;
        tdm->t64_high = 0;
        return (int64_t)t32;
    }
    int32_t diff = (int32_t)(t32 - tdm->last_t32);
    if (diff < -0x40000000) {
        tdm->t64_high += ((int64_t)1 << 32);
    } else if (diff > 0x40000000) {
        tdm->t64_high -= ((int64_t)1 << 32);
    }
    if (t32 < tdm->last_t32 && diff > 0) {
        tdm->t64_high += ((int64_t)1 << 32);
    }
    tdm->last_t32 = t32;
    return tdm->t64_high + (int64_t)t32;
}

static void flush_sync_cluster(lr_lh1_tdm_t *tdm, int *ootx_base_out) {
    if (!tdm->cluster_open || tdm->cluster_count == 0) {
        tdm->cluster_open = false;
        return;
    }
    int64_t t_sync = tdm->cluster_t48;
    int32_t avg_len = (int32_t)(tdm->cluster_len_sum / tdm->cluster_count);
    tdm->cluster_open = false;
    tdm->cluster_count = 0;
    tdm->cluster_len_sum = 0;
    tdm->cluster_sensor_mask = 0;

    uint8_t axis = 0, data = 0;
    bool skip = false;
    if (!decode_sync_width(avg_len, tdm->width_offset_ticks, &axis, &data, &skip)) {
        return;
    }

    /* Determine whether this flash belongs to Base 0 (master) or Base 1 (slave ~400us after master) */
    int bidx = 0;
    if (tdm->base[0].active) {
        int64_t dt0 = t_sync - tdm->slot_master_t48;
        if (dt0 > 12000 && dt0 < 32000) {
            /* ~250..666 us after Base 0 sync -> Base 1 (B/C optical or A/B cable slave) */
            bidx = 1;
        } else {
            bidx = 0;
            tdm->slot_master_t48 = t_sync;
        }
    } else {
        bidx = 0;
        tdm->slot_master_t48 = t_sync;
    }

    lr_lh1_base_t *b = &tdm->base[bidx];
    if (!b->active) {
        b->active = true;
        b->last_sync_t48 = t_sync;
        b->period_t48 = LR_LH1_NOMINAL_PERIOD;
        b->rot_idx = 0;
    } else {
        int64_t dt = t_sync - b->last_sync_t48;
        /* Slots occur every half-period (~400,000 ticks = 1/120 s) */
        double slots = floor(((double)dt / (0.5 * b->period_t48)) + 0.5);
        if (slots >= 1.0 && slots <= 120.0) {
            double slot_per = (double)dt / slots;
            if (fabs(slot_per - 0.5 * LR_LH1_NOMINAL_PERIOD) < 1500.0) {
                /* Low-pass track exact crystal period (full period = 2 * slot) */
                b->period_t48 = 0.98 * b->period_t48 + 0.02 * (2.0 * slot_per);
                b->rot_idx += (int64_t)slots;
            }
        } else if (dt > 5 * (int64_t)LR_LH1_TICK_HZ) {
            b->rot_idx += 10000;
            b->period_t48 = LR_LH1_NOMINAL_PERIOD;
        }
        b->last_sync_t48 = t_sync;
    }
    b->sync_count++;

    /* Feed OOTX data bit */
    if (lr_ootx_push_bit(&b->ootx, b->rot_idx, data)) {
        if (ootx_base_out) *ootx_base_out = bidx;
    }

    /* If not skipped, this base is actively sweeping `axis` during the next ~[1/12..5/12] period */
    if (!skip) {
        b->sweeping = true;
        b->active_axis = axis;
        b->sweep_sync_t48 = t_sync;
        tdm->sweeping_base = bidx;
        tdm->sweeping_axis = axis;
        tdm->sweeping_sync_t48 = t_sync;
        tdm->sweeping_period_t48 = b->period_t48;
    } else {
        b->sweeping = false;
    }
}

bool lr_lh1_feed_pulse(
    lr_lh1_tdm_t   *tdm,
    uint8_t         port,
    int64_t         start_t48,
    uint16_t        length_ticks,
    lr_angle_obs_t *out_obs,
    int            *ootx_base_out
) {
    if (ootx_base_out) *ootx_base_out = -1;
    if (port >= LR_MAX_SENSORS || length_ticks < 30u) return false;

    /* Flush any open sync cluster if time has moved past clustering window */
    if (tdm->cluster_open && (start_t48 - tdm->cluster_t48) > (int64_t)LR_LH1_SYNC_CLUSTER_DT) {
        flush_sync_cluster(tdm, ootx_base_out);
    }

    int32_t min_sync = 2700 + tdm->width_offset_ticks;
    int32_t max_sync = 6650 + tdm->width_offset_ticks;

    /* Case 1: Sync flash pulse */
    if ((int32_t)length_ticks >= min_sync && (int32_t)length_ticks <= max_sync) {
        if (!tdm->cluster_open) {
            tdm->cluster_open = true;
            tdm->cluster_t48 = start_t48;
            tdm->cluster_len_sum = length_ticks;
            tdm->cluster_count = 1;
            tdm->cluster_sensor_mask = (1u << port);
        } else {
            /* Keep earliest edge as flash start (matching SteamVR/NekoVR TDM) */
            if (start_t48 < tdm->cluster_t48) tdm->cluster_t48 = start_t48;
            tdm->cluster_len_sum += length_ticks;
            tdm->cluster_count++;
            tdm->cluster_sensor_mask |= (1u << port);
        }
        return false;
    }

    /* Reject overly long invalid pulses */
    if ((int32_t)length_ticks > max_sync) {
        return false;
    }

    /* Case 2: Sweep pulse (< min_sync) */
    int8_t sensor = tdm->port_to_sensor[port];
    if (sensor < 0 || tdm->sweeping_base < 0) return false;

    /* Midpoint of sweep pulse relative to active base sync start */
    double t_mid = (double)start_t48 + 0.5 * (double)length_ticks;
    double dt = t_mid - (double)tdm->sweeping_sync_t48;
    double per = tdm->sweeping_period_t48;

    /* Valid sweep window is [1/12 .. 5/12] of full rotor period (i.e. [30 deg .. 150 deg], center = 90 deg) */
    if (dt < (per / 12.0) || dt > (5.0 * per / 12.0)) {
        return false;
    }

    if (out_obs) {
        double rotor_angle = 2.0 * 3.14159265358979323846 * (dt / per);
        out_obs->t_sec   = t_mid / LR_LH1_TICK_HZ;
        out_obs->channel = (uint8_t)(LR_FIRST_LH1_SLOT + tdm->sweeping_base);
        out_obs->axis    = tdm->sweeping_axis;
        out_obs->sensor  = (uint8_t)sensor;
        out_obs->revs    = 0;
        /* Subtract pi/2 so straight-ahead (dt = period/4) maps to 0 rad, matching angle_lh1() */
        out_obs->angle   = (float)(rotor_angle - 1.57079632679489661923);
    }
    return true;
}
