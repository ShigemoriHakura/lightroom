#ifndef LIGHTROOM_LH1_TDM_H
#define LIGHTROOM_LH1_TDM_H

#include "lr_types.h"
#include "lr_ootx.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Lighthouse 1.0 TDM (Time Division Multiplexing) Optical Disambiguator.
 *
 * Processes raw photodiode pulses (sensor_port, start_ticks_48mhz, length_ticks):
 * - Classifies sync flashes (2700..6600 ticks @ 48MHz) vs sweep hits (<2700 ticks)
 * - Clusters simultaneous sync edges across sensors
 * - Separates Base 0 (Master A/B) and Base 1 (Slave B/C, ~400us offset)
 * - Decodes sync width -> (skip, ootx_bit, axis)
 * - Feeds OOTX bits into per-base lr_ootx_decoder_t
 * - Converts sweep pulses into calibrated AngleObs: angle = 2*pi*(t_mid - t_sync)/period - pi/2
 */

#define LR_LH1_TICK_HZ         48000000.0
#define LR_LH1_NOMINAL_PERIOD  800000.0    /* 1/60 s in 48 MHz ticks */
#define LR_LH1_HALF_PERIOD     400000.0    /* 1/120 s (one sync slot) */
#define LR_LH1_MAX_SYNC_GAP    24000u      /* 500 us max offset between master & slave sync */
#define LR_LH1_SYNC_CLUSTER_DT 400u        /* ~8.3 us cluster window for same flash across sensors */

typedef struct {
    bool              active;
    int64_t           last_sync_t48;
    double            period_t48;
    int64_t           rot_idx;
    uint8_t           active_axis;
    bool              sweeping;       /* true if !skip in current slot */
    int64_t           sweep_sync_t48;
    uint32_t          sync_count;
    lr_ootx_decoder_t ootx;
} lr_lh1_base_t;

typedef struct {
    /* Sync flash clustering accumulator */
    bool     cluster_open;
    int64_t  cluster_t48;
    uint32_t cluster_len_sum;
    uint16_t cluster_count;
    uint32_t cluster_sensor_mask;

    /* Slot state: tracks master/slave offset (~20000 ticks = 416.7 us) */
    int64_t  slot_master_t48;
    int      sweeping_base; /* -1 = none, 0 = base0, 1 = base1 */
    uint8_t  sweeping_axis;
    int64_t  sweeping_sync_t48;
    double   sweeping_period_t48;

    /* 48 MHz 32-bit -> 64-bit timestamp unwrapper */
    bool     has_time;
    uint32_t last_t32;
    int64_t  t64_high;

    int32_t  width_offset_ticks; /* ASIC width bias (TS4231 ~ 50..95 ticks) */
    lr_lh1_base_t base[LR_MAX_LH1_BASES];
    int8_t   port_to_sensor[LR_MAX_SENSORS];
} lr_lh1_tdm_t;

void lr_lh1_init(lr_lh1_tdm_t *tdm, const int8_t port_to_sensor[LR_MAX_SENSORS], int32_t width_offset_ticks);
void lr_lh1_reset(lr_lh1_tdm_t *tdm);

/* Unwrap 32-bit 48MHz timestamp to 64-bit monotonic ticks */
int64_t lr_lh1_unwrap_time(lr_lh1_tdm_t *tdm, uint32_t t32);

/*
 * Feed one raw optical pulse.
 * - If pulse is a sweep belonging to an active slot, writes `out_obs` and returns true.
 * - If an OOTX frame completes for base 0 or 1, sets `*ootx_base_out` (0 or 1), else -1.
 */
bool lr_lh1_feed_pulse(
    lr_lh1_tdm_t   *tdm,
    uint8_t         port,
    int64_t         start_t48,
    uint16_t        length_ticks,
    lr_angle_obs_t *out_obs,
    int            *ootx_base_out
);

#ifdef __cplusplus
}
#endif

#endif /* LIGHTROOM_LH1_TDM_H */
