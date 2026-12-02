#ifndef LIGHTROOM_LH2_SOB_H
#define LIGHTROOM_LH2_SOB_H

#include "lr_types.h"
#include "lr_ootx.h"

#ifdef __cplusplus
extern "C" {
#endif

#define LR_LH2_TICK96_HZ   96000000.0
#define LR_LH2_TICK48_HZ   48000000.0

typedef int (*lr_plane_hint_fn)(void *ctx, uint8_t channel, uint8_t sensor, float rotor_angle);

/* Compact LFSR position lookup cache for one active (channel, half):
 * 256 checkpoints spaced by 512 bits (256 * 512 = 131072 > 131071 full period).
 * Worst-case search = 512 steps (~10 us on 120 MHz Cortex-M4F), only 1 KB RAM per slot! */
#define LR_LFSR_STEP_SHIFT  9u
#define LR_LFSR_STEP_SIZE   (1u << LR_LFSR_STEP_SHIFT) /* 512 */
#define LR_LFSR_NUM_CKPTS   256u
#define LR_LFSR_CACHE_SLOTS 4u
#define LR_LH2_MIN_BITS_LOCKED 23  /* valid demod bits needed to match a locked channel */
#define LR_LH2_MIN_BITS_NEW    27  /* ... to match a channel not locked yet */  /* caches up to 2 simultaneous base stations x 2 OOTX halves */

typedef struct {
    uint8_t  channel;
    uint8_t  half;
    bool     valid;
    uint32_t last_use;
    uint32_t ckpt_state[LR_LFSR_NUM_CKPTS];
    uint16_t hash_head[256];
    uint16_t hash_next[LR_LFSR_NUM_CKPTS];
} lr_lfsr_cache_t;

typedef struct {
    bool              active;
    int64_t           last_sync96;
    double            period96;
    uint32_t          good;
    uint32_t          bad_streak;
    int64_t           rotation;
    int64_t           anchor_t96;
    int64_t           anchor_rev;
    int64_t           next_t96;
    int64_t           next_rev;
    uint32_t          sync_count;
    uint32_t          rejected_syncs;
    uint32_t          angle_count;
    lr_ootx_decoder_t ootx;
} lr_lh2_channel_t;

typedef struct {
    int8_t           port_to_sensor[LR_MAX_SENSORS];
    lr_lh2_channel_t ch[LR_MAX_LH2_CHANNELS];
    uint16_t         locked_channels;
    lr_lfsr_cache_t  lfsr_cache[LR_LFSR_CACHE_SLOTS];
    uint8_t          lfsr_cache_rr;    /* number of table builds */
    uint32_t         lfsr_use_clock;
} lr_lh2_sob_t;

uint32_t lr_lh2_nominal_period48(uint8_t channel);
uint32_t lr_lh2_poly17(uint8_t channel, uint8_t half);

void lr_lh2_init(lr_lh2_sob_t *sob, const int8_t port_to_sensor[LR_MAX_SENSORS]);
void lr_lh2_reset(lr_lh2_sob_t *sob);

bool lr_lh2_feed_sync(lr_lh2_sob_t *sob, int64_t t96, uint8_t channel, uint8_t ootx_bit, bool *ootx_decoded_out);
bool lr_lh2_feed_sweep(lr_lh2_sob_t *sob, int64_t t96, uint8_t channel, uint8_t port, lr_plane_hint_fn hint_fn, void *hint_ctx, lr_angle_obs_t *out_obs);

/* Verified MSB-first 17-bit LFSR matcher (matches live Tracker 3.0 iCE40 reg 0x38 & HID 0x27) */
bool lr_lh2_match_lfsr_bits(
    const lr_lh2_sob_t *sob,
    uint32_t            bits,
    uint32_t            valid_mask,
    uint8_t            *out_channel,
    uint8_t            *out_ootx_bit,
    uint32_t           *out_lfsr_state,
    uint8_t            *out_bit_offset
);

/* Resolve bit index [0..131070] of 17-bit LFSR state from initial seed 0x00001 (fast cached) */
int32_t lr_lh2_lfsr_bit_pos(lr_lh2_sob_t *sob, uint8_t channel, uint8_t half, uint32_t state17);

#ifdef __cplusplus
}
#endif

#endif /* LIGHTROOM_LH2_SOB_H */


