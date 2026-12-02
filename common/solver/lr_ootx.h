#ifndef LIGHTROOM_OOTX_H
#define LIGHTROOM_OOTX_H

#include "lr_reproject.h"
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint16_t      fw_version;
    uint32_t      id;
    lr_base_cal_t cal;
    int8_t        accel_dir[3];
    uint8_t       model;
    uint8_t       unlock;
    uint8_t       mode;
    uint8_t       faults;
    uint16_t      nonce;
    bool          valid;
} lr_ootx_info_t;

/* Compact fixed-RAM OOTX stream + preamble/bit-folding decoder (works for both LH1 33B & LH2 43B) */
#define LR_OOTX_MAX_PAYLOAD   48u
#define LR_OOTX_MAX_BITS      512u /* 17-bit preamble + 1 + 25*17 = 443 bits for LH2; 358 bits for LH1 */

typedef struct {
    /* Streaming preamble-locked decoder (zero-RAM overhead, instant when contiguous) */
    uint8_t  zero_run;
    bool     in_frame;
    uint16_t bit_pos;
    uint16_t payload_len;
    uint16_t total_bits;
    uint8_t  raw[LR_OOTX_MAX_PAYLOAD + 8u]; /* len(2) + payload(<=48, padded even) + crc32(4) */
    uint8_t  cur_byte;
    uint8_t  cur_bit;

    /* Folding majority-vote buffer (handles packet drops on radio/occlusion!) */
    int64_t  last_rot;
    int16_t  vote_lh2[443];   /* positive = 1, negative = 0, 0 = unseen (443 = LH2 43B frame period) */
    int16_t  vote_lh1[358];   /* 358 = 18 + 20*17 = LH1 33B frame period */
    uint32_t bits_seen;
    uint32_t frames_ok;
    uint32_t crc_fail;
    bool     decoded;
    bool     gen1;
    lr_ootx_info_t info;
} lr_ootx_decoder_t;

float    lr_half_to_float(uint16_t h);
uint32_t lr_crc32_ieee(const uint8_t *data, uint32_t len);
bool     lr_ootx_parse_payload(const uint8_t *p, uint32_t len, bool gen1, lr_ootx_info_t *out);

void     lr_ootx_init(lr_ootx_decoder_t *dec, bool gen1);
/* Push one OOTX bit at rotor revolution index `rot_idx`. Returns true when a valid frame decodes. */
bool     lr_ootx_push_bit(lr_ootx_decoder_t *dec, int64_t rot_idx, uint8_t bit);
uint8_t  lr_ootx_progress_pct(const lr_ootx_decoder_t *dec);

#ifdef __cplusplus
}
#endif

#endif /* LIGHTROOM_OOTX_H */
