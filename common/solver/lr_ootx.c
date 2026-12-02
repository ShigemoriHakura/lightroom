#include "lr_ootx.h"
#include <string.h>

float lr_half_to_float(uint16_t h) {
    float sign = (h & 0x8000u) ? -1.0f : 1.0f;
    int e = (int)((h >> 10) & 0x1Fu);
    float m = (float)(h & 0x03FFu);
    if (e == 0) {
        return sign * ldexpf(m, -24);
    }
    if (e == 31) {
        return (m == 0.0f) ? (sign * 1e30f) : 0.0f;
    }
    return sign * ldexpf(1.0f + m / 1024.0f, e - 15);
}

uint32_t lr_crc32_ieee(const uint8_t *data, uint32_t len) {
    uint32_t crc = 0xFFFFFFFFu;
    for (uint32_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int b = 0; b < 8; b++) {
            uint32_t mask = -(crc & 1u);
            crc = (crc >> 1) ^ (0xEDB88320u & mask);
        }
    }
    return ~crc;
}

static inline uint16_t rd_u16le(const uint8_t *p) {
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static inline uint32_t rd_u32le(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

bool lr_ootx_parse_payload(const uint8_t *p, uint32_t len, bool gen1, lr_ootx_info_t *out) {
    if (len < 33u || !out) return false;
    memset(out, 0, sizeof(*out));
    out->fw_version = rd_u16le(p + 0);
    out->id         = rd_u32le(p + 2);
    for (int a = 0; a < 2; a++) {
        out->cal.axis[a].phase     = lr_half_to_float(rd_u16le(p + 6 + 2 * a));
        out->cal.axis[a].tilt      = lr_half_to_float(rd_u16le(p + 10 + 2 * a));
        out->cal.axis[a].curve     = lr_half_to_float(rd_u16le(p + 16 + 2 * a));
        out->cal.axis[a].gib_phase = lr_half_to_float(rd_u16le(p + 23 + 2 * a));
        out->cal.axis[a].gib_mag   = lr_half_to_float(rd_u16le(p + 27 + 2 * a));
        out->cal.axis[a].gen1      = gen1;
    }
    out->unlock = p[14];
    out->model  = p[15];
    for (int i = 0; i < 3; i++) {
        out->accel_dir[i] = (int8_t)p[20 + i];
    }
    out->mode   = p[31];
    out->faults = p[32];
    if (len >= 41u) {
        for (int a = 0; a < 2; a++) {
            out->cal.axis[a].ogee_phase = lr_half_to_float(rd_u16le(p + 33 + 2 * a));
            out->cal.axis[a].ogee_mag   = lr_half_to_float(rd_u16le(p + 37 + 2 * a));
        }
    }
    if (len >= 43u) {
        out->nonce = rd_u16le(p + 41);
    }
    out->valid = true;
    return true;
}

void lr_ootx_init(lr_ootx_decoder_t *dec, bool gen1) {
    memset(dec, 0, sizeof(*dec));
    dec->gen1 = gen1;
    dec->last_rot = -1;
}

static bool try_decode_folded(lr_ootx_decoder_t *dec, const int16_t *votes, int period, int expected_len) {
    /* Need all positions seen */
    for (int i = 0; i < period; i++) {
        if (votes[i] == 0) return false;
    }
    /* Find preamble: 17 zeros followed by a 1 (wrapping around period) */
    for (int start = 0; start < period; start++) {
        bool ok = true;
        for (int k = 0; k < 17; k++) {
            if (votes[(start + k) % period] > 0) { ok = false; break; }
        }
        if (!ok) continue;
        if (votes[(start + 17) % period] < 0) continue;

        /* Unpack 17-bit stuffed words: 16 data bits + 1 sync bit (1) */
        int pos = (start + 18) % period;
        int nwords = (period - 18) / 17;
        uint8_t buf[LR_OOTX_MAX_PAYLOAD + 8u];
        if (nwords * 2 > (int)sizeof(buf)) continue;
        bool stuff_ok = true;
        for (int w = 0; w < nwords; w++) {
            uint8_t b0 = 0, b1 = 0;
            for (int k = 0; k < 8; k++) {
                b0 = (uint8_t)((b0 << 1) | (votes[pos] > 0 ? 1u : 0u));
                pos = (pos + 1) % period;
            }
            for (int k = 0; k < 8; k++) {
                b1 = (uint8_t)((b1 << 1) | (votes[pos] > 0 ? 1u : 0u));
                pos = (pos + 1) % period;
            }
            if (votes[pos] < 0) { stuff_ok = false; break; } /* stuffing bit must be 1 */
            pos = (pos + 1) % period;
            buf[2 * w]     = b0;
            buf[2 * w + 1] = b1;
        }
        if (!stuff_ok) continue;
        uint16_t plen = rd_u16le(buf);
        if (plen != (uint16_t)expected_len) continue;
        uint16_t padded = (uint16_t)((plen + 1u) & ~1u);
        uint32_t got_crc = rd_u32le(buf + 2 + padded);
        uint32_t exp_crc = lr_crc32_ieee(buf + 2, plen);
        if (got_crc == exp_crc) {
            if (lr_ootx_parse_payload(buf + 2, plen, dec->gen1, &dec->info)) {
                dec->decoded = true;
                dec->frames_ok++;
                return true;
            }
        } else {
            dec->crc_fail++;
        }
    }
    return false;
}

bool lr_ootx_push_bit(lr_ootx_decoder_t *dec, int64_t rot_idx, uint8_t bit) {
    bit &= 1u;
    dec->bits_seen++;

    /* 1. Update folded majority-vote tables (tolerates gaps/lost syncs) */
    if (rot_idx >= 0) {
        int idx2 = (int)(rot_idx % 443);
        int idx1 = (int)(rot_idx % 358);
        int16_t delta = bit ? 1 : -1;
        if (dec->vote_lh2[idx2] > -30000 && dec->vote_lh2[idx2] < 30000) dec->vote_lh2[idx2] += delta;
        if (dec->vote_lh1[idx1] > -30000 && dec->vote_lh1[idx1] < 30000) dec->vote_lh1[idx1] += delta;
    }

    /* 2. Streaming contiguous decoder */
    if (dec->last_rot >= 0 && rot_idx != dec->last_rot + 1) {
        dec->in_frame = false;
        dec->zero_run = 0;
    }
    dec->last_rot = rot_idx;

    if (!dec->in_frame) {
        if (bit == 0) {
            if (dec->zero_run < 255u) dec->zero_run++;
        } else {
            if (dec->zero_run >= 17u) {
                dec->in_frame = true;
                dec->bit_pos = 0;
                dec->payload_len = 0;
                dec->total_bits = 17u; /* first 16-bit length word + 1 stuff bit */
            }
            dec->zero_run = 0;
        }
    } else {
        uint16_t word_bit = dec->bit_pos % 17u;
        uint16_t word_idx = dec->bit_pos / 17u;
        if (word_bit == 16u) {
            if (bit != 1u) {
                /* Stuffing bit violation -> abort frame */
                dec->in_frame = false;
                dec->zero_run = 1;
            } else {
                if (word_idx == 0u) {
                    dec->payload_len = rd_u16le(dec->raw);
                    if (dec->payload_len < 33u || dec->payload_len > LR_OOTX_MAX_PAYLOAD) {
                        dec->in_frame = false;
                    } else {
                        uint16_t padded_words = (uint16_t)(((dec->payload_len + 1u) / 2u) + 3u); /* len + payload + 2 crc words */
                        dec->total_bits = (uint16_t)(padded_words * 17u);
                    }
                }
                dec->bit_pos++;
                if (dec->in_frame && dec->bit_pos >= dec->total_bits) {
                    uint16_t padded = (uint16_t)((dec->payload_len + 1u) & ~1u);
                    uint32_t got_crc = rd_u32le(dec->raw + 2 + padded);
                    uint32_t exp_crc = lr_crc32_ieee(dec->raw + 2, dec->payload_len);
                    dec->in_frame = false;
                    if (got_crc == exp_crc) {
                        if (lr_ootx_parse_payload(dec->raw + 2, dec->payload_len, dec->gen1, &dec->info)) {
                            dec->decoded = true;
                            dec->frames_ok++;
                            return true;
                        }
                    } else {
                        dec->crc_fail++;
                    }
                }
            }
        } else {
            uint16_t byte_idx = (uint16_t)(word_idx * 2u + (word_bit >= 8u ? 1u : 0u));
            uint8_t  bit_in_byte = (uint8_t)(7u - (word_bit & 7u));
            if (byte_idx < sizeof(dec->raw)) {
                if (bit_in_byte == 7u) dec->raw[byte_idx] = 0;
                if (bit) dec->raw[byte_idx] |= (uint8_t)(1u << bit_in_byte);
            }
            dec->bit_pos++;
        }
    }

    /* 3. Periodically try folded decode (every 16 bits once enough bits collected) */
    if (!dec->decoded && (dec->bits_seen & 15u) == 0u) {
        if (!dec->gen1 && dec->bits_seen >= 443u) {
            if (try_decode_folded(dec, dec->vote_lh2, 443, 43)) return true;
            if (try_decode_folded(dec, dec->vote_lh1, 358, 33)) return true;
        } else if (dec->gen1 && dec->bits_seen >= 358u) {
            if (try_decode_folded(dec, dec->vote_lh1, 358, 33)) return true;
        }
    }
    return false;
}

uint8_t lr_ootx_progress_pct(const lr_ootx_decoder_t *dec) {
    if (dec->decoded) return 100u;
    int period = dec->gen1 ? 358 : 443;
    const int16_t *v = dec->gen1 ? dec->vote_lh1 : dec->vote_lh2;
    int seen = 0;
    for (int i = 0; i < period; i++) {
        if (v[i] != 0) seen++;
    }
    return (uint8_t)((seen * 100) / period);
}
