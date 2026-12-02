#include "lr_lh2_sob.h"
#include <string.h>
#include <math.h>

static const uint32_t k_nominal_period48[16] = {
    959000u, 957000u, 953000u, 949000u,
    947000u, 943000u, 941000u, 939000u,
    937000u, 929000u, 919000u, 911000u,
    907000u, 901000u, 893000u, 887000u
};

/* Exact Valve 17-bit LH2.0 LFSR feedback polynomials (verified on live Tracker 3.0 + LH2 base!) */
static const uint32_t k_lh2_polys[16][2] = {
    {0x0001D258u, 0x00017E04u}, /* ch  0 (Mode 1) */
    {0x0001FF6Bu, 0x00013F67u}, /* ch  1 (Mode 2) */
    {0x0001B9EEu, 0x000198D1u}, /* ch  2 (Mode 3) */
    {0x000178C7u, 0x00018A55u}, /* ch  3 (Mode 4) */
    {0x00015777u, 0x0001D911u}, /* ch  4 (Mode 5) */
    {0x00015769u, 0x0001991Fu}, /* ch  5 (Mode 6) */
    {0x00012BD0u, 0x0001CF73u}, /* ch  6 (Mode 7) */
    {0x0001365Du, 0x000197F5u}, /* ch  7 (Mode 8) */
    {0x000194A0u, 0x0001B279u}, /* ch  8 (Mode 9) */
    {0x00013A34u, 0x0001AE41u}, /* ch  9 (Mode 10) */
    {0x000180D4u, 0x00017891u}, /* ch 10 (Mode 11) */
    {0x00012E64u, 0x00017C72u}, /* ch 11 (Mode 12) */
    {0x00019C6Du, 0x00013F32u}, /* ch 12 (Mode 13) */
    {0x0001AE14u, 0x00014E76u}, /* ch 13 (Mode 14) */
    {0x00013C97u, 0x000130CBu}, /* ch 14 (Mode 15) */
    {0x00013750u, 0x0001CB8Du}  /* ch 15 (Mode 16) */
};

uint32_t lr_lh2_nominal_period48(uint8_t channel) {
    return (channel < 16u) ? k_nominal_period48[channel] : 0u;
}

uint32_t lr_lh2_poly17(uint8_t channel, uint8_t half) {
    return (channel < 16u) ? k_lh2_polys[channel][half & 1u] : 0u;
}

static inline uint32_t parity32(uint32_t v) {
    v ^= v >> 16;
    v ^= v >> 8;
    v ^= v >> 4;
    v &= 0xFu;
    return (0x6996u >> v) & 1u;
}

static inline uint32_t lfsr_step_fwd(uint32_t cur, uint32_t poly) {
    uint32_t fb = parity32(cur & poly);
    return ((cur << 1) & 0x1FFFFu) | fb;
}

/* Reverse 1 step of MSB-first left-shift LFSR:
 * Given next = ((cur << 1) & 0x1FFFF) | fb, where fb = parity(cur & poly) and bit 16 of poly is always 1:
 * low 16 bits of cur = next >> 1; bit 16 of cur = (next & 1) ^ parity((next >> 1) & poly) */
static inline uint32_t lfsr_step_rev(uint32_t next, uint32_t poly) {
    uint32_t low16 = next >> 1;
    uint32_t bit16 = (next & 1u) ^ parity32(low16 & poly);
    return low16 | (bit16 << 16);
}

void lr_lh2_init(lr_lh2_sob_t *sob, const int8_t port_to_sensor[LR_MAX_SENSORS]) {
    memset(sob, 0, sizeof(*sob));
    memcpy(sob->port_to_sensor, port_to_sensor, LR_MAX_SENSORS);
    for (int ch = 0; ch < (int)LR_MAX_LH2_CHANNELS; ch++) {
        lr_ootx_init(&sob->ch[ch].ootx, false);
    }
}

void lr_lh2_reset(lr_lh2_sob_t *sob) {
    for (int ch = 0; ch < (int)LR_MAX_LH2_CHANNELS; ch++) {
        int64_t next_rot = sob->ch[ch].rotation + 100000;
        lr_ootx_decoder_t saved_ootx = sob->ch[ch].ootx;
        memset(&sob->ch[ch], 0, sizeof(sob->ch[ch]));
        sob->ch[ch].rotation = next_rot;
        sob->ch[ch].ootx = saved_ootx;
    }
    sob->locked_channels = 0;
}

static void restart_channel(lr_lh2_channel_t *c, int64_t t96, double nominal96, int64_t jump) {
    c->active      = true;
    c->last_sync96 = t96;
    c->period96    = nominal96;
    c->good        = 0;
    c->bad_streak  = 0;
    c->rotation   += jump;
    c->anchor_t96  = t96;
    c->next_t96    = t96;
    c->anchor_rev  = c->rotation;
    c->next_rev    = c->rotation;
    c->sync_count++;
}

bool lr_lh2_feed_sync(lr_lh2_sob_t *sob, int64_t t96, uint8_t channel, uint8_t ootx_bit, bool *ootx_decoded_out) {
    if (ootx_decoded_out) *ootx_decoded_out = false;
    if (channel >= LR_MAX_LH2_CHANNELS) return false;

    lr_lh2_channel_t *c = &sob->ch[channel];
    double nominal96 = 2.0 * (double)k_nominal_period48[channel];

    if (!c->active) {
        restart_channel(c, t96, nominal96, 1);
        sob->locked_channels |= (uint16_t)(1u << channel);
        if (lr_ootx_push_bit(&c->ootx, c->rotation, ootx_bit) && ootx_decoded_out) *ootx_decoded_out = true;
        return true;
    }

    int64_t dt = t96 - c->last_sync96;
    if (dt < (int64_t)(0.5 * c->period96)) {
        c->rejected_syncs++;
        return false;
    }

    double ref = (c->good >= 5u) ? c->period96 : nominal96;
    double n = floor(((double)dt / ref) + 0.5);
    if (n > 20000.0) {
        restart_channel(c, t96, nominal96, 1000000);
        if (lr_ootx_push_bit(&c->ootx, c->rotation, ootx_bit) && ootx_decoded_out) *ootx_decoded_out = true;
        return true;
    }
    if (n < 1.0) n = 1.0;

    double per = (double)dt / n;
    double tol = (c->good >= 5u) ? (300e-6 * nominal96) : (1500e-6 * nominal96);
    if (fabs(per - ref) > tol) {
        c->rejected_syncs++;
        c->bad_streak++;
        if (c->bad_streak > 20u) {
            restart_channel(c, t96, nominal96, (int64_t)n + 1000);
            if (lr_ootx_push_bit(&c->ootx, c->rotation, ootx_bit) && ootx_decoded_out) *ootx_decoded_out = true;
            return true;
        }
        return false;
    }

    c->bad_streak = 0;
    c->good++;
    c->rotation += (int64_t)n;
    c->last_sync96 = t96;
    if (c->rotation > c->anchor_rev) {
        c->period96 = (double)(t96 - c->anchor_t96) / (double)(c->rotation - c->anchor_rev);
    }
    if (c->rotation - c->next_rev >= 1500) {
        if (c->next_rev != c->anchor_rev) {
            c->anchor_t96 = c->next_t96;
            c->anchor_rev = c->next_rev;
        }
        c->next_t96 = t96;
        c->next_rev = c->rotation;
    }
    c->sync_count++;
    sob->locked_channels |= (uint16_t)(1u << channel);
    if (lr_ootx_push_bit(&c->ootx, c->rotation, ootx_bit) && ootx_decoded_out) *ootx_decoded_out = true;
    return true;
}

bool lr_lh2_feed_sweep(lr_lh2_sob_t *sob, int64_t t96, uint8_t channel, uint8_t port, lr_plane_hint_fn hint_fn, void *hint_ctx, lr_angle_obs_t *out_obs) {
    if (channel >= LR_MAX_LH2_CHANNELS || port >= LR_MAX_SENSORS) return false;
    int8_t sensor = sob->port_to_sensor[port];
    if (sensor < 0) return false;

    lr_lh2_channel_t *c = &sob->ch[channel];
    if (!c->active) return false;

    double dt = (double)(t96 - c->last_sync96);
    double k = floor(dt / c->period96);
    double max_bridge = (c->good >= 30u) ? 250.0 : ((c->good >= 3u) ? 25.0 : 3.0);
    if (k < -3.0 || k > max_bridge) return false;

    double rotor_angle = 2.0 * 3.14159265358979323846 * (dt - k * c->period96) / c->period96;
    int plane = (rotor_angle > 3.14159265358979323846) ? 1 : 0;

    if (fabs(rotor_angle - 3.14159265358979323846) < 0.05 * 3.14159265358979323846) {
        if (!hint_fn) return false;
        int hinted = hint_fn(hint_ctx, channel, (uint8_t)sensor, (float)rotor_angle);
        if (hinted != 0 && hinted != 1) return false;
        plane = hinted;
    }

    if (out_obs) {
        out_obs->t_sec   = (double)t96 / LR_LH2_TICK96_HZ;
        out_obs->channel = channel;
        out_obs->axis    = (uint8_t)plane;
        out_obs->sensor  = (uint8_t)sensor;
        out_obs->revs    = (k > 0.0) ? (uint8_t)(k > 255.0 ? 255 : (int)k) : 0u;
        out_obs->angle   = (float)(rotor_angle - (double)(2 + 2 * plane) * (3.14159265358979323846 / 3.0));
    }
    c->angle_count++;
    return true;
}

bool lr_lh2_match_lfsr_bits(
    const lr_lh2_sob_t *sob,
    uint32_t            bits,
    uint32_t            valid_mask,
    uint8_t            *out_channel,
    uint8_t            *out_ootx_bit,
    uint32_t           *out_lfsr_state,
    uint8_t            *out_bit_offset
) {
    /* Chronological MSB-first scan (bit 31 = oldest, bit 0 = newest) */
    int best_s = 0, best_l = 0, cs = 0, cl = 0;
    for (int i = 0; i < 32; i++) {
        if ((valid_mask >> (31 - i)) & 1u) {
            if (cl == 0) cs = i;
            cl++;
            if (cl > best_l) { best_l = cl; best_s = cs; }
        } else {
            cl = 0;
        }
    }
    /* 17 bits give the LFSR state, the rest are check bits. A locked channel (2 polynomials,
     * timing-checked afterwards) accepts 6 check bits; claiming a new channel out of 32
     * polynomials needs 10 (random-match rate 32 / 2^10 = 3 % instead of ~50 % with 6). */
    if (best_l < LR_LH2_MIN_BITS_LOCKED) return false;

    uint32_t st17 = (bits >> (32 - best_s - 17)) & 0x1FFFFu;
    if (st17 == 0u) return false;

    uint16_t locked = sob ? sob->locked_channels : 0u;
    for (int pass = 0; pass < 2; pass++) {
        for (int ch = 0; ch < 16; ch++) {
            bool is_locked = ((locked >> ch) & 1u) != 0u;
            if ((pass == 0 && !is_locked) || (pass == 1 && is_locked)) continue;
            if (!is_locked && best_l < LR_LH2_MIN_BITS_NEW) continue;
            for (int half = 0; half < 2; half++) {
                uint32_t poly = k_lh2_polys[ch][half];
                uint32_t cur = st17;
                bool ok = true;
                for (int k = 17; k < best_l; k++) {
                    uint32_t fb = parity32(cur & poly);
                    uint32_t got = (bits >> (31 - (best_s + k))) & 1u;
                    if (fb != got) { ok = false; break; }
                    cur = ((cur << 1) & 0x1FFFFu) | fb;
                }
                if (ok) {
                    if (out_channel)    *out_channel    = (uint8_t)ch;
                    if (out_ootx_bit)   *out_ootx_bit   = (uint8_t)half;
                    if (out_lfsr_state) *out_lfsr_state = st17;
                    if (out_bit_offset) *out_bit_offset = (uint8_t)best_s;
                    return true;
                }
            }
        }
    }
    return false;
}

static lr_lfsr_cache_t *get_or_build_cache(lr_lh2_sob_t *sob, uint8_t channel, uint8_t half) {
    sob->lfsr_use_clock++;
    for (uint32_t i = 0; i < LR_LFSR_CACHE_SLOTS; i++) {
        if (sob->lfsr_cache[i].valid && sob->lfsr_cache[i].channel == channel && sob->lfsr_cache[i].half == half) {
            sob->lfsr_cache[i].last_use = sob->lfsr_use_clock;
            return &sob->lfsr_cache[i];
        }
    }
    /* Rebuilding a table costs 131071 LFSR steps (~10-30 ms on the M4F): evict an empty slot,
     * else the least recently used one of an unlocked channel, else the LRU slot. */
    lr_lfsr_cache_t *c = NULL;
    for (int pass = 0; pass < 3 && !c; pass++) {
        for (uint32_t i = 0; i < LR_LFSR_CACHE_SLOTS; i++) {
            lr_lfsr_cache_t *k = &sob->lfsr_cache[i];
            bool locked = k->valid && ((sob->locked_channels >> k->channel) & 1u);
            if (pass == 0 && k->valid) continue;
            if (pass == 1 && locked) continue;
            if (!c || k->last_use < c->last_use) c = k;
        }
    }
    sob->lfsr_cache_rr++;
    c->last_use = sob->lfsr_use_clock;
    c->channel = channel;
    c->half    = half;
    uint32_t poly = k_lh2_polys[channel][half & 1u];
    for (uint32_t b = 0; b < 256u; b++) c->hash_head[b] = 0xFFFFu;
    uint32_t cur = 1u; /* Valve LH2 initial LFSR seed = 0x00001 */
    for (uint32_t i = 0; i < LR_LFSR_NUM_CKPTS; i++) {
        c->ckpt_state[i] = cur;
        uint8_t h = (uint8_t)((cur ^ (cur >> 8)) & 0xFFu);
        c->hash_next[i] = c->hash_head[h];
        c->hash_head[h] = (uint16_t)i;
        for (uint32_t s = 0; s < LR_LFSR_STEP_SIZE; s++) {
            cur = lfsr_step_fwd(cur, poly);
        }
    }
    c->valid = true;
    return c;
}

int32_t lr_lh2_lfsr_bit_pos(lr_lh2_sob_t *sob, uint8_t channel, uint8_t half, uint32_t state17) {
    if (!sob || channel >= 16u || state17 == 0u || state17 > 0x1FFFFu) return -1;
    lr_lfsr_cache_t *c = get_or_build_cache(sob, channel, half & 1u);
    uint32_t poly = k_lh2_polys[channel][half & 1u];

    uint32_t cur = state17;
    for (uint32_t step = 0; step < LR_LFSR_STEP_SIZE; step++) {
        uint8_t h = (uint8_t)((cur ^ (cur >> 8)) & 0xFFu);
        uint16_t idx = c->hash_head[h];
        while (idx != 0xFFFFu) {
            if (c->ckpt_state[idx] == cur) {
                int32_t pos = (int32_t)((((uint32_t)idx) << LR_LFSR_STEP_SHIFT) + step);
                if (pos >= 131071) pos -= 131071;
                return pos;
            }
            idx = c->hash_next[idx];
        }
        cur = lfsr_step_rev(cur, poly);
    }
    return -1;
}

