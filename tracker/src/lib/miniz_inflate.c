/*
 * Compact zero-malloc RFC1950 (zlib) + RFC1951 (DEFLATE) streaming inflater
 * for ATSAMG55 (inflates ice40_image @ 0x00444000 and stored_conf @ 0x0047C000).
 * Uses a static 32 KB sliding window buffer in SRAM (only active during boot/config load).
 */
#include "hal.h"
#include <string.h>

#define WIN_SIZE 32768u
#define WIN_MASK (WIN_SIZE - 1u)

typedef struct {
    const uint8_t *src;
    size_t         src_len;
    size_t         pos;
    uint32_t       bitbuf;
    int            bitcnt;
    zlib_out_cb    cb;
    void          *ctx;
    size_t         total_out;
    uint8_t       *win;
    uint32_t       wpos;
} inf_t;

typedef struct {
    uint16_t count[16];
    uint16_t sym[288];
} huff_t;

static uint8_t g_inflate_window[WIN_SIZE];

static bool need_bits(inf_t *s, int n) {
    while (s->bitcnt < n) {
        if (s->pos >= s->src_len) return false;
        s->bitbuf |= ((uint32_t)s->src[s->pos++]) << s->bitcnt;
        s->bitcnt += 8;
    }
    return true;
}

static uint32_t read_bits(inf_t *s, int n) {
    if (!need_bits(s, n)) return 0;
    uint32_t v = s->bitbuf & ((1u << n) - 1u);
    s->bitbuf >>= n;
    s->bitcnt -= n;
    return v;
}

static void emit_byte(inf_t *s, uint8_t b) {
    s->win[s->wpos & WIN_MASK] = b;
    s->wpos++;
    s->total_out++;
    if ((s->wpos & 255u) == 0u && s->cb) {
        uint32_t start = (s->wpos - 256u) & WIN_MASK;
        s->cb(&s->win[start], 256u, s->ctx);
    }
}

static void flush_out(inf_t *s) {
    uint32_t rem = s->wpos & 255u;
    if (rem > 0u && s->cb) {
        uint32_t start = (s->wpos - rem) & WIN_MASK;
        s->cb(&s->win[start], rem, s->ctx);
    }
}

static bool build_huff(huff_t *h, const uint8_t *lens, int num) {
    memset(h->count, 0, sizeof(h->count));
    for (int i = 0; i < num; i++) {
        if (lens[i] > 15u) return false;
        h->count[lens[i]]++;
    }
    h->count[0] = 0;
    uint16_t offs[16];
    uint16_t sum = 0;
    for (int i = 1; i < 16; i++) {
        offs[i] = sum;
        sum = (uint16_t)(sum + h->count[i]);
    }
    for (int i = 0; i < num; i++) {
        if (lens[i] != 0u) {
            h->sym[offs[lens[i]]++] = (uint16_t)i;
        }
    }
    return true;
}

static int decode_sym(inf_t *s, const huff_t *h) {
    int code = 0, first = 0, index = 0;
    for (int len = 1; len <= 15; len++) {
        code |= (int)read_bits(s, 1);
        int cnt = h->count[len];
        if (code - cnt < first) {
            return (int)h->sym[index + (code - first)];
        }
        index += cnt;
        first = (first + cnt) << 1;
        code <<= 1;
    }
    return -1;
}

static bool inflate_codes(inf_t *s, const huff_t *lt, const huff_t *dt) {
    static const uint16_t len_base[29] = {
        3,4,5,6,7,8,9,10,11,13,15,17,19,23,27,31,35,43,51,59,67,83,99,115,131,163,195,227,258
    };
    static const uint8_t len_ext[29] = {
        0,0,0,0,0,0,0,0,1,1,1,1,2,2,2,2,3,3,3,3,4,4,4,4,5,5,5,5,0
    };
    static const uint16_t dist_base[30] = {
        1,2,3,4,5,7,9,13,17,25,33,49,65,97,129,193,257,385,513,769,
        1025,1537,2049,3073,4097,6145,8193,12289,16385,24577
    };
    static const uint8_t dist_ext[30] = {
        0,0,0,0,1,1,2,2,3,3,4,4,5,5,6,6,7,7,8,8,9,9,10,10,11,11,12,12,13,13
    };

    for (;;) {
        int sym = decode_sym(s, lt);
        if (sym < 0) return false;
        if (sym < 256) {
            emit_byte(s, (uint8_t)sym);
        } else if (sym == 256) {
            return true;
        } else {
            int li = sym - 257;
            if (li >= 29) return false;
            uint32_t length = len_base[li] + read_bits(s, len_ext[li]);
            int di = decode_sym(s, dt);
            if (di < 0 || di >= 30) return false;
            uint32_t dist = dist_base[di] + read_bits(s, dist_ext[di]);
            if (dist == 0u || dist > WIN_SIZE) return false;
            for (uint32_t i = 0; i < length; i++) {
                uint8_t b = s->win[(s->wpos - dist) & WIN_MASK];
                emit_byte(s, b);
            }
        }
    }
}

bool lr_zlib_inflate_stream(const uint8_t *src, size_t src_len, zlib_out_cb cb, void *ctx, size_t *out_total) {
    if (!src || src_len < 6u) return false;
    /* Verify RFC1950 zlib header (CMF=0x78 deflate, check FCHECK) */
    uint8_t cmf = src[0], flg = src[1];
    if ((cmf & 0x0Fu) != 8u) return false;
    if ((((uint16_t)cmf << 8) | flg) % 31u != 0u) return false;

    inf_t s;
    memset(&s, 0, sizeof(s));
    s.src = src + 2u;
    s.src_len = src_len - 2u;
    s.cb = cb;
    s.ctx = ctx;
    s.win = g_inflate_window;

    static const uint8_t cl_order[19] = {16,17,18,0,8,7,9,6,10,5,11,4,12,3,13,2,14,1,15};
    huff_t lt, dt, ct;
    uint8_t lens[320];

    uint32_t bfinal = 0;
    do {
        bfinal = read_bits(&s, 1);
        uint32_t btype = read_bits(&s, 2);
        if (btype == 0u) {
            /* Stored uncompressed block */
            s.bitbuf = 0; s.bitcnt = 0;
            if (s.pos + 4u > s.src_len) return false;
            uint16_t len  = (uint16_t)s.src[s.pos] | ((uint16_t)s.src[s.pos+1] << 8);
            uint16_t nlen = (uint16_t)s.src[s.pos+2] | ((uint16_t)s.src[s.pos+3] << 8);
            s.pos += 4u;
            if ((uint16_t)(len ^ 0xFFFFu) != nlen || s.pos + len > s.src_len) return false;
            for (uint16_t i = 0; i < len; i++) emit_byte(&s, s.src[s.pos++]);
        } else if (btype == 1u) {
            /* Fixed Huffman */
            for (int i = 0; i <= 143; i++) lens[i] = 8;
            for (int i = 144; i <= 255; i++) lens[i] = 9;
            for (int i = 256; i <= 279; i++) lens[i] = 7;
            for (int i = 280; i <= 287; i++) lens[i] = 8;
            build_huff(&lt, lens, 288);
            for (int i = 0; i < 32; i++) lens[i] = 5;
            build_huff(&dt, lens, 32);
            if (!inflate_codes(&s, &lt, &dt)) return false;
        } else if (btype == 2u) {
            /* Dynamic Huffman */
            int hlit  = (int)read_bits(&s, 5) + 257;
            int hdist = (int)read_bits(&s, 5) + 1;
            int hclen = (int)read_bits(&s, 4) + 4;
            if (hlit > 286 || hdist > 30) return false;
            uint8_t clens[19];
            memset(clens, 0, sizeof(clens));
            for (int i = 0; i < hclen; i++) clens[cl_order[i]] = (uint8_t)read_bits(&s, 3);
            if (!build_huff(&ct, clens, 19)) return false;

            int idx = 0;
            while (idx < hlit + hdist) {
                int sym = decode_sym(&s, &ct);
                if (sym < 0) return false;
                if (sym < 16) {
                    lens[idx++] = (uint8_t)sym;
                } else if (sym == 16) {
                    if (idx == 0) return false;
                    int rep = (int)read_bits(&s, 2) + 3;
                    uint8_t prev = lens[idx - 1];
                    while (rep-- && idx < hlit + hdist) lens[idx++] = prev;
                } else if (sym == 17) {
                    int rep = (int)read_bits(&s, 3) + 3;
                    while (rep-- && idx < hlit + hdist) lens[idx++] = 0;
                } else if (sym == 18) {
                    int rep = (int)read_bits(&s, 7) + 11;
                    while (rep-- && idx < hlit + hdist) lens[idx++] = 0;
                } else {
                    return false;
                }
            }
            if (!build_huff(&lt, lens, hlit)) return false;
            if (!build_huff(&dt, lens + hlit, hdist)) return false;
            if (!inflate_codes(&s, &lt, &dt)) return false;
        } else {
            return false;
        }
    } while (!bfinal);

    flush_out(&s);
    if (out_total) *out_total = s.total_out;
    return true;
}
