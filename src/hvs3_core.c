/* HVS3 card core, see hvs3_core.h. Portable C, used by VideoCore.card and by
 * the host tests. No reads of the HVS SRAM anywhere (C8). */
#include "hvs3_core.h"

#define CTL_END        0x80000000u
#define CTL_VALID      (1u << 30)
#define CTL_WORDS(n)   (((n) & 0x3fu) << 24)
#define CTL_UNITY      (1u << 4)
#define CTL_FMT_RGBA8888 7u
#define CTL_FMT_YUV420_3P 8u
#define CTL_ALLOWED    ((3u << 13) | (1u << 15) | (1u << 16) | (1u << 19))
#define POS2_ALLOWED   (0xf0000000u)          /* alpha mode, premult, mix */
#define BUS_ALIAS      0xc0000000u
#define BUS_LIMIT      0x3e000000u            /* below the VC peripherals */

void hvs3_init(HVS3Core *c, const HVS3CoreIO *io, uint32_t out_w, uint32_t out_h)
{
    uint32_t i;
    unsigned char *p = (unsigned char *)c;
    for (i = 0; i < sizeof(*c); ++i) p[i] = 0;
    c->io.ctx = io->ctx; c->io.write = io->write; c->io.buddy_free = io->buddy_free;  /* no memcpy in the card */
    c->io.kernel = io->kernel;
    c->out_w = out_w; c->out_h = out_h;
}

/* pw: bytes of one row */
static uint32_t check_mem(uint32_t bus, uint32_t pitch, uint32_t pw, uint32_t ph)
{
    uint32_t addr = bus & 0x3fffffffu;
    if ((bus & 0xc0000000u) != BUS_ALIAS || (addr & 3u) || addr >= BUS_LIMIT) return 4;
    if (!pitch || (pitch & 3u) || pitch > 0xffffu || pitch < pw) return 5;
    if ((uint64_t)addr + (uint64_t)pitch * (ph - 1u) + pw > BUS_LIMIT) return 6;
    return 0;
}
static uint32_t check_memory(uint32_t bus, uint32_t pitch, uint32_t pw, uint32_t ph) { return check_mem(bus, pitch, 4u * pw, ph); }

static uint32_t check_record(const HVS3Core *c, const uint32_t *w)
{
    uint32_t x = w[1] & 0xfffu, y = (w[1] >> 12) & 0xfffu;
    uint32_t pw = w[2] & 0xffffu, ph = (w[2] >> 16) & 0xfffu;
    if ((w[0] & ~CTL_ALLOWED) != (CTL_VALID | CTL_WORDS(7) | CTL_UNITY | CTL_FMT_RGBA8888)) return 1;
    if (w[2] & 0x0000f000u) return 2;                 /* width is 12 bits */
    if ((w[2] & ~POS2_ALLOWED & ~0x0fff0fffu) != 0) return 2;
    if (!pw || !ph || x + pw > c->out_w || y + ph > c->out_h) return 3;
    return check_memory(w[4], w[6], pw, ph);
}

/* B7 scaled record (16 words), see hvs3_iface.h */
static uint32_t check_scaled(const HVS3Core *c, const uint32_t *w, uint32_t *lbm)
{
    uint32_t x = w[1] & 0xfffu, y = (w[1] >> 12) & 0xfffu;
    uint32_t dw = w[2] & 0xffffu, dh = w[2] >> 16;
    uint32_t sw = w[3] & 0xffffu, sh = (w[3] >> 16) & 0xfffu;
    if ((w[0] & ~(3u << 13)) != (CTL_VALID | CTL_WORDS(HVS3_SCALED_WORDS) | CTL_FMT_RGBA8888)) return 1;
    if ((w[3] & 0x0000f000u) || (w[3] & ~POS2_ALLOWED & ~0x0fff0fffu)) return 2;
    if (!dw || !dh || x + dw > c->out_w || y + dh > c->out_h) return 3;
    if (!sw || !sh || sw > 4096u) return 3;
    if (dw * 3u < sw * 2u || dh * 3u < sh * 2u || dw > sw * 16u || dh > sh * 16u) return 7;   /* scale range */
    if (w[12] > 1u) return 8;                                                                  /* filter */
    *lbm = HVS3_LBM_OF(sw);
    return check_memory(w[5], w[7], sw, sh);
}

/* B10 I420 record (28 words), see hvs3_iface.h */
static uint32_t check_yuv(const HVS3Core *c, const uint32_t *w, uint32_t *lbm)
{
    uint32_t x = w[1] & 0xfffu, y = (w[1] >> 12) & 0xfffu;
    uint32_t dw = w[2] & 0xffffu, dh = w[2] >> 16;
    uint32_t sw = w[3] & 0xffffu, sh = (w[3] >> 16) & 0xfffu, cw, chh, e;
    if ((w[0] & ~(3u << 13)) != (CTL_VALID | CTL_WORDS(HVS3_YUV_WORDS) | CTL_FMT_YUV420_3P)) return 1;
    if ((w[3] & 0x0000f000u) || (w[3] & ~POS2_ALLOWED & ~0x0fff0fffu)) return 2;
    if (!dw || !dh || x + dw > c->out_w || y + dh > c->out_h) return 3;
    if (!sw || !sh || sw > 4096u) return 3;
    if (dw * 16u < sw || dh * 16u < sh || dw > sw * 8u || dh > sh * 8u) return 7;     /* B13: down to 1/16 (TPZ), up to 8 (PPF) */
    if (w[24] > 1u) return 8;
    cw = (sw + 1u) / 2u; chh = (sh + 1u) / 2u + 1u;
    if ((e = check_mem(w[5], w[11], sw, sh)) != 0 || (e = check_mem(w[6], w[12], cw, chh)) != 0 ||
        (e = check_mem(w[7], w[13], cw, chh)) != 0) return e;
    *lbm = HVS3_LBM_OF(dw * 3u < sw * 2u ? dw : sw);           /* B13: with H-TPZ the line is the destination's (Linux vc4_lbm_size) */
    return 0;
}

/* walks a channel: unity (7), scaled (16) and I420 (28) records; returns error or 0, LBM total */
static uint32_t walk(const HVS3Core *c, const uint32_t *r, uint32_t n, uint32_t *lbm_total)
{
    uint32_t i = 0, k = 0, lbm;
    *lbm_total = 0;
    while (i < n) {
        uint32_t words = (r[i] >> 24) & 0x3fu, bad;
        if (words == HVS3_RECORD_WORDS) bad = i + 7u > n ? 1u : check_record(c, r + i);
        else if (words == HVS3_SCALED_WORDS && c->io.kernel) {
            bad = i + 16u > n ? 1u : check_scaled(c, r + i, &lbm);
            if (!bad) *lbm_total += lbm;
        } else if (words == HVS3_YUV_WORDS && c->io.kernel) {
            bad = i + HVS3_YUV_WORDS > n ? 1u : check_yuv(c, r + i, &lbm);
            if (!bad) *lbm_total += lbm;
        } else bad = 1;
        if (bad) return HVS3_ERROR | HVS3_E_RECORD | ((k & 0xffu) << 8);
        i += words; ++k;
    }
    return 0;
}

uint32_t hvs3_validate(const HVS3Core *c, const uint32_t *r, uint32_t n)
{
    uint32_t lbm;
    if (n > HVS3_MAX_WORDS_CH) return HVS3_ERROR | HVS3_E_LIMIT;
    if (n && !r) return HVS3_ERROR | HVS3_E_ARGUMENT;
    return walk(c, r, n, &lbm);
}

uint32_t hvs3_set_records(HVS3Core *c, uint32_t channel, const uint32_t *r, uint32_t n)
{
    uint32_t e, i, lbm;
    if (channel >= HVS3_CHANNELS) return HVS3_ERROR | HVS3_E_ARGUMENT;
    if (n > HVS3_MAX_WORDS_CH) { ++c->counters[HVS3_C_REJECTED]; return HVS3_ERROR | HVS3_E_LIMIT; }
    if (n && !r) return HVS3_ERROR | HVS3_E_ARGUMENT;
    if ((e = walk(c, r, n, &lbm)) != 0) { ++c->counters[HVS3_C_REJECTED]; return e; }
    if (lbm + c->ch_lbm[channel ^ 1u] > HVS3_LBM_WORDS) { ++c->counters[HVS3_C_REJECTED]; return HVS3_ERROR | HVS3_E_LIMIT; }
    for (i = 0; i < n; ++i) c->ch[channel][i] = r[i];
    for (i = 0; i < n; i += (r[i] >> 24) & 0x3fu) {     /* scratch words: card owned */
        uint32_t *w = &c->ch[channel][i];
        if (((w[0] >> 24) & 0x3fu) == HVS3_RECORD_WORDS) { w[3] = 0xdeadbeefu; w[5] = 0xdeadbeefu; }
        else if (((w[0] >> 24) & 0x3fu) == HVS3_YUV_WORDS) { w[4] = 0xdeadbeefu; w[8] = w[9] = w[10] = 0xdeadbeefu; }
        else { w[4] = 0xdeadbeefu; w[6] = 0xdeadbeefu; w[11] = 0; }
    }
    c->ch_words[channel] = n;
    c->ch_lbm[channel] = lbm;
    c->ch_yuv[channel] = 0;
    for (i = 0; i < n; i += (r[i] >> 24) & 0x3fu) if (((r[i] >> 24) & 0x3fu) == HVS3_YUV_WORDS) ++c->ch_yuv[channel];
    ++c->counters[HVS3_C_SETS];
    return 0;
}

uint32_t hvs3_app_words(const HVS3Core *c)
{
    return c->ch_words[HVS3_CH_OVERLAY] + c->ch_words[HVS3_CH_PIP] + 4u * (c->ch_yuv[HVS3_CH_OVERLAY] + c->ch_yuv[HVS3_CH_PIP]);   /* B13 */
}

/* Writes the records; for scaled ones the card fills LBM (sequential from
 * HVS3_LBM_FIRST, checked at set time), PPF scale and kernel addresses. */
uint32_t hvs3_emit(HVS3Core *c, uint32_t at)
{
    uint32_t ch, i, k, lbm = HVS3_LBM_FIRST;
    for (ch = 0; ch < HVS3_CHANNELS; ++ch)
        for (i = 0; i < c->ch_words[ch]; ) {
            const uint32_t *w = &c->ch[ch][i];
            uint32_t words = (w[0] >> 24) & 0x3fu;
            if (words == HVS3_SCALED_WORDS) {
                uint32_t dw = w[2] & 0xffffu, dh = w[2] >> 16, sw = w[3] & 0xffffu, sh = (w[3] >> 16) & 0xfffu;
                uint32_t kern = c->io.kernel(c->io.ctx, w[12]);
                for (k = 0; k < 8u; ++k) c->io.write(c->io.ctx, at + k, w[k]);
                c->io.write(c->io.ctx, at + 8u, lbm);
                c->io.write(c->io.ctx, at + 9u, (1u << 30) | (((sw << 16) / dw) << 8) | (w[9] & 0xffu));
                c->io.write(c->io.ctx, at + 10u, (1u << 30) | (((sh << 16) / dh) << 8) | (w[10] & 0xffu));
                c->io.write(c->io.ctx, at + 11u, 0);
                for (k = 12; k < 16u; ++k) c->io.write(c->io.ctx, at + k, kern);
                lbm += HVS3_LBM_OF(sw);
            } else if (words == HVS3_YUV_WORDS) {          /* chroma is channel 0, luma channel 1 (Linux vc4) */
                /* B13 (Luca 18.11: the small window down to 150p): per channel and axis PPF from 2/3 up, TPZ below
                 * (Linux vc4_get_scaling_mode). PPF: 1 word (+1 context vertically); TPZ: scale + reciprocal (+1 context
                 * vertically); the 4 kernel words only if a PPF is used; CTL0 gets the modes (SCL0 chroma, SCL1 luma,
                 * 0 PPF/PPF 1 TPZ/PPF 2 PPF/TPZ 3 TPZ/TPZ) and the emitted size. */
                uint32_t dw = w[2] & 0xffffu, dh = w[2] >> 16, sw = w[3] & 0xffffu, sh = (w[3] >> 16) & 0xfffu;
                uint32_t cw = (sw + 1u) / 2u, chh = (sh + 1u) / 2u, kern = c->io.kernel(c->io.ctx, w[24]);
                /* B15 (19.11, flashes of the 1:1 video of Multimedia3): a LUMA axis with source == destination is NONE,
                 * as Linux vc4_get_scaling_mode (chroma is never NONE: Linux forces PPF on the UV plane). Luma NONE in
                 * both axes = Linux is_unity: CTL0 UNITY, no POS1 word, SCL1 = 0, no luma scaling words; the LBM word
                 * stays (chroma is scaled vertically). t[j]: 0 PPF, 1 TPZ, 2 NONE. Same modes as Linux vc4_get_scl_field. */
                static const uint8_t scl_of[3][3] = { { 0u, 2u, 4u }, { 1u, 3u, 7u }, { 5u, 6u, 0u } };   /* [x][y] */
                uint32_t src[4], dst[4], t[4], j, n = 18u, o, anyppf = 0, scl0, scl1, unity;
                src[0] = cw; src[1] = chh; src[2] = sw; src[3] = sh; dst[0] = dw; dst[1] = dh; dst[2] = dw; dst[3] = dh;
                for (j = 0; j < 4u; ++j) {
                    t[j] = (j >= 2u && dst[j] == src[j]) ? 2u : (dst[j] * 3u < src[j] * 2u ? 1u : 0u);
                    if (t[j] != 2u) { n += (j & 1u ? 2u : 1u) + t[j]; if (!t[j]) anyppf = 1; }
                }
                unity = t[2] == 2u && t[3] == 2u;
                if (unity) --n;                                             /* no POS1 */
                if (anyppf) n += 4u;
                scl0 = scl_of[t[0]][t[1]]; scl1 = scl_of[t[2]][t[3]];
                c->io.write(c->io.ctx, at, (w[0] & ~((0x3fu << 24) | (7u << 5) | (7u << 8) | CTL_UNITY)) | (n << 24) | (scl0 << 5) |
                            (scl1 << 8) | (unity ? CTL_UNITY : 0u));
                for (o = at + 1u, k = 1; k < 17u; ++k) if (k != 2u || !unity) c->io.write(c->io.ctx, o++, w[k]);
                c->io.write(c->io.ctx, o++, lbm);
                /* per channel the Linux order (vc4_write_scaling_parameters): PPF x, PPF y + context, TPZ x, TPZ y + context */
                for (j = 0; j < 8u; ++j) {
                    uint32_t ax = ((j >> 2) << 1) | (j & 1u), tpz = (j >> 1) & 1u, scale;
                    if (t[ax] != tpz) continue;
                    scale = (src[ax] << 16) / dst[ax];
                    if (tpz) { c->io.write(c->io.ctx, o++, (scale & 0xffffffu) << 8); c->io.write(c->io.ctx, o++, 0xffffffffu / (scale ? scale : 1u)); }
                    else c->io.write(c->io.ctx, o++, (1u << 30) | (scale << 8));
                    if (ax & 1u) c->io.write(c->io.ctx, o++, 0);          /* vertical: the context, written by the HVS */
                }
                if (anyppf) for (k = 0; k < 4u; ++k) c->io.write(c->io.ctx, o++, kern);
                lbm += HVS3_LBM_OF(t[2] == 1u ? dw : sw);          /* B15: NONE keeps the source line, as PPF */
                at += n; i += words;
                continue;
            } else {
                for (k = 0; k < words; ++k) c->io.write(c->io.ctx, at + k, w[k]);
            }
            at += words; i += words;
        }
    return at;
}

int hvs3_is_area2(uint32_t handle)
{
    return handle != HVS3_INVALID && (handle & 0xffffu) >= HVS3_AREA2_FIRST;
}

/* where a block of n words would go in the ring, or HVS3_INVALID */
static uint32_t ring_place(const HVS3Core *c, uint32_t n)
{
    uint32_t head, tail, last;
    if (!n || n > HVS3_AREA2_END - HVS3_AREA2_FIRST) return HVS3_INVALID;
    if (!c->live_n) return HVS3_AREA2_FIRST;
    if (c->live_n >= HVS3_AREA2_LIVE) return HVS3_INVALID;
    last = c->live_n - 1u;
    head = (uint32_t)c->live_off[last] + c->live_len[last];
    tail = c->live_off[0];
    if (c->live_off[last] >= tail) {                 /* not wrapped: [head,END) then [FIRST,tail) */
        if (HVS3_AREA2_END - head >= n) return head;
        if (tail - HVS3_AREA2_FIRST >= n) return HVS3_AREA2_FIRST;
        return HVS3_INVALID;
    }
    return tail - head >= n ? head : HVS3_INVALID;  /* wrapped: [head,tail) */
}

int hvs3_can_alloc(const HVS3Core *c, uint32_t words)
{
    return ring_place(c, (words + 7u) & ~7u) != HVS3_INVALID;
}

uint32_t hvs3_alloc_list(HVS3Core *c, uint32_t words)
{
    uint32_t n = (words + 7u) & ~7u, at = ring_place(c, n);
    if (at == HVS3_INVALID) return HVS3_INVALID;
    c->live_off[c->live_n] = (uint16_t)at; c->live_len[c->live_n] = (uint16_t)n;
    c->live_freed[c->live_n] = 0; ++c->live_n;
    ++c->counters[HVS3_C_AREA2];
    return (n << 16) | at;
}

static void free_handle(HVS3Core *c, uint32_t h)
{
    if (hvs3_is_area2(h)) {
        uint32_t i, k = 0;
        for (i = 0; i < c->live_n; ++i)
            if (c->live_off[i] == (h & 0xffffu) && !c->live_freed[i]) { c->live_freed[i] = 1; break; }
        while (k < c->live_n && c->live_freed[k]) ++k;          /* the ring tail moves past freed blocks */
        for (i = k; i < c->live_n; ++i) {
            c->live_off[i - k] = c->live_off[i]; c->live_len[i - k] = c->live_len[i];
            c->live_freed[i - k] = c->live_freed[i];
        }
        c->live_n -= k;
    } else if (h != HVS3_INVALID) {
        c->io.buddy_free(c->io.ctx, h);
    }
}

void hvs3_retire(HVS3Core *c, uint32_t old, uint32_t frame, uint32_t usec)
{
    if (old == HVS3_INVALID) return;
    if (c->qn >= HVS3_RETIRE_MAX) {
        /* never free early: the caller drains the queue before building, so
         * this is a defect; keep the block leaked rather than reused */
        ++c->counters[HVS3_C_QFULL];
        return;
    }
    c->q[c->qn].handle = old; c->q[c->qn].frame = frame & 63u;
    c->q[c->qn].usec = usec; c->q[c->qn].gen = c->gen_shown;
    ++c->qn;
}

uint32_t hvs3_reap(HVS3Core *c, uint32_t frame, uint32_t usec)
{
    uint32_t done = 0, i;
    while (done < c->qn) {
        HVS3Retire *e = &c->q[done];
        uint32_t frames = (frame - e->frame) & 63u, us = usec - e->usec;
        if (!(frames >= HVS3_RETIRE_FRAMES && us >= 1000u) && us < HVS3_RETIRE_US) break;
        if (us >= HVS3_RETIRE_US && frames < HVS3_RETIRE_FRAMES) ++c->counters[HVS3_C_FALLBACK_US];
        free_handle(c, e->handle);
        c->gen_retired = e->gen;
        ++done;
    }
    for (i = done; i < c->qn; ++i) {
        c->q[i - done].handle = c->q[i].handle; c->q[i - done].frame = c->q[i].frame;
        c->q[i - done].usec = c->q[i].usec; c->q[i - done].gen = c->q[i].gen;
    }
    c->qn -= done;
    c->counters[HVS3_C_REAPED] += done;
    return done;
}

uint32_t hvs3_published(HVS3Core *c)
{
    ++c->counters[HVS3_C_LISTS];
    return ++c->gen_shown;
}
