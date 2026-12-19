/* FastVideoDS (.fv) video decoder + player.
 *
 * Decoder ported from mobipeg's libavcodec/fastvideo.c (itself a port of the
 * FastVideoDS player's format): 8x8 macroblocks of three 5-bit colour planes
 * (G first, then R and B predicted from it), DCT-coded with MPEG-4 intra VLCs,
 * P frames with half-pel motion vectors against the previous frame.
 *
 * Container: "FVDS", u16 w, u16 h, u32 fps num/den, u16 rate, u16 channels,
 * u32 frames, u32 keyframes, keyframe table (u32 frame, u32 offset), then per
 * frame a u32 (low 17 bits video bytes, high bits audio block count), the video
 * packet, and the audio blocks. */
#ifdef ARM9
#pragma GCC target("arm")
#endif
#include <nds.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "fv.h"
#include "fv_tables.h"
#include "video_ds.h"
#include "pbctrl.h"
#include "sndstream.h"

#define FV_VLC_BITS 12

typedef struct {
    const uint8_t *data;
    int size_bits;
    int bit_pos;
} FvBits;

typedef struct {
    uint8_t *plane[2][3];
    int16_t *mvx, *mvy;
    uint8_t max_level[2][64];
    uint8_t max_run[2][32];
    uint8_t vlc_index[1 << FV_VLC_BITS];
    uint8_t vlc_len[1 << FV_VLC_BITS];
    uint16_t vlc_fast[256]; /* codes of up to 8 bits: length << 8 | index; 0 = use the full tables */
    int width, height, mb_width, mb_height;
    int ref_index, have_reference;
    uint8_t *scratch;        /* 3 blocks per macroblock built during a P-frame */
    uint8_t *mbmask, *dirty; /* planes rebuilt this frame; blocks the screen has yet to see */
} Fv;

static inline int clip(int v, int lo, int hi)
{
    return v < lo ? lo : v > hi ? hi : v;
}

/* n bits (n <= 24) at bit position pos; the packet is zero padded past its end. */
typedef uint16_t __attribute__((may_alias)) fv_u16;
static inline unsigned peek_bits(const FvBits *br, int pos, int n)
{
    /* 16-bit little-endian words, most significant word first. Three words cover the
     * 24 bits plus the up to 15 bits of misalignment. */
    const fv_u16 *p = (const fv_u16 *)(br->data + (pos >> 4) * 2);
    const int off = pos & 15;
    uint32_t v = ((uint32_t)p[0] << 16 | p[1]) << off | (uint32_t)p[2] >> (16 - off);
    return v >> (32 - n);
}

static int get_bits(FvBits *br, int n, unsigned *value)
{
    if (n < 0 || n > 24 || br->bit_pos > br->size_bits - n) return -1;
    *value = n ? peek_bits(br, br->bit_pos, n) : 0;
    br->bit_pos += n;
    return 0;
}

/* One bit, or -1 past the end of the packet. */
static inline int get_bit(FvBits *br)
{
    const int pos = br->bit_pos;
    if (pos >= br->size_bits) return -1;
    br->bit_pos = pos + 1;
    return (*(const fv_u16 *)(br->data + (pos >> 4) * 2) >> (15 - (pos & 15))) & 1;
}

ITCM_CODE static int get_vlc(const Fv *s, FvBits *br, int allow_escape)
{
    const int left = br->size_bits - br->bit_pos;
    unsigned window;
    if (left >= FV_VLC_BITS) {
        window = peek_bits(br, br->bit_pos, FV_VLC_BITS);
        /* the two 4KB tables thrash the 4KB data cache; nearly every code is short enough
         * for this 512 byte one */
        const unsigned e = s->vlc_fast[window >> (FV_VLC_BITS - 8)];
        if (e && ((e & 0xFF) != 102 || allow_escape)) {
            br->bit_pos += e >> 8;
            return e & 0xFF;
        }
    } else if (left > 0)
        window = peek_bits(br, br->bit_pos, left) << (FV_VLC_BITS - left);
    else
        return -1;
    int len = s->vlc_len[window];
    if (!len || len > left || (!allow_escape && s->vlc_index[window] == 102)) return -1;
    br->bit_pos += len;
    return s->vlc_index[window];
}

ITCM_CODE static int decode_base(const Fv *s, FvBits *br, int *last, int *run, int *level)
{
    unsigned sign;
    int code = get_vlc(s, br, 0);
    if (code < 0 || get_bits(br, 1, &sign) < 0) return -1;
    *last = code >= 67;
    *run = fv_intra_run[code];
    *level = sign ? -fv_intra_level[code] : fv_intra_level[code];
    return 0;
}

ITCM_CODE static int decode_dct(Fv *s, FvBits *br, int coeff[64])
{
    int pos = 0;
    memset(coeff, 0, 64 * sizeof(*coeff));
    for (;;) {
        unsigned bit;
        int code, last, run, level;

        {
            /* Common case with no calls: a short code and its sign bit, all in registers.
             * The packet is zero padded, so reading a little past the end is harmless; a
             * position past the end is caught by the bounds test. */
            const int pos0 = br->bit_pos;
            if (pos0 + 12 + 1 <= br->size_bits) {
                const fv_u16 *q = (const fv_u16 *)(br->data + (pos0 >> 4) * 2);
                const int off = pos0 & 15;
                const uint32_t v = ((uint32_t)q[0] << 16 | q[1]) << off | (uint32_t)q[2] >> (16 - off);
                const unsigned e = s->vlc_fast[v >> 24];
                const int len = e >> 8;
                if (e && (e & 0xFF) != 102 && pos0 + len + 1 <= br->size_bits) {
                    code = e & 0xFF;
                    level = fv_intra_level[code];
                    if ((v << len) >> 31) level = -level;
                    run = fv_intra_run[code];
                    br->bit_pos = pos0 + len + 1;
                    if (run > 63 - pos) return -1;
                    pos += run;
                    coeff[pos] = level;
                    if (code >= 67) return 0;
                    if (++pos >= 64) return -1;
                    continue;
                }
            }
        }
        code = get_vlc(s, br, 1);
        if (code < 0) return -1;
        if (code != 102) {
            if (get_bits(br, 1, &bit) < 0) return -1;
            last = code >= 67;
            run = fv_intra_run[code];
            level = bit ? -fv_intra_level[code] : fv_intra_level[code];
        } else {
            if (get_bits(br, 1, &bit) < 0) return -1;
            if (!bit) {
                if (decode_base(s, br, &last, &run, &level) < 0) return -1;
                int neg = level < 0;
                level = (neg ? -level : level) + s->max_level[last][run];
                if (neg) level = -level;
            } else {
                if (get_bits(br, 1, &bit) < 0) return -1;
                if (!bit) {
                    if (decode_base(s, br, &last, &run, &level) < 0) return -1;
                    int al = level < 0 ? -level : level;
                    if (al >= 32) return -1;
                    run += s->max_run[last][al] + 1;
                } else {
                    unsigned raw;
                    if (get_bits(br, 1, &bit) < 0 || get_bits(br, 6, &raw) < 0) return -1;
                    last = bit;
                    run = raw;
                    if (get_bits(br, 12, &raw) < 0) return -1;
                    level = ((int)(raw << 20)) >> 20;
                }
            }
        }
        if (run > 63 - pos) return -1;
        pos += run;
        coeff[pos] = level;
        if (last) return 0;
        if (++pos >= 64) return -1;
    }
}

ITCM_CODE static int get_signed_varint(FvBits *br, int *value)
{
    unsigned bit, rest = 0, code;
    int zeros = 0;
    if (br->size_bits - br->bit_pos >= 24) {
        /* short codes (up to 11 leading zeros) in one peek */
        const unsigned w = peek_bits(br, br->bit_pos, 24);
        if (w) {
            const int lz = __builtin_clz(w) - 8;
            if (lz <= 11) {
                const int len = 2 * lz + 1;
                code = w >> (24 - len);
                br->bit_pos += len;
                *value = (code & 1) ? (1 - (int)code) >> 1 : (int)code >> 1;
                return 0;
            }
        }
    }
    do {
        if (get_bits(br, 1, &bit) < 0 || zeros > 15) return -1;
        zeros++;
    } while (!bit);
    zeros--;
    if (get_bits(br, zeros, &rest) < 0) return -1;
    code = (1U << zeros) + rest;
    *value = (code & 1) ? (1 - (int)code) / 2 : (int)code / 2;
    return 0;
}

static inline void get_group(const uint8_t *plane, int stride, int x, int y, uint8_t dst[4])
{
    dst[0] = plane[y * stride + x];
    dst[1] = plane[y * stride + x + 2];
    dst[2] = plane[(y + 2) * stride + x];
    dst[3] = plane[(y + 2) * stride + x + 2];
}

static inline void put_group(uint8_t *plane, int stride, int x, int y, const uint8_t src[4])
{
    plane[y * stride + x] = src[0];
    plane[y * stride + x + 2] = src[1];
    plane[(y + 2) * stride + x] = src[2];
    plane[(y + 2) * stride + x + 2] = src[3];
}

ITCM_CODE static void idct4(const int dct[4], const uint8_t pred[4], uint8_t dst[4])
{
    const int r0 = dct[0] + 16;
    const int t0 = r0 + dct[1];
    const int t2 = r0 - dct[1];
    const int t1 = dct[2] + dct[3];
    const int t3 = dct[2] - dct[3];
    dst[0] = clip((pred[0] >> 3) + ((t0 + t1) >> 5), 0, 31) << 3;
    dst[1] = clip((pred[1] >> 3) + ((t0 - t1) >> 5), 0, 31) << 3;
    dst[2] = clip((pred[2] >> 3) + ((t2 + t3) >> 5), 0, 31) << 3;
    dst[3] = clip((pred[3] >> 3) + ((t2 - t3) >> 5), 0, 31) << 3;
}

static const int dequant[4] = {32, 23, 23, 64};

ITCM_CODE static void reconstruct_intra(uint8_t *dst, const uint8_t *green, int stride, int mbx, int mby,
                                        const int coeff[64], int green_plane)
{
    uint8_t pred[4], out[4];
    int group = 0;
    for (int y3 = 0; y3 < 8; y3 += 4)
        for (int x3 = 0; x3 < 8; x3 += 4)
            for (int y2 = 0; y2 < 2; y2++)
                for (int x2 = 0; x2 < 2; x2++, group++) {
                    const int x = mbx + x3 + x2;
                    const int y = mby + y3 + y2;
                    int dct[4];
                    if (!x3 && !x2 && !y3 && !y2) {
                        if (green_plane)
                            memset(pred, 0, sizeof(pred));
                        else
                            get_group(green, stride, x, y, pred);
                    } else if (!x2 && y2) {
                        get_group(dst, stride, mbx + x3, y - 1, pred);
                    } else if (!x2 && x3) {
                        get_group(dst, stride, x - 4, y, pred);
                    } else if (!x2 && !y2 && y3) {
                        get_group(dst, stride, x, y - 4, pred);
                    } else {
                        get_group(dst, stride, x - 1, y, pred);
                    }
                    for (int i = 0; i < 4; i++)
                        dct[i] = coeff[i * 16 + group] * dequant[i];
                    idct4(dct, pred, out);
                    put_group(dst, stride, x, y, out);
                }
}

/* The player's average of two 5-bit samples, 4 at a time (see mobipeg). */
static inline uint32_t half_average(uint32_t a, uint32_t b)
{
    const uint32_t low5 = 0x1F1F1F1FU;
    const uint32_t ones = 0x01010101U;
    a = (a >> 3) & low5;
    b = (b >> 3) & low5;
    a = 2 * a + (((a + (ones * 0x7F)) >> 7) & ones);
    b = 2 * b + (((b + (ones * 0x7F)) >> 7) & ones);
    return (((a + b) >> 2) & low5) << 3;
}

/* Little-endian 32-bit load that works for any alignment (the ARM9 would rotate). */
static inline uint32_t ld32(const uint8_t *p)
{
    if (!((uintptr_t)p & 3)) return *(const uint32_t *)p;
    return p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24;
}

ITCM_CODE static void motion_tile(const uint8_t *src, int width, int height, int hx, int hy, uint8_t dst[64])
{
    const int fx = hx & 1, fy = hy & 1;
    const int x0 = hx >> 1, y0 = hy >> 1;
    int xa[8], xb[8];

    if (x0 >= 0 && y0 >= 0 && x0 + 7 + fx < width && y0 + 7 + fy < height) {
        const uint8_t *p = src + y0 * width + x0;
        uint32_t *d32 = (uint32_t *)dst;
        if (!fx && !fy) {
            for (int y = 0; y < 8; y++) {
                d32[2 * y] = ld32(p + y * width);
                d32[2 * y + 1] = ld32(p + y * width + 4);
            }
        } else {
            const uint8_t *q = p + fy * width + fx;
            for (int y = 0; y < 8; y++) {
                d32[2 * y] = half_average(ld32(p + y * width), ld32(q + y * width));
                d32[2 * y + 1] = half_average(ld32(p + y * width + 4), ld32(q + y * width + 4));
            }
        }
        return;
    }
    for (int x = 0; x < 8; x++) {
        xa[x] = clip(x0 + x, 0, width - 1);
        xb[x] = fx ? clip(x0 + x + 1, 0, width - 1) : xa[x];
    }
    for (int y = 0; y < 8; y++) {
        const int ya = clip(y0 + y, 0, height - 1);
        const int yb = fy ? clip(y0 + y + 1, 0, height - 1) : ya;
        const uint8_t *row_a = src + ya * width;
        const uint8_t *row_b = src + yb * width;
        uint8_t a[8], b[8];
        for (int x = 0; x < 8; x++) {
            a[x] = row_a[xa[x]];
            b[x] = row_b[xb[x]];
        }
        uint32_t *d32 = (uint32_t *)(dst + y * 8);
        if (!fx && !fy) {
            d32[0] = ld32(a);
            d32[1] = ld32(a + 4);
        } else {
            d32[0] = half_average(ld32(a), ld32(b));
            d32[1] = half_average(ld32(a + 4), ld32(b + 4));
        }
    }
}

ITCM_CODE static void reconstruct_residual(uint8_t *dst, int stride, int mbx, int mby, const uint8_t pred[64],
                                           const int coeff[64])
{
    /* The 8x8 block is 16 groups of 4 samples (x, x+2, y, y+2); the groups sit at
     * x in {0,1,4,5}, y in {0,1,4,5}, numbered quadrant by quadrant. */
    static const uint8_t gx[16] = {0, 1, 0, 1, 4, 5, 4, 5, 0, 1, 0, 1, 4, 5, 4, 5};
    static const uint8_t gy[16] = {0, 0, 1, 1, 0, 0, 1, 1, 4, 4, 5, 5, 4, 4, 5, 5};
    /* built in a small local block, then written out a word at a time */
    uint8_t blk[64] __attribute__((aligned(4)));
    uint8_t *const d0 = blk;
    const int bstride = 8;
    for (int group = 0; group < 16; group++) {
        const int o = gy[group] * 8 + gx[group];
        const int c0 = coeff[group], c1 = coeff[16 + group], c2 = coeff[32 + group], c3 = coeff[48 + group];
        uint8_t *d = d0 + gy[group] * bstride + gx[group];
        if (!(c0 | c1 | c2 | c3)) {
            /* nothing coded for this group: the prediction with its low bits dropped */
            d[0] = pred[o] & 0xF8;
            d[2] = pred[o + 2] & 0xF8;
            d[2 * bstride] = pred[o + 16] & 0xF8;
            d[2 * bstride + 2] = pred[o + 18] & 0xF8;
            continue;
        }
        const int dct0 = c0 * dequant[0], dct1 = c1 * dequant[1];
        const int dct2 = c2 * dequant[2], dct3 = c3 * dequant[3];
        const int r0 = dct0 + 16;
        const int t0 = r0 + dct1, t2 = r0 - dct1;
        const int t1 = dct2 + dct3, t3 = dct2 - dct3;
        d[0] = clip((pred[o] >> 3) + ((t0 + t1) >> 5), 0, 31) << 3;
        d[2] = clip((pred[o + 2] >> 3) + ((t0 - t1) >> 5), 0, 31) << 3;
        d[2 * bstride] = clip((pred[o + 16] >> 3) + ((t2 + t3) >> 5), 0, 31) << 3;
        d[2 * bstride + 2] = clip((pred[o + 18] >> 3) + ((t2 - t3) >> 5), 0, 31) << 3;
    }
    {
        uint8_t *o = dst + mby * stride + mbx;
        for (int row = 0; row < 8; row++, o += stride) {
            ((uint32_t *)o)[0] = ((const uint32_t *)blk)[2 * row];
            ((uint32_t *)o)[1] = ((const uint32_t *)blk)[2 * row + 1];
        }
    }
}
ITCM_CODE static int median_prediction(const int16_t *vectors, int mb_width, int x, int y)
{
    int values[3], n = 0;
    if (x) values[n++] = vectors[y * mb_width + x - 1];
    if (y) {
        values[n++] = vectors[(y - 1) * mb_width + x];
        if (x + 1 < mb_width) values[n++] = vectors[(y - 1) * mb_width + x + 1];
    }
    if (!n) return 0;
    for (int i = 0; i < n; i++)
        for (int j = i + 1; j < n; j++)
            if (values[j] < values[i]) {
                int t = values[i];
                values[i] = values[j];
                values[j] = t;
            }
    return values[n / 2];
}

ITCM_CODE static int decode_i_frame(Fv *s, FvBits *br, int dst)
{
    int last_gdc = 0;
    int coeff[64];
    for (int y = 0; y < s->height; y += 8)
        for (int x = 0; x < s->width; x += 8) {
            if (decode_dct(s, br, coeff) < 0) return -1;
            coeff[0] += last_gdc;
            last_gdc = coeff[0];
            reconstruct_intra(s->plane[dst][1], NULL, s->width, x, y, coeff, 1);
            if (decode_dct(s, br, coeff) < 0) return -1;
            reconstruct_intra(s->plane[dst][0], s->plane[dst][1], s->width, x, y, coeff, 0);
            if (decode_dct(s, br, coeff) < 0) return -1;
            reconstruct_intra(s->plane[dst][2], s->plane[dst][1], s->width, x, y, coeff, 0);
        }
    return 0;
}

ITCM_CODE static int decode_p_frame(Fv *s, FvBits *br, int dst)
{
    const int mb_count = s->mb_width * s->mb_height;
    const int ref = s->ref_index;
    int coeff[64];

    if (!s->have_reference) return -1;

    {
        const int mw = s->mb_width;
        int16_t *const mvx = s->mvx, *const mvy = s->mvy;
        for (int y = 0; y < s->mb_height; y++)
            for (int x = 0; x < mw; x++) {
                const int mb = y * mw + x;
                int px, py;
                if (y && x && x + 1 < mw) {
                    /* interior: median of left, above, above-right */
                    const int ax = mvx[mb - 1], bx = mvx[mb - mw], cx = mvx[mb - mw + 1];
                    const int ay = mvy[mb - 1], by = mvy[mb - mw], cy = mvy[mb - mw + 1];
                    const int lox = ax < bx ? ax : bx, hix = ax < bx ? bx : ax;
                    const int loy = ay < by ? ay : by, hiy = ay < by ? by : ay;
                    px = cx < lox ? lox : (cx > hix ? hix : cx);
                    py = cy < loy ? loy : (cy > hiy ? hiy : cy);
                } else {
                    px = median_prediction(mvx, mw, x, y);
                    py = median_prediction(mvy, mw, x, y);
                }
                int same = get_bit(br);
                if (same < 0) return -1;
                if (!same) {
                    int dx, dy;
                    if (get_signed_varint(br, &dx) < 0 || get_signed_varint(br, &dy) < 0) return -1;
                    px += dx;
                    py += dy;
                }
                if (px < -32768 || px > 32767 || py < -32768 || py > 32767) return -1;
                mvx[mb] = px;
                mvy[mb] = py;
            }
    }

    br->bit_pos = (br->bit_pos + 15) & ~15;
    if (br->bit_pos > br->size_bits) return -1;

    /* Decoded in place: every block that changes is built in a scratch slot (it may read
     * anywhere in the reference, which must stay intact for the whole pass) and copied
     * into the planes afterwards. A block with a zero vector and no residual is the
     * reference unchanged: it costs nothing here and does not need converting for the
     * screen again. */
    uint8_t *const scratch = s->scratch;
    uint8_t *const mask = s->mbmask;
    for (int mb = 0; mb < mb_count; mb++) {
        const int x = (mb % s->mb_width) * 8;
        const int y = (mb / s->mb_width) * 8;
        int intra;
        uint8_t *const slot = scratch + mb * 192;

        mask[mb] = 0;
        if ((intra = get_bit(br)) < 0) return -1;
        if (intra) {
            if (decode_dct(s, br, coeff) < 0) return -1;
            reconstruct_intra(slot + 64, NULL, 8, 0, 0, coeff, 1);
            if (decode_dct(s, br, coeff) < 0) return -1;
            reconstruct_intra(slot, slot + 64, 8, 0, 0, coeff, 0);
            if (decode_dct(s, br, coeff) < 0) return -1;
            reconstruct_intra(slot + 128, slot + 64, 8, 0, 0, coeff, 0);
            mask[mb] = 7;
        } else {
            static const uint8_t plane_order[3] = {1, 0, 2};
            const int still = !(s->mvx[mb] | s->mvy[mb]);
            for (int component = 0; component < 3; component++) {
                uint8_t pred[64] __attribute__((aligned(4)));
                int coded;
                const int p = plane_order[component];
                uint8_t *const out = slot + p * 64;

                if ((coded = get_bit(br)) < 0) return -1;
                if (!coded && still) continue;
                mask[mb] |= 1 << p;
                {
                    const int hx = 2 * x + s->mvx[mb], hy = 2 * y + s->mvy[mb];
                    const int x0 = hx >> 1, y0 = hy >> 1;
                    /* Whole-sample vector inside the picture and nothing to add: the block is a
                     * straight copy of the reference (its samples already have the low 3 bits
                     * clear), so skip the intermediate prediction buffer. */
                    if (!coded && !((hx | hy) & 1) && x0 >= 0 && y0 >= 0 && x0 + 7 < s->width && y0 + 7 < s->height) {
                        const uint8_t *sp = s->plane[ref][p] + y0 * s->width + x0;
                        for (int row = 0; row < 8; row++, sp += s->width) {
                            ((uint32_t *)out)[2 * row] = ld32(sp);
                            ((uint32_t *)out)[2 * row + 1] = ld32(sp + 4);
                        }
                        continue;
                    }
                    motion_tile(s->plane[ref][p], s->width, s->height, hx, hy, pred);
                }
                if (!coded) {
                    /* No residual: the transform of zero adds nothing, so the block is the
                     * prediction with its low 3 bits dropped (samples are 5 bits << 3). */
                    for (int row = 0; row < 16; row++)
                        ((uint32_t *)out)[row] = ((const uint32_t *)pred)[row] & 0xF8F8F8F8u;
                    continue;
                }
                if (decode_dct(s, br, coeff) < 0) return -1; /* clears coeff itself */
                reconstruct_residual(out, 8, 0, 0, pred, coeff);
            }
        }
    }

    for (int mb = 0; mb < mb_count; mb++) {
        const int m = mask[mb];
        if (!m) continue;
        const int x = (mb % s->mb_width) * 8;
        const int y = (mb / s->mb_width) * 8;
        const uint8_t *slot = scratch + mb * 192;
        s->dirty[mb] = 1;
        for (int p = 0; p < 3; p++) {
            if (!(m & (1 << p))) continue;
            uint8_t *d = s->plane[dst][p] + y * s->width + x;
            const uint32_t *sp = (const uint32_t *)(slot + p * 64);
            for (int row = 0; row < 8; row++, d += s->width) {
                ((uint32_t *)d)[0] = sp[2 * row];
                ((uint32_t *)d)[1] = sp[2 * row + 1];
            }
        }
    }
    return 0;
}

static Fv *fv_open(int w, int h)
{
    if (w <= 0 || h <= 0 || (w & 7) || (h & 7)) return NULL;
    Fv *s = calloc(1, sizeof(*s));
    if (!s) return NULL;
    s->width = w;
    s->height = h;
    s->mb_width = w / 8;
    s->mb_height = h / 8;
    size_t psz = (size_t)w * h;
    for (int p = 0; p < 3; p++)
        if (!(s->plane[0][p] = calloc(1, psz))) return NULL; /* leaks on OOM; the caller exits playback anyway */
    s->scratch = malloc((size_t)s->mb_width * s->mb_height * 192);
    s->mbmask = calloc(s->mb_width * s->mb_height, 1);
    s->dirty = malloc(s->mb_width * s->mb_height);
    if (!s->scratch || !s->mbmask || !s->dirty) return NULL;
    memset(s->dirty, 1, s->mb_width * s->mb_height);
    s->mvx = calloc(s->mb_width * s->mb_height, sizeof(int16_t));
    s->mvy = calloc(s->mb_width * s->mb_height, sizeof(int16_t));
    if (!s->mvx || !s->mvy) return NULL;

    for (int i = 0; i < 102; i++) {
        const int last = i >= 67;
        const int run = fv_intra_run[i];
        const int level = fv_intra_level[i];
        if (level > s->max_level[last][run]) s->max_level[last][run] = level;
        if (run > s->max_run[last][level]) s->max_run[last][level] = run;
    }
    for (int i = 0; i < 103; i++) {
        const int len = fv_intra_vlc[i][1];
        const int first = fv_intra_vlc[i][0] << (FV_VLC_BITS - len);
        for (int j = 0; j < 1 << (FV_VLC_BITS - len); j++) {
            s->vlc_index[first + j] = i;
            s->vlc_len[first + j] = len;
        }
        if (len <= 8)
            for (int j = 0; j < 1 << (8 - len); j++)
                s->vlc_fast[(first >> (FV_VLC_BITS - 8)) + j] = len << 8 | i;
    }
    return s;
}

static void fv_close(Fv *s)
{
    if (!s) return;
    for (int p = 0; p < 3; p++)
        free(s->plane[0][p]);
    free(s->scratch);
    free(s->mbmask);
    free(s->dirty);
    free(s->mvx);
    free(s->mvy);
    free(s);
}

/* Decode one packet (padded with >= 16 zero bytes). Returns the plane set index
 * holding the frame, or -1 on error. */
static int fv_decode(Fv *s, const uint8_t *data, int size)
{
    FvBits br = {data, size * 8, 0};
    unsigned p_frame, q;
    int dst = 0; /* single set of planes, decoded in place */
    int ret;

    if (size < 2 || (size & 1) || get_bits(&br, 1, &p_frame) < 0) return -1;
    if (!p_frame) {
        if (get_bits(&br, 6, &q) < 0) return -1;
        ret = decode_i_frame(s, &br, dst);
        memset(s->dirty, 1, s->mb_width * s->mb_height);
    } else {
        ret = decode_p_frame(s, &br, dst);
    }
    if (ret < 0) return -1;
    s->ref_index = dst;
    s->have_reference = 1;
    return dst;
}

static uint32_t rl32(FILE *f)
{
    uint8_t b[4];
    if (fread(b, 1, 4, f) != 4) return 0;
    return b[0] | (b[1] << 8) | (b[2] << 16) | ((uint32_t)b[3] << 24);
}
static unsigned rl16(FILE *f)
{
    uint8_t b[2];
    if (fread(b, 1, 2, f) != 2) return 0;
    return b[0] | (b[1] << 8);
}

/* Planes -> BGR555 straight into the top-screen framebuffer. Only the blocks that
 * changed since the last time the screen was written are converted (runs of
 * neighbouring blocks go through together); the rest of the picture is still in VRAM. */
ITCM_CODE __attribute__((target("arm"), noinline)) static void frame_to_bgr555(Fv *s, int idx, uint16_t *dst, int dw,
                                                                               int dh, int stride)
{
    const uint8_t *r = s->plane[idx][0], *g = s->plane[idx][1], *b = s->plane[idx][2];
    for (int by = 0; by < s->mb_height && by * 8 < dh; by++) {
        const int rows = dh - by * 8 < 8 ? dh - by * 8 : 8;
        uint8_t *const dirty = s->dirty + by * s->mb_width;
        for (int bx = 0; bx < s->mb_width;) {
            if (!dirty[bx]) {
                bx++;
                continue;
            }
            int end = bx;
            while (end < s->mb_width && dirty[end])
                dirty[end++] = 0;
            const int x0 = bx * 8, x1 = end * 8 < dw ? end * 8 : dw;
            bx = end;
            if (x1 <= x0) continue;
            for (int row = 0; row < rows; row++) {
                const size_t o = (size_t)(by * 8 + row) * s->width;
                const uint8_t *rr = r + o, *gr = g + o, *br = b + o;
                uint16_t *d = dst + (size_t)(by * 8 + row) * stride;
                int x = x0;
                if (!(((uintptr_t)d) & 2)) {
                    for (; x + 3 < x1; x += 4) {
                        const uint32_t rw = *(const uint32_t *)(rr + x) & 0xF8F8F8F8u;
                        const uint32_t gw = *(const uint32_t *)(gr + x) & 0xF8F8F8F8u;
                        const uint32_t bw = *(const uint32_t *)(br + x) & 0xF8F8F8F8u;
                        /* bytes 0,1 -> low word, bytes 2,3 -> high word */
                        const uint32_t lo = ((rw >> 3) & 0x1Fu) | ((rw << 5) & 0x1F0000u) | ((gw << 2) & 0x3E0u) |
                                            ((gw << 10) & 0x3E00000u) | ((bw << 7) & 0x7C00u) |
                                            ((bw << 15) & 0x7C000000u) | 0x80008000u;
                        const uint32_t hi = ((rw >> 19) & 0x1Fu) | ((rw >> 11) & 0x1F0000u) | ((gw >> 14) & 0x3E0u) |
                                            ((gw >> 6) & 0x3E00000u) | ((bw >> 9) & 0x7C00u) |
                                            ((bw >> 1) & 0x7C000000u) | 0x80008000u;
                        ((uint32_t *)(d + x))[0] = lo;
                        ((uint32_t *)(d + x))[1] = hi;
                    }
                }
                for (; x < x1; x++)
                    d[x] = 0x8000 | (rr[x] >> 3) | ((gr[x] >> 3) << 5) | ((br[x] >> 3) << 10);
            }
        }
    }
}

/* ---- audio: FastVideoDS ADPCM (IMA steps, own index adaptation, no rounding).
 * A 132-byte block is the 16-bit start sample, the 16-bit start step index and
 * 256 nibbles (low nibble first); a frame holds one block per channel. ---- */
#define FV_BLOCK_SAMPLES 256
#define FV_BLOCK_SIZE    132

static const int8_t adpcm_index[8] = {-3, -3, -2, -1, 2, 4, 6, 8};
static const int16_t adpcm_step[89] = {
    7,    8,     9,     10,    11,    12,    13,    14,    16,    17,    19,    21,    23,    25,   28,
    31,   34,    37,    41,    45,    50,    55,    60,    66,    73,    80,    88,    97,    107,  118,
    130,  143,   157,   173,   190,   209,   230,   253,   279,   307,   337,   371,   408,   449,  494,
    544,  598,   658,   724,   796,   876,   963,   1060,  1166,  1282,  1411,  1552,  1707,  1878, 2066,
    2272, 2499,  2749,  3024,  3327,  3660,  4026,  4428,  4871,  5358,  5894,  6484,  7132,  7845, 8630,
    9493, 10442, 11487, 12635, 13899, 15289, 16818, 18500, 20350, 22385, 24623, 27086, 29794, 32767};

ITCM_CODE static void adpcm_block(const uint8_t *src, int16_t *dst)
{
    int last = (int16_t)(src[0] | src[1] << 8);
    int index = src[2] | src[3] << 8;
    if (index > 88) index = 88;
    for (int i = 0; i < FV_BLOCK_SAMPLES; i++) {
        int nib = (src[4 + (i >> 1)] >> (4 * (i & 1))) & 15;
        int diff = (adpcm_step[index] * ((nib & 7) * 2 + 1)) >> 3;
        last = clip(nib & 8 ? last - diff : last + diff, -0x7FFF, 0x7FFF);
        index = clip(index + adpcm_index[nib & 7], 0, 88);
        dst[i] = last;
    }
}

/* Decode `blocks` frames of audio (channels interleaved per block) and push the
 * mono downmix to the sound stream. */
ITCM_CODE static void push_audio(const uint8_t *abuf, int blocks, int channels)
{
    int16_t l[FV_BLOCK_SAMPLES], r[FV_BLOCK_SAMPLES];
    for (int b = 0; b < blocks; b++) {
        const uint8_t *blk = abuf + (size_t)b * channels * FV_BLOCK_SIZE;
        adpcm_block(blk, l);
        if (channels > 1) {
            adpcm_block(blk + FV_BLOCK_SIZE, r);
            for (int i = 0; i < FV_BLOCK_SAMPLES; i++)
                l[i] = (l[i] + r[i]) >> 1;
        }
        snd_stream_push(l, FV_BLOCK_SAMPLES);
    }
}

int fv_play(const char *path)
{
    FILE *fp = fopen(path, "rb");
    if (!fp) return -1;

    uint8_t magic[4];
    if (fread(magic, 1, 4, fp) != 4 || memcmp(magic, "FVDS", 4) != 0) {
        fclose(fp);
        return -1;
    }
    unsigned w = rl16(fp), h = rl16(fp);
    unsigned fps_num = rl32(fp), fps_den = rl32(fp);
    unsigned arate = rl16(fp), achan = rl16(fp);
    unsigned nframes = rl32(fp), nkf = rl32(fp);
    if (!w || !h || !fps_num || !fps_den || nkf > (1u << 20)) {
        fclose(fp);
        return -1;
    }
    int audio = achan >= 1 && achan <= 2 && arate > 0;
    fseek(fp, 0x1C + (long)nkf * 8, SEEK_SET); /* skip the keyframe table */

    Fv *dec = fv_open((int)w, (int)h);
    if (!dec) {
        fv_close(dec);
        fclose(fp);
        return -1;
    }

    int dw = w < VID_DS_W ? (int)w : VID_DS_W;
    int dh = h < VID_DS_H ? (int)h : VID_DS_H;
    int vpf = (int)((60u * fps_den + fps_num / 2) / fps_num);
    if (vpf < 1) vpf = 1;

    uint8_t *pkt = NULL;
    int pkt_cap = 0;
    vid_ds_clear();
    uint8_t *abuf = NULL;
    int abuf_cap = 0;
    PbCtrl ctrl;
    if (audio) {
        snd_stream_start((int)arate);
        pb_init_audio(&ctrl, (int)nframes, (int)arate);
    } else {
        pb_init(&ctrl, (int)nframes);
    }

    for (unsigned i = 0; i < nframes; i++) {
        uint32_t field = rl32(fp);
        unsigned vlen = field & 0x1FFFF, ablocks = field >> 17;
        if (!vlen || (vlen & 3)) break;
        if ((int)vlen + 16 > pkt_cap) {
            uint8_t *nb = realloc(pkt, vlen + 16);
            if (!nb) break;
            pkt = nb;
            pkt_cap = vlen + 16;
        }
        if (fread(pkt, 1, vlen, fp) != vlen) break;
        memset(pkt + vlen, 0, 16);
        int abytes = (int)(ablocks * achan * FV_BLOCK_SIZE);
        if (audio && abytes > 0) {
            if (abytes > abuf_cap) {
                uint8_t *nb = realloc(abuf, abytes);
                if (!nb) break;
                abuf = nb;
                abuf_cap = abytes;
            }
            if (fread(abuf, 1, abytes, fp) != (size_t)abytes) break;
        } else {
            fseek(fp, abytes, SEEK_CUR);
        }

        int skip = pb_begin(&ctrl, (int)i, vpf);
        int idx = fv_decode(dec, pkt, (int)vlen); /* P-frames chain: always decode */
        if (idx < 0) break;
        if (!skip) {
            int stride;
            uint16_t *fb = vid_ds_lock_top(dw, dh, &stride);
            if (fb) frame_to_bgr555(dec, idx, fb, dw, dh, stride);
        }
        if (audio && abytes > 0) push_audio(abuf, (int)ablocks, (int)achan);
        pb_wait(&ctrl);
        if (ctrl.stop) break;
    }

    if (audio) snd_stream_stop();
    free(abuf);
    free(pkt);
    fv_close(dec);
    fclose(fp);
    vid_ds_clear();
    return 0;
}
