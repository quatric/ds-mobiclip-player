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

/* The motion vector section of a P frame: one vector per macroblock, each the median of its
 * neighbours plus an optional difference. Leaves the reader on the next 16-bit boundary. */
ITCM_CODE static int parse_vectors(const Fv *s, FvBits *br, int16_t *const mvx, int16_t *const mvy)
{
    {
        const int mw = s->mb_width;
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
    return 0;
}

ITCM_CODE static int decode_p_frame(Fv *s, FvBits *br, int dst)
{
    const int mb_count = s->mb_width * s->mb_height;
    const int ref = s->ref_index;
    int coeff[64];

    if (!s->have_reference) return -1;

    if (parse_vectors(s, br, s->mvx, s->mvy) < 0) return -1;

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

#ifdef ARM9
/* ---- GPU path: 256 pixel wide pictures ------------------------------------------------------
 *
 * The picture lives in VRAM as 16-bit colour (the format of the screen and of a texture). A P
 * frame is made in three steps that overlap with the next frame's work:
 *
 *   1. the motion vectors become a display list: every 8x8 block is a textured quad cut from the
 *      previous picture at its vector, and the blocks with a half-sample vector get a second pass
 *      from the neighbouring sample at half alpha (the 3D engine's 6-bit blend is the average the
 *      format specifies). The 3D engine renders it and display capture writes it into the bank
 *      of the new picture;
 *   2. the residual is decoded into small per-block deltas while the engine renders;
 *   3. once the capture is done the deltas are added to the captured prediction in VRAM.
 *
 * Three banks rotate: the picture being captured and finished (LCDC), the previous one that is the
 * texture of the pass in flight, and the one before that on screen. A block that no later step
 * touches costs the CPU nothing. Intra blocks and key frames are built on the CPU. */
#include <malloc.h>

#define GX_W             256
#define GX_H             192
#define GX_BIAS          2           /* edges sit 1/8 pixel inside a pixel row: the engine truncates screen positions */
#define GX_TEXPARAM      0x1ED00000u /* direct colour, 256x256, clamped, texture matrix off */

#define GXC4(a, b, c, d) ((u32)(a) | (u32)(b) << 8 | (u32)(c) << 16 | (u32)(d) << 24)
#define GX_XY(x, y)      ((u32)((x) & 0xFFFF) | (u32)(y) << 16)
enum {
    GXC_COLOR = 0x20,
    GXC_TEXCOORD = 0x22,
    GXC_VTX16 = 0x23,
    GXC_VTXXY = 0x25,
    GXC_POLYATTR = 0x29,
    GXC_TEXFMT = 0x2A,
    GXC_BEGIN = 0x40,
    GXC_END = 0x41,
};

static const struct {
    vu8 *cr;
    int cap;                                                                             /* DISPCAPCNT bank number */
} gx_bank[3] = {{(vu8 *)0x04000240, 0}, {(vu8 *)0x04000241, 1}, {(vu8 *)0x04000243, 3}}; /* VRAM A, B, D */
static u16 *const gx_lcdc[3] = {(u16 *)0x06800000, (u16 *)0x06820000, (u16 *)0x06860000};

/* A quad `w` pixels wide (a run of blocks that share a vector) at (x, y) sampling from (sx, sy). */
ITCM_CODE static u32 *gx_quad(u32 *d, int x, int y, int w, int sx, int sy)
{
    const int b1 = (y + 8 >= GX_H) ? 0 : GX_BIAS; /* the bottom of the screen cannot be pushed */
    const int x0 = x * 16, x1 = x0 + w * 16, y0 = y * 16 + GX_BIAS, y1 = y * 16 + 128 + b1;
    const int s0 = sx * 16, s1 = s0 + w * 16, t0 = sy * 16 + GX_BIAS, t1 = sy * 16 + 128 + b1;
    d[0] = GXC4(GXC_TEXCOORD, GXC_VTX16, GXC_TEXCOORD, GXC_VTXXY);
    d[1] = GX_XY(s0, t0);
    d[2] = GX_XY(x0, y0);
    d[3] = 0; /* z */
    d[4] = GX_XY(s0, t1);
    d[5] = GX_XY(x0, y1);
    d[6] = GXC4(GXC_TEXCOORD, GXC_VTXXY, GXC_TEXCOORD, GXC_VTXXY);
    d[7] = GX_XY(s1, t1);
    d[8] = GX_XY(x1, y1);
    d[9] = GX_XY(s1, t0);
    d[10] = GX_XY(x1, y0);
    return d + 11;
}

/* The display list of one P frame; returns its length in words and the number of rows below the
 * picture the texture must repeat (a vector may reach past the bottom edge). Neighbouring blocks
 * with the same vector are drawn as one wider quad. */
ITCM_CODE static int gx_build_dl(u32 *const d0, const Fv *s, const int16_t *mvx, const int16_t *mvy, int *need_rows)
{
    const int mw = s->mb_width, mh = s->mb_height;
    u32 *d = d0;
    int maxrow = 0, half = 0;

    *d++ = GXC4(GXC_POLYATTR, GXC_TEXFMT, GXC_COLOR, GXC_BEGIN);
    *d++ = 0x1F00C0; /* opaque, both faces */
    *d++ = GX_TEXPARAM;
    *d++ = 0x7FFF;
    *d++ = 1; /* quads */
    for (int by = 0, mb = 0; by < mh; by++)
        for (int bx = 0; bx < mw;) {
            const int vx = mvx[mb], vy = mvy[mb];
            int run = 1;
            while (bx + run < mw && mvx[mb + run] == vx && mvy[mb + run] == vy)
                run++;
            const int sy = by * 8 + (vy >> 1);
            const int row = sy + 7 + (vy & 1);
            if (row > maxrow) maxrow = row;
            half |= (vx | vy) & 1;
            d = gx_quad(d, bx * 8, by * 8, run * 8, bx * 8 + (vx >> 1), sy);
            bx += run;
            mb += run;
        }
    if (half) {
        *d++ = GXC4(GXC_END, GXC_POLYATTR, GXC_TEXFMT, GXC_COLOR);
        *d++ = 0x0F4080; /* alpha 15, depth test equal: the second sample at half weight */
        *d++ = GX_TEXPARAM;
        *d++ = 0x7FFF;
        *d++ = GXC4(GXC_BEGIN, 0, 0, 0);
        *d++ = 1;
        for (int by = 0, mb = 0; by < mh; by++)
            for (int bx = 0; bx < mw;) {
                const int vx = mvx[mb], vy = mvy[mb];
                int run = 1;
                while (bx + run < mw && mvx[mb + run] == vx && mvy[mb + run] == vy)
                    run++;
                if ((vx | vy) & 1)
                    d = gx_quad(d, bx * 8, by * 8, run * 8, bx * 8 + (vx >> 1) + (vx & 1),
                                by * 8 + (vy >> 1) + (vy & 1));
                bx += run;
                mb += run;
            }
    }
    *d++ = GXC4(GXC_END, 0, 0, 0);
    int need = maxrow - (GX_H - 1);
    *need_rows = need < 0 ? 0 : need > 256 - GX_H ? 256 - GX_H : need;
    return (int)(d - d0);
}

static inline int gx_idle(void)
{
    return !(DMA3_CR & DMA_BUSY) && !(GFX_STATUS & BIT(27)) && (GFX_STATUS & BIT(26));
}

static void gx_submit(const u32 *d, int words)
{
    DC_FlushRange(d, (u32)words * 4);
    DMA3_SRC = (u32)d;
    DMA3_DEST = (u32)&GFX_FIFO;
    DMA3_CR = DMA_FIFO | (u32)words;
}

/* The picture is swapped to the renderer at the next vblank, so a flush this late would sit out a
 * whole extra frame: wait for the start of the next one instead. */
static void gx_swap(void)
{
    while (!gx_idle())
        ;
    while (REG_VCOUNT >= 188)
        ;
    GFX_FLUSH = 0;
}

/* Bank roles when the picture m is being made: m captured, m-1 the texture, m-2 on screen. */
static void gx_map(int m)
{
    for (int b = 0; b < 3; b++) {
        const int age = ((m - b) % 3 + 3) % 3;
        *gx_bank[b].cr = age == 0 ? 0x80 : age == 1 ? 0x83 : 0x81;
    }
}

static void gx_capture(int m)
{
    REG_DISPCAPCNT = DCAP_ENABLE | DCAP_MODE(DCAP_MODE_A) | DCAP_BANK(gx_bank[m % 3].cap) |
                     DCAP_SIZE(DCAP_SIZE_256x192) | DCAP_SRC_A(DCAP_SRC_A_3DONLY);
}

static void gx_setup(void)
{
    vramSetBankA(VRAM_A_LCD);
    vramSetBankB(VRAM_B_LCD);
    vramSetBankD(VRAM_D_LCD);
    for (int b = 0; b < 3; b++) {
        u32 *p = (u32 *)gx_lcdc[b];
        for (int i = 0; i < 128 * 1024 / 4; i++)
            p[i] = 0x80008000; /* black, opaque */
    }
    videoSetMode(MODE_5_2D | DISPLAY_BG2_ACTIVE);
    REG_BG2CNT = (u16)BgSize_B16_256x256;
    REG_BG2PA = 256;
    REG_BG2PB = 0;
    REG_BG2PC = 0;
    REG_BG2PD = 256;
    REG_BG2X = 0;
    REG_BG2Y = 0;

    powerOn(POWER_3D_CORE | POWER_MATRIX);
    while (GFX_BUSY)
        ;
    GFX_STATUS |= 1 << 29; /* clear the command fifo */
    glResetMatrixStack();
    GFX_CONTROL = 0x9; /* textures and alpha blending */
    glClearColor(0, 0, 0, 31);
    glClearPolyID(63);
    glClearDepth(0x7FFF);
    glViewport(0, 0, 255, 191);
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    glOrthof32(0, 4096, 3072, 0, -4096, 4096);
    glMatrixMode(GL_TEXTURE);
    glLoadIdentity();
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();
}

static void gx_teardown(void)
{
    while (!gx_idle())
        ;
    while (REG_DISPCAPCNT & DCAP_ENABLE)
        ;
    REG_DISPCAPCNT = 0;
    powerOff(POWER_3D_CORE | POWER_MATRIX);
    vramSetBankB(VRAM_B_LCD);
    vramSetBankD(VRAM_D_LCD);
    vid_ds_init();
}

static const uint8_t gx_gx[16] = {0, 1, 0, 1, 4, 5, 4, 5, 0, 1, 0, 1, 4, 5, 4, 5};
static const uint8_t gx_gy[16] = {0, 0, 1, 1, 0, 0, 1, 1, 4, 4, 5, 5, 4, 4, 5, 5};

/* The macroblock data of a P frame. Intra blocks are built whole (mask bit 3). For the others only
 * the planes with a coded residual are kept, and of those only the groups of four samples that have
 * a coefficient: the four levels per group (gms is the bit mask of the groups present), which are
 * turned into sample deltas when they are added to the prediction. */
ITCM_CODE static int gx_parse_residual(Fv *s, FvBits *br, uint8_t *slots, uint8_t *mask, uint16_t *gms)
{
    static const uint8_t plane_order[3] = {1, 0, 2};
    const int mb_count = s->mb_width * s->mb_height;
    int coeff[64];
    for (int mb = 0; mb < mb_count; mb++) {
        uint8_t *const slot = slots + mb * 384;
        int intra;
        mask[mb] = 0;
        if ((intra = get_bit(br)) < 0) return -1;
        if (intra) {
            if (decode_dct(s, br, coeff) < 0) return -1;
            reconstruct_intra(slot + 64, NULL, 8, 0, 0, coeff, 1);
            if (decode_dct(s, br, coeff) < 0) return -1;
            reconstruct_intra(slot, slot + 64, 8, 0, 0, coeff, 0);
            if (decode_dct(s, br, coeff) < 0) return -1;
            reconstruct_intra(slot + 128, slot + 64, 8, 0, 0, coeff, 0);
            mask[mb] = 7 | 8;
        } else {
            for (int component = 0; component < 3; component++) {
                int coded;
                const int p = plane_order[component];
                if ((coded = get_bit(br)) < 0) return -1;
                if (!coded) continue;
                if (decode_dct(s, br, coeff) < 0) return -1;
                int16_t *o = (int16_t *)(slot + p * 128);
                unsigned gm = 0;
                for (int g = 0; g < 16; g++) {
                    const int c0 = coeff[g], c1 = coeff[16 + g], c2 = coeff[32 + g], c3 = coeff[48 + g];
                    if (!(c0 | c1 | c2 | c3)) continue;
                    gm |= 1u << g;
                    o[g * 4] = c0;
                    o[g * 4 + 1] = c1;
                    o[g * 4 + 2] = c2;
                    o[g * 4 + 3] = c3;
                }
                gms[mb * 3 + p] = gm;
                mask[mb] |= 1 << p;
            }
        }
    }
    return 0;
}

/* Add `c` (four levels of one group) to channel `sh` of the four samples. */
static inline void gx_add_group(u32 *v, const int16_t *c, int sh)
{
    const int r0 = c[0] * dequant[0] + 16, dct1 = c[1] * dequant[1];
    const int dct2 = c[2] * dequant[2], dct3 = c[3] * dequant[3];
    const int t0 = r0 + dct1, t2 = r0 - dct1;
    const int t1 = dct2 + dct3, t3 = dct2 - dct3;
    const int dl[4] = {(t0 + t1) >> 5, (t0 - t1) >> 5, (t2 + t3) >> 5, (t2 - t3) >> 5};
    for (int k = 0; k < 4; k++) {
        int ch = (int)((v[k] >> sh) & 31) + dl[k];
        ch = ch < 0 ? 0 : ch > 31 ? 31 : ch;
        v[k] = (v[k] & ~(31u << sh)) | (u32)ch << sh;
    }
}

/* Add the residual of every coded block to the captured prediction, in place. */
ITCM_CODE static void gx_finish_p(u16 *bank, const uint8_t *slots, const uint8_t *mask, const uint16_t *gms, int mbw,
                                  int mbh)
{
    for (int by = 0, mb = 0; by < mbh; by++)
        for (int bx = 0; bx < mbw; bx++, mb++) {
            const int m = mask[mb];
            if (!m) continue;
            u16 *const base = bank + by * 8 * GX_W + bx * 8;
            const uint8_t *sl = slots + mb * 384;
            if (m & 8) {
                u32 *row = (u32 *)base;
                const uint8_t *r = sl, *g = sl + 64, *b = sl + 128;
                for (int y = 0; y < 8; y++, row += GX_W / 2)
                    for (int xp = 0; xp < 4; xp++) {
                        const int i = y * 8 + xp * 2;
                        row[xp] = (0x8000u | (r[i] >> 3) | (g[i] >> 3) << 5 | (b[i] >> 3) << 10) |
                                  (0x8000u | (r[i + 1] >> 3) | (g[i + 1] >> 3) << 5 | (b[i + 1] >> 3) << 10) << 16;
                    }
                continue;
            }
            const unsigned g0 = gms[mb * 3], g1 = gms[mb * 3 + 1], g2 = gms[mb * 3 + 2];
            const unsigned any = (m & 1 ? g0 : 0) | (m & 2 ? g1 : 0) | (m & 4 ? g2 : 0);
            for (int g = 0; g < 16; g++) {
                if (!((any >> g) & 1)) continue;
                u16 *const px = base + gx_gy[g] * GX_W + gx_gx[g];
                u32 v[4] = {px[0], px[2], px[2 * GX_W], px[2 * GX_W + 2]};
                if ((m & 1) && ((g0 >> g) & 1)) gx_add_group(v, (const int16_t *)sl + g * 4, 0);
                if ((m & 2) && ((g1 >> g) & 1)) gx_add_group(v, (const int16_t *)(sl + 128) + g * 4, 5);
                if ((m & 4) && ((g2 >> g) & 1)) gx_add_group(v, (const int16_t *)(sl + 256) + g * 4, 10);
                px[0] = v[0];
                px[2] = v[1];
                px[2 * GX_W] = v[2];
                px[2 * GX_W + 2] = v[3];
            }
        }
}

/* A key frame was decoded into the planes: put it in the bank. */
ITCM_CODE static void gx_finish_i(u16 *bank, const Fv *s)
{
    const uint8_t *r = s->plane[0][0], *g = s->plane[0][1], *b = s->plane[0][2];
    u32 *d = (u32 *)bank;
    for (int i = 0; i < GX_W * GX_H; i += 2)
        *d++ = (0x8000u | (r[i] >> 3) | (g[i] >> 3) << 5 | (b[i] >> 3) << 10) |
               (0x8000u | (r[i + 1] >> 3) | (g[i + 1] >> 3) << 5 | (b[i + 1] >> 3) << 10) << 16;
}

static void gx_repeat_rows(u16 *bank, int rows)
{
    const u32 *src = (const u32 *)(bank + (GX_H - 1) * GX_W);
    for (int r = 0; r < rows; r++) {
        u32 *dst = (u32 *)(bank + (GX_H + r) * GX_W);
        for (int i = 0; i < GX_W / 2; i++)
            dst[i] = src[i];
    }
}

typedef struct {
    uint8_t *pkt, *abuf;
    int pkt_cap, abuf_cap, vlen, ablocks;
    FvBits br; /* where the macroblock data starts */
    int valid, is_p, need_rows;
} GxFrame;

#ifdef FV_GPU_VERIFY
/* Decode the same packet on the CPU and count the pixels that differ from the bank. */
static int gx_verify(Fv *ref, const GxFrame *f, const u16 *bank)
{
    if (fv_decode(ref, f->pkt, f->vlen) < 0) return -1;
    const uint8_t *r = ref->plane[0][0], *g = ref->plane[0][1], *b = ref->plane[0][2];
    int bad = 0;
    for (int i = 0; i < GX_W * GX_H; i++) {
        const u16 want = 0x8000 | (r[i] >> 3) | (g[i] >> 3) << 5 | (b[i] >> 3) << 10;
        if (bank[i] != want) bad++;
    }
    return bad;
}
#endif

static int fv_play_gpu(FILE *fp, Fv *dec, unsigned nframes, int vpf, int audio, unsigned arate, unsigned achan,
                       unsigned fps_num, unsigned fps_den)
{
    const int mbc = dec->mb_width * dec->mb_height;
    GxFrame fr[2] = {{0}, {0}};
    int16_t *mv[2][2];
    uint8_t *const slots = malloc((size_t)mbc * 384);
    uint8_t *const mask = calloc(mbc, 1);
    uint16_t *const gms = calloc((size_t)mbc * 3, sizeof(uint16_t));
    u32 *const dl = memalign(32, (size_t)(2 * mbc * 11 + 32) * 4);
    for (int i = 0; i < 2; i++) {
        mv[i][0] = calloc(mbc, sizeof(int16_t));
        mv[i][1] = calloc(mbc, sizeof(int16_t));
    }
    if (!slots || !mask || !gms || !dl || !mv[0][0] || !mv[0][1] || !mv[1][0] || !mv[1][1]) return -1;
#ifdef FV_GPU_VERIFY
    Fv *const ref = fv_open(dec->width, dec->height);
    long verify_bad = 0;
    int verify_frames = 0, verify_first = -1;
#endif

    /* the picture advances once per vblank pair, 1/59.83 s each: play the sound at the same pace */
    unsigned rate = arate;
    if (audio) rate = (unsigned)((unsigned long long)arate * 59826 * fps_den / (1000ull * vpf * fps_num));
    PbCtrl ctrl;
    if (audio) {
        snd_stream_start((int)rate);
        pb_init_audio(&ctrl, (int)nframes, (int)rate);
    } else {
        pb_init(&ctrl, (int)nframes);
    }
    gx_setup();

    int ret = 0;
#ifdef SYNC_DEBUG
    unsigned long long st[7] = {0}; /* read+vectors, residual parse, audio, capture wait, finish, pace, swap+vblank */
    unsigned tq;
#define ST_MARK(i) (st[i] += cpuGetTiming() - tq, tq = cpuGetTiming())
#else
#define ST_MARK(i) ((void)0)
#endif
    for (int m = 0; m < (int)nframes + 2 && !ctrl.stop; m++) {
        GxFrame *const cur = &fr[m & 1], *const prev = &fr[(m + 1) & 1];
        const int16_t *const mvx = mv[m & 1][0], *const mvy = mv[m & 1][1];
        cur->valid = 0;
        pb_begin(&ctrl, m, vpf);
#ifdef SYNC_DEBUG
        tq = cpuGetTiming();
#endif

        /* 1. read frame m; for a P frame its vectors become the display list, sent to the engine now */
        if (m < (int)nframes) {
            uint8_t b4[4];
            if (fread(b4, 1, 4, fp) != 4) break;
            const uint32_t field = b4[0] | b4[1] << 8 | b4[2] << 16 | (uint32_t)b4[3] << 24;
            const unsigned vlen = field & 0x1FFFF, ablocks = field >> 17;
            if (!vlen || (vlen & 3)) break;
            if ((int)vlen + 16 > cur->pkt_cap) {
                uint8_t *nb = realloc(cur->pkt, vlen + 16);
                if (!nb) break;
                cur->pkt = nb;
                cur->pkt_cap = vlen + 16;
            }
            if (fread(cur->pkt, 1, vlen, fp) != vlen) break;
            memset(cur->pkt + vlen, 0, 16);
            const int abytes = (int)(ablocks * achan * FV_BLOCK_SIZE);
            cur->ablocks = audio ? (int)ablocks : 0;
            if (audio && abytes > 0) {
                if (abytes > cur->abuf_cap) {
                    uint8_t *nb = realloc(cur->abuf, abytes);
                    if (!nb) break;
                    cur->abuf = nb;
                    cur->abuf_cap = abytes;
                }
                if (fread(cur->abuf, 1, abytes, fp) != (size_t)abytes) break;
            } else {
                fseek(fp, abytes, SEEK_CUR);
            }
            cur->vlen = (int)vlen;
            cur->br = (FvBits){cur->pkt, (int)vlen * 8, 0};
            unsigned p_frame, q;
            if (get_bits(&cur->br, 1, &p_frame) < 0) break;
            cur->is_p = (int)p_frame;
            cur->valid = 1;
            if (p_frame) {
                if (m == 0 || parse_vectors(dec, &cur->br, (int16_t *)mvx, (int16_t *)mvy) < 0) break;
                const int words = gx_build_dl(dl, dec, mvx, mvy, &cur->need_rows);
                gx_submit(dl, words);
            } else {
                if (get_bits(&cur->br, 6, &q) < 0) break;
                cur->need_rows = 0;
            }
        }

        ST_MARK(0);

        /* 2. frame m-1: decode its residual while the engine renders it, then finish it in its bank */
        if (prev->valid) {
            u16 *const bank = gx_lcdc[(m - 1) % 3];
            if (prev->is_p) {
                if (gx_parse_residual(dec, &prev->br, slots, mask, gms) < 0) {
                    ret = -1;
                    break;
                }
            } else if (decode_i_frame(dec, &prev->br, 0) < 0) {
                ret = -1;
                break;
            }
            ST_MARK(1);
            if (prev->ablocks) push_audio(prev->abuf, prev->ablocks, (int)achan);
            ST_MARK(2);
            if (prev->is_p) {
                while (REG_DISPCAPCNT & DCAP_ENABLE)
                    ;
                ST_MARK(3);
                gx_finish_p(bank, slots, mask, gms, dec->mb_width, dec->mb_height);
            } else {
                gx_finish_i(bank, dec);
            }
            ST_MARK(4);
            if (cur->valid) gx_repeat_rows(bank, cur->need_rows);
#ifdef FV_GPU_VERIFY
            {
                const int bad = gx_verify(ref, prev, bank);
                verify_frames++;
                if (bad) {
                    verify_bad += bad;
                    if (verify_first < 0) verify_first = m - 1;
                }
                if (m - 1 == 0 || (m - 1) % 60 == 0 || m == (int)nframes + 1)
                    iprintf("verify f%d: %d bad, total %ld in %d frames (first bad %d)\n", m - 1, bad < 0 ? -1 : bad,
                            verify_bad, verify_frames, verify_first);
            }
#endif
        }

        /* 3. pace to the sound, send the picture to the renderer, and cross the vblank it lands on */
#ifdef SYNC_DEBUG
        if (m == SYNC_STOP) {
            const int n = m ? m : 1;
            iprintf("rd%d res%d aud%d cap%d fin%d ms/f\n", (int)(st[0] * 1000 / BUS_CLOCK / n),
                    (int)(st[1] * 1000 / BUS_CLOCK / n), (int)(st[2] * 1000 / BUS_CLOCK / n),
                    (int)(st[3] * 1000 / BUS_CLOCK / n), (int)(st[4] * 1000 / BUS_CLOCK / n));
            iprintf("pace%d swap%d ms/f\n", (int)(st[5] * 1000 / BUS_CLOCK / n), (int)(st[6] * 1000 / BUS_CLOCK / n));
        }
#endif
        pb_wait(&ctrl);
        ST_MARK(5);
        if (ctrl.stop) break;
        if (cur->valid && cur->is_p) gx_swap();
        swiWaitForVBlank();
        ST_MARK(6);
        gx_map(m);
        if (cur->valid && cur->is_p) gx_capture(m);
    }

    if (audio) snd_stream_stop();
#ifdef FV_GPU_HOLD
    for (;;)
        swiWaitForVBlank(); /* debug: leave the last picture on the screen */
#endif
    gx_teardown();
    for (int i = 0; i < 2; i++) {
        free(fr[i].pkt);
        free(fr[i].abuf);
        free(mv[i][0]);
        free(mv[i][1]);
    }
    free(slots);
    free(mask);
    free(gms);
    free(dl);
#ifdef FV_GPU_VERIFY
    fv_close(ref);
#endif
    return ret;
}
#endif /* ARM9 */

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

#if defined(ARM9) && !defined(FV_NO_GPU)
    if (w == GX_W && h == GX_H && vpf >= 2) {
        const int r = fv_play_gpu(fp, dec, nframes, vpf, audio, arate, achan, fps_num, fps_den);
        fv_close(dec);
        fclose(fp);
        return r;
    }
#endif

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
