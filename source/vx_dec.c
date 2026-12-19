/* Standalone ActImagine/MobiClip DS (.vx) video decoder.
 * Ported from mobipeg libavcodec/vx.c. FFmpeg infra replaced by mobi_bits.h
 * (BitReader + exp-Golomb) and a small flat-table CAVLC VLC reader. */
#include <stdlib.h>
#include <string.h>
#ifdef ARM9
#include <nds.h>
#else
#define ITCM_CODE
#endif
#include <stdint.h>
#include <limits.h>

#include "vx_dec.h"
#include "mobi_bits.h"
#include "vx_cavlc_vlc.h"

#define FFMAX(a, b) ((a) > (b) ? (a) : (b))
#define FFMIN(a, b) ((a) < (b) ? (a) : (b))

static inline int av_clip_uint8(int x)
{
    return x < 0 ? 0 : (x > 255 ? 255 : x);
}

/* ---- variable-length VLC (flat table sized to each table's max length) ---- */
typedef struct {
    uint8_t len, sym;
} VxEnt;
typedef struct {
    int maxlen;
    VxEnt *tab;
} VxVlc;

static void vxvlc_build(VxVlc *v, const int8_t *len, const int8_t *bits, int n)
{
    int maxlen = 0;
    for (int i = 0; i < n; i++)
        if (len[i] > maxlen) maxlen = len[i];
    v->maxlen = maxlen;
    v->tab = calloc((size_t)1 << maxlen, sizeof(VxEnt));
    for (int i = 0; i < n; i++) {
        int L = len[i];
        if (L <= 0) continue;
        unsigned base = (unsigned)(uint8_t)bits[i] << (maxlen - L);
        int cnt = 1 << (maxlen - L);
        for (int k = 0; k < cnt; k++) {
            v->tab[base + k].len = L;
            v->tab[base + k].sym = i;
        }
    }
}

/* returns symbol, or -1 on invalid code */
ITCM_CODE static int vxvlc_get(BitReader *b, const VxVlc *v)
{
    unsigned idx = br_peek(b, v->maxlen);
    VxEnt e = v->tab[idx];
    if (e.len == 0) return -1;
    b->pos += e.len;
    return e.sym;
}

static const uint8_t coeff_token_table_index[17] = {0, 0, 1, 1, 2, 2, 2, 2, 3, 3, 3, 3, 3, 3, 3, 3, 3};

static int vlc_ready = 0;
static VxVlc vx_coeff_token[4];
static VxVlc vx_total_zeros[16];
static VxVlc vx_run[7];
static VxVlc vx_run7;

static void vx_vlc_init(void)
{
    if (vlc_ready) return;
    for (int i = 0; i < 4; i++)
        vxvlc_build(&vx_coeff_token[i], vx_coeff_token_len[i], vx_coeff_token_bits[i], 68);
    for (int i = 1; i <= 15; i++)
        vxvlc_build(&vx_total_zeros[i], vx_total_zeros_tabs[i].len, vx_total_zeros_tabs[i].bits,
                    vx_total_zeros_tabs[i].n);
    for (int i = 1; i <= 6; i++)
        vxvlc_build(&vx_run[i], vx_run_tabs[i].len, vx_run_tabs[i].bits, vx_run_tabs[i].n);
    vxvlc_build(&vx_run7, vx_run7_len, vx_run7_bits, 15);
    vlc_ready = 1;
}

/* ---- tables ---- */
static const uint16_t quant4x4_tab[6][3] = {
    {0x0A, 0x0D, 0x10}, {0x0B, 0x0E, 0x12}, {0x0D, 0x10, 0x14},
    {0x0E, 0x12, 0x17}, {0x10, 0x14, 0x19}, {0x12, 0x17, 0x1D},
};
static const uint8_t residu_mask_new_tab[32] = {
    0x00, 0x08, 0x04, 0x02, 0x01, 0x1F, 0x0F, 0x0A, 0x05, 0x0C, 0x03, 0x10, 0x0E, 0x0D, 0x0B, 0x07,
    0x09, 0x06, 0x1E, 0x1B, 0x1A, 0x1D, 0x17, 0x15, 0x18, 0x12, 0x11, 0x1C, 0x14, 0x13, 0x16, 0x19,
};
static const uint8_t zigzag_scan[16] = {
    0 * 4 + 0, 1 * 4 + 0, 0 * 4 + 1, 0 * 4 + 2, 1 * 4 + 1, 2 * 4 + 0, 3 * 4 + 0, 2 * 4 + 1,
    1 * 4 + 2, 0 * 4 + 3, 1 * 4 + 3, 2 * 4 + 2, 3 * 4 + 1, 3 * 4 + 2, 2 * 4 + 3, 3 * 4 + 3,
};
static const int cavlc_suffix_limit[7] = {0, 3, 6, 12, 24, 48, 0x8000};

typedef struct {
    int x, y, w, h;
} MBlock;
typedef struct {
    int x, y;
} MV;

typedef struct {
    uint8_t *data[3];
    int linesize[3];
} VXPic;

typedef struct {
    BitReader *gb;
    int width, height;
    const uint16_t *qtab;
    int qz[16]; /* dequantiser for each coefficient in coding (zigzag) order */
    VXPic dst;
    const VXPic *refs[3];
    uint8_t *coeff_y;
    int coeff_y_stride;
    uint8_t *coeff_uv;
    int coeff_uv_stride;
    MV *vectors;
    int vectors_stride;
    int mbd; /* the macroblock being decoded is not a plain copy of the previous picture */
} VXDecCtx;

static int mid_pred3(int a, int b, int c)
{
    return FFMAX(FFMIN(a, b), FFMIN(FFMAX(a, b), c));
}

/* Plane 0 is luma, 1/2 are chroma at half size. The old version divided by a
 * run-time "step" (1 or 2) in every pixel access, which is a library call on the
 * ARM9; a shift does the same. A negative coordinate (the row/column above or to
 * the left of the picture) wraps to the last one, as before. */
static inline int px_get(const uint8_t *data, int linesize, int width, int height, int plane, int x, int y)
{
    int sh = plane ? 1 : 0;
    int cx = x < 0 ? (width >> sh) - 1 : x >> sh;
    int cy = y < 0 ? (height >> sh) - 1 : y >> sh;
    return data[cy * linesize + cx];
}
static inline void px_set(uint8_t *data, int linesize, int plane, int x, int y, int val)
{
    int sh = plane ? 1 : 0;
    data[(y >> sh) * linesize + (x >> sh)] = val;
}
static inline int dst_get(VXDecCtx *c, int plane, int x, int y)
{
    return px_get(c->dst.data[plane], c->dst.linesize[plane], c->width, c->height, plane, x, y);
}
static inline void dst_set(VXDecCtx *c, int plane, int x, int y, int val)
{
    px_set(c->dst.data[plane], c->dst.linesize[plane], plane, x, y, val);
}

static inline int coeff_y_get(VXDecCtx *c, int x, int y)
{
    int cx = (x < 0) ? -1 : x / 4, cy = (y < 0) ? -1 : y / 4;
    return c->coeff_y[(cy + 1) * c->coeff_y_stride + (cx + 1)];
}
static inline void coeff_y_set(VXDecCtx *c, int x, int y, int val)
{
    c->coeff_y[(y / 4 + 1) * c->coeff_y_stride + (x / 4 + 1)] = val;
}
static inline int coeff_uv_get(VXDecCtx *c, int x, int y)
{
    int cx = (x < 0) ? -1 : x / 8, cy = (y < 0) ? -1 : y / 8;
    return c->coeff_uv[(cy + 1) * c->coeff_uv_stride + (cx + 1)];
}
static inline void coeff_uv_set(VXDecCtx *c, int x, int y, int val)
{
    c->coeff_uv[(y / 8 + 1) * c->coeff_uv_stride + (x / 8 + 1)] = val;
}

/* ---- 4x4 intra prediction ---- */
ITCM_CODE static void pred4x4_vertical(VXDecCtx *c, int x, int y)
{
    for (int j = 0; j < 4; j++)
        for (int i = 0; i < 4; i++)
            dst_set(c, 0, x + i, y + j, dst_get(c, 0, x + i, y - 1));
}
ITCM_CODE static void pred4x4_horizontal(VXDecCtx *c, int x, int y)
{
    for (int j = 0; j < 4; j++) {
        int v = dst_get(c, 0, x - 1, y + j);
        for (int i = 0; i < 4; i++)
            dst_set(c, 0, x + i, y + j, v);
    }
}
ITCM_CODE static void pred4x4_128_dc(VXDecCtx *c, int x, int y)
{
    for (int j = 0; j < 4; j++)
        for (int i = 0; i < 4; i++)
            dst_set(c, 0, x + i, y + j, 128);
}
ITCM_CODE static void pred4x4_top_dc(VXDecCtx *c, int x, int y)
{
    int dc = 2;
    for (int i = 0; i < 4; i++)
        dc += dst_get(c, 0, x + i, y - 1);
    dc /= 4;
    for (int j = 0; j < 4; j++)
        for (int i = 0; i < 4; i++)
            dst_set(c, 0, x + i, y + j, dc);
}
ITCM_CODE static void pred4x4_left_dc(VXDecCtx *c, int x, int y)
{
    int dc = 2;
    for (int j = 0; j < 4; j++)
        dc += dst_get(c, 0, x - 1, y + j);
    dc /= 4;
    for (int j = 0; j < 4; j++)
        for (int i = 0; i < 4; i++)
            dst_set(c, 0, x + i, y + j, dc);
}
ITCM_CODE static void pred4x4_dc(VXDecCtx *c, int x, int y)
{
    int dc = 4;
    for (int i = 0; i < 4; i++)
        dc += dst_get(c, 0, x + i, y - 1);
    for (int j = 0; j < 4; j++)
        dc += dst_get(c, 0, x - 1, y + j);
    dc /= 8;
    for (int j = 0; j < 4; j++)
        for (int i = 0; i < 4; i++)
            dst_set(c, 0, x + i, y + j, dc);
}
ITCM_CODE static void pred4x4_down_left(VXDecCtx *c, int x, int y)
{
    int t[8], p[7];
    for (int i = 0; i < 8; i++)
        t[i] = dst_get(c, 0, x + i, y - 1);
    p[0] = (t[0] + 2 * t[1] + t[2] + 2) >> 2;
    p[1] = (t[1] + 2 * t[2] + t[3] + 2) >> 2;
    p[2] = (t[2] + 2 * t[3] + t[4] + 2) >> 2;
    p[3] = (t[3] + 2 * t[4] + t[5] + 2) >> 2;
    p[4] = (t[4] + 2 * t[5] + t[6] + 2) >> 2;
    p[5] = (t[5] + 2 * t[6] + t[7] + 2) >> 2;
    p[6] = (t[6] + 3 * t[7] + 2) >> 2;
    for (int j = 0; j < 4; j++)
        for (int i = 0; i < 4; i++)
            dst_set(c, 0, x + i, y + j, p[i + j]);
}
ITCM_CODE static void pred4x4_down_right(VXDecCtx *c, int x, int y)
{
    int l[4], t[4], lt, p[7];
    lt = dst_get(c, 0, x - 1, y - 1);
    for (int i = 0; i < 4; i++)
        t[i] = dst_get(c, 0, x + i, y - 1);
    for (int j = 0; j < 4; j++)
        l[j] = dst_get(c, 0, x - 1, y + j);
    p[0] = (l[3] + 2 * l[2] + l[1] + 2) >> 2;
    p[1] = (l[2] + 2 * l[1] + l[0] + 2) >> 2;
    p[2] = (l[1] + 2 * l[0] + lt + 2) >> 2;
    p[3] = (l[0] + 2 * lt + t[0] + 2) >> 2;
    p[4] = (lt + 2 * t[0] + t[1] + 2) >> 2;
    p[5] = (t[0] + 2 * t[1] + t[2] + 2) >> 2;
    p[6] = (t[1] + 2 * t[2] + t[3] + 2) >> 2;
    for (int j = 0; j < 4; j++)
        for (int i = 0; i < 4; i++)
            dst_set(c, 0, x + i, y + j, p[3 + i - j]);
}
ITCM_CODE static void pred4x4_vertical_right(VXDecCtx *c, int x, int y)
{
    int l[3], t[4], lt, p[10];
    lt = dst_get(c, 0, x - 1, y - 1);
    for (int i = 0; i < 4; i++)
        t[i] = dst_get(c, 0, x + i, y - 1);
    for (int j = 0; j < 3; j++)
        l[j] = dst_get(c, 0, x - 1, y + j);
    p[0] = (l[0] + 2 * l[1] + l[2] + 2) >> 2;
    p[1] = (lt + 2 * l[0] + l[1] + 2) >> 2;
    p[2] = (l[0] + 2 * lt + t[0] + 2) >> 2;
    p[3] = (lt + t[0] + 1) >> 1;
    p[4] = (lt + 2 * t[0] + t[1] + 2) >> 2;
    p[5] = (t[0] + t[1] + 1) >> 1;
    p[6] = (t[0] + 2 * t[1] + t[2] + 2) >> 2;
    p[7] = (t[1] + t[2] + 1) >> 1;
    p[8] = (t[1] + 2 * t[2] + t[3] + 2) >> 2;
    p[9] = (t[2] + t[3] + 1) >> 1;
    for (int j = 0; j < 4; j++)
        for (int i = 0; i < 4; i++)
            dst_set(c, 0, x + i, y + j, p[3 + 2 * i - j]);
}
ITCM_CODE static void pred4x4_horizontal_down(VXDecCtx *c, int x, int y)
{
    int l[4], t[3], lt, p[10];
    lt = dst_get(c, 0, x - 1, y - 1);
    for (int i = 0; i < 3; i++)
        t[i] = dst_get(c, 0, x + i, y - 1);
    for (int j = 0; j < 4; j++)
        l[j] = dst_get(c, 0, x - 1, y + j);
    p[0] = (t[0] + 2 * t[1] + t[2] + 2) >> 2;
    p[1] = (lt + 2 * t[0] + t[1] + 2) >> 2;
    p[2] = (l[0] + 2 * lt + t[0] + 2) >> 2;
    p[3] = (lt + l[0] + 1) >> 1;
    p[4] = (lt + 2 * l[0] + l[1] + 2) >> 2;
    p[5] = (l[0] + l[1] + 1) >> 1;
    p[6] = (l[0] + 2 * l[1] + l[2] + 2) >> 2;
    p[7] = (l[1] + l[2] + 1) >> 1;
    p[8] = (l[1] + 2 * l[2] + l[3] + 2) >> 2;
    p[9] = (l[2] + l[3] + 1) >> 1;
    for (int j = 0; j < 4; j++)
        for (int i = 0; i < 4; i++)
            dst_set(c, 0, x + i, y + j, p[3 - i + 2 * j]);
}
ITCM_CODE static void pred4x4_vertical_left(VXDecCtx *c, int x, int y)
{
    int t[7], p[10];
    for (int i = 0; i < 7; i++)
        t[i] = dst_get(c, 0, x + i, y - 1);
    p[0] = (t[0] + t[1] + 1) >> 1;
    p[1] = (t[0] + 2 * t[1] + t[2] + 2) >> 2;
    p[2] = (t[1] + t[2] + 1) >> 1;
    p[3] = (t[1] + 2 * t[2] + t[3] + 2) >> 2;
    p[4] = (t[2] + t[3] + 1) >> 1;
    p[5] = (t[2] + 2 * t[3] + t[4] + 2) >> 2;
    p[6] = (t[3] + t[4] + 1) >> 1;
    p[7] = (t[3] + 2 * t[4] + t[5] + 2) >> 2;
    p[8] = (t[4] + t[5] + 1) >> 1;
    p[9] = (t[4] + 2 * t[5] + t[6] + 2) >> 2;
    for (int j = 0; j < 4; j++)
        for (int i = 0; i < 4; i++)
            dst_set(c, 0, x + i, y + j, p[2 * i + j]);
}
ITCM_CODE static void pred4x4_horizontal_up(VXDecCtx *c, int x, int y)
{
    int l[4], p[7];
    for (int j = 0; j < 4; j++)
        l[j] = dst_get(c, 0, x - 1, y + j);
    p[0] = (l[0] + l[1] + 1) >> 1;
    p[1] = (l[0] + 2 * l[1] + l[2] + 2) >> 2;
    p[2] = (l[1] + l[2] + 1) >> 1;
    p[3] = (l[1] + 2 * l[2] + l[3] + 2) >> 2;
    p[4] = (l[2] + l[3] + 1) >> 1;
    p[5] = (l[2] + 2 * l[3] + l[3] + 2) >> 2;
    p[6] = l[3];
    for (int j = 0; j < 4; j++)
        for (int i = 0; i < 4; i++)
            dst_set(c, 0, x + i, y + j, p[FFMIN(i + 2 * j, 6)]);
}

ITCM_CODE static int predict_notile_uv(VXDecCtx *c, MBlock b);

ITCM_CODE static int predict4(VXDecCtx *c, MBlock block)
{
    int cache[5][5];
    for (int j = 0; j < 5; j++)
        for (int i = 0; i < 5; i++)
            cache[j][i] = 9;
    for (int y2 = 0; y2 < block.h / 4; y2++) {
        for (int x2 = 0; x2 < block.w / 4; x2++) {
            int mode = FFMIN(cache[1 + y2 - 1][1 + x2], cache[1 + y2][1 + x2 - 1]);
            if (mode == 9) mode = 2;
            if (!br_get1(c->gb)) {
                int val = br_get(c->gb, 3);
                mode = val + (val >= mode ? 1 : 0);
            }
            cache[1 + y2][1 + x2] = mode;
            int dx = block.x + x2 * 4, dy = block.y + y2 * 4;
            switch (mode) {
            case 0:
                pred4x4_vertical(c, dx, dy);
                break;
            case 1:
                pred4x4_horizontal(c, dx, dy);
                break;
            case 2:
                if (dx != 0 && dy != 0)
                    pred4x4_dc(c, dx, dy);
                else if (dx != 0)
                    pred4x4_left_dc(c, dx, dy);
                else if (dy != 0)
                    pred4x4_top_dc(c, dx, dy);
                else
                    pred4x4_128_dc(c, dx, dy);
                break;
            case 3:
                pred4x4_down_left(c, dx, dy);
                break;
            case 4:
                pred4x4_down_right(c, dx, dy);
                break;
            case 5:
                pred4x4_vertical_right(c, dx, dy);
                break;
            case 6:
                pred4x4_horizontal_down(c, dx, dy);
                break;
            case 7:
                pred4x4_vertical_left(c, dx, dy);
                break;
            case 8:
                pred4x4_horizontal_up(c, dx, dy);
                break;
            default:
                return -1;
            }
        }
    }
    return predict_notile_uv(c, block);
}

ITCM_CODE static void predict_dc(VXDecCtx *c, MBlock b, int plane)
{
    int dc = 128;
    if (b.x != 0 && b.y != 0) {
        int sx = b.w / 2, sy = b.h / 2;
        for (int i = 0; i < b.w; i++)
            sx += dst_get(c, plane, b.x + i, b.y - 1);
        for (int i = 0; i < b.h; i++)
            sy += dst_get(c, plane, b.x - 1, b.y + i);
        dc = ((sx / b.w) + (sy / b.h) + 1) / 2;
    } else if (b.x == 0 && b.y != 0) {
        int sx = b.w / 2;
        for (int i = 0; i < b.w; i++)
            sx += dst_get(c, plane, b.x + i, b.y - 1);
        dc = sx / b.w;
    } else if (b.x != 0 && b.y == 0) {
        int sy = b.h / 2;
        for (int i = 0; i < b.h; i++)
            sy += dst_get(c, plane, b.x - 1, b.y + i);
        dc = sy / b.h;
    }
    int sh = plane ? 1 : 0;
    uint8_t *d = c->dst.data[plane] + (b.y >> sh) * c->dst.linesize[plane] + (b.x >> sh);
    for (int j = 0; j < b.h >> sh; j++, d += c->dst.linesize[plane])
        memset(d, dc, b.w >> sh);
}
ITCM_CODE static void predict_horizontal(VXDecCtx *c, MBlock b, int plane)
{
    int sh = plane ? 1 : 0, ls = c->dst.linesize[plane];
    uint8_t *d = c->dst.data[plane] + (b.y >> sh) * ls + (b.x >> sh);
    for (int j = 0; j < b.h >> sh; j++, d += ls)
        memset(d, dst_get(c, plane, b.x - 1, b.y + (j << sh)), b.w >> sh);
}
ITCM_CODE static void predict_vertical(VXDecCtx *c, MBlock b, int plane)
{
    int sh = plane ? 1 : 0, ls = c->dst.linesize[plane];
    uint8_t *d = c->dst.data[plane] + (b.y >> sh) * ls + (b.x >> sh);
    for (int i = 0; i < b.w >> sh; i++)
        for (int j = 0; j < b.h >> sh; j++)
            d[j * ls + i] = (uint8_t)dst_get(c, plane, b.x + (i << sh), b.y - 1);
}
ITCM_CODE static void predict_plane_intern(VXDecCtx *c, MBlock b, int plane)
{
    int step = plane ? 2 : 1;
    if (b.w == step && b.h == step) return;
    if (b.w == step && b.h > step) {
        int top = dst_get(c, plane, b.x, b.y - 1), bot = dst_get(c, plane, b.x, b.y + b.h - 1);
        dst_set(c, plane, b.x, b.y + b.h / 2 - 1, (top + bot) / 2);
        MBlock up = {b.x, b.y, b.w, b.h / 2}, down = {b.x, b.y + b.h / 2, b.w, b.h / 2};
        predict_plane_intern(c, up, plane);
        predict_plane_intern(c, down, plane);
    } else if (b.w > step && b.h == step) {
        int left = dst_get(c, plane, b.x - 1, b.y), right = dst_get(c, plane, b.x + b.w - 1, b.y);
        dst_set(c, plane, b.x + b.w / 2 - 1, b.y, (left + right) / 2);
        MBlock l = {b.x, b.y, b.w / 2, b.h}, r = {b.x + b.w / 2, b.y, b.w / 2, b.h};
        predict_plane_intern(c, l, plane);
        predict_plane_intern(c, r, plane);
    } else {
        int bl = dst_get(c, plane, b.x - 1, b.y + b.h - 1), tr = dst_get(c, plane, b.x + b.w - 1, b.y - 1);
        int br = dst_get(c, plane, b.x + b.w - 1, b.y + b.h - 1);
        int bc = (bl + br) / 2, cr = (tr + br) / 2;
        dst_set(c, plane, b.x + b.w / 2 - 1, b.y + b.h - 1, bc);
        dst_set(c, plane, b.x + b.w - 1, b.y + b.h / 2 - 1, cr);
        int wbig = (b.w == 4 * step || b.w == 16 * step), hbig = (b.h == 4 * step || b.h == 16 * step);
        int cc;
        if (wbig != hbig) {
            int cl = dst_get(c, plane, b.x - 1, b.y + b.h / 2 - 1);
            cc = (cl + cr) / 2;
        } else {
            int tc = dst_get(c, plane, b.x + b.w / 2 - 1, b.y - 1);
            cc = (tc + bc) / 2;
        }
        dst_set(c, plane, b.x + b.w / 2 - 1, b.y + b.h / 2 - 1, cc);
        MBlock ul = {b.x, b.y, b.w / 2, b.h / 2}, ur = {b.x + b.w / 2, b.y, b.w / 2, b.h / 2};
        MBlock dl = {b.x, b.y + b.h / 2, b.w / 2, b.h / 2}, dr = {b.x + b.w / 2, b.y + b.h / 2, b.w / 2, b.h / 2};
        predict_plane_intern(c, ul, plane);
        predict_plane_intern(c, ur, plane);
        predict_plane_intern(c, dl, plane);
        predict_plane_intern(c, dr, plane);
    }
}
ITCM_CODE static void predict_plane(VXDecCtx *c, MBlock b, int plane, int param)
{
    int bl = dst_get(c, plane, b.x - 1, b.y + b.h - 1), tr = dst_get(c, plane, b.x + b.w - 1, b.y - 1);
    int px = (bl + tr + 1) / 2 + param;
    dst_set(c, plane, b.x + b.w - 1, b.y + b.h - 1, px);
    predict_plane_intern(c, b, plane);
}
ITCM_CODE static int predict_mb_plane(VXDecCtx *c, MBlock b)
{
    int p;
    p = br_get_se(c->gb);
    if (p < -(1 << 16) || p >= (1 << 16)) return -1;
    predict_plane(c, b, 0, p * 2);
    p = br_get_se(c->gb);
    if (p < -(1 << 16) || p >= (1 << 16)) return -1;
    predict_plane(c, b, 1, p * 2);
    p = br_get_se(c->gb);
    if (p < -(1 << 16) || p >= (1 << 16)) return -1;
    predict_plane(c, b, 2, p * 2);
    return 0;
}
ITCM_CODE static int predict_notile_uv(VXDecCtx *c, MBlock b)
{
    int mode = br_get_ue(c->gb);
    switch (mode) {
    case 0:
        predict_dc(c, b, 1);
        predict_dc(c, b, 2);
        break;
    case 1:
        predict_horizontal(c, b, 1);
        predict_horizontal(c, b, 2);
        break;
    case 2:
        predict_vertical(c, b, 1);
        predict_vertical(c, b, 2);
        break;
    case 3:
        predict_plane(c, b, 1, 0);
        predict_plane(c, b, 2, 0);
        break;
    default:
        return -1;
    }
    return 0;
}
ITCM_CODE static int predict_notile(VXDecCtx *c, MBlock b)
{
    int mode = br_get_ue(c->gb);
    switch (mode) {
    case 0:
        predict_vertical(c, b, 0);
        break;
    case 1:
        predict_horizontal(c, b, 0);
        break;
    case 2:
        predict_dc(c, b, 0);
        break;
    case 3:
        predict_plane(c, b, 0, 0);
        break;
    default:
        return -1;
    }
    return predict_notile_uv(c, b);
}

static int mv_in_bounds(VXDecCtx *c, MBlock b, MV v)
{
    return !(b.x + v.x < 0 || b.x + v.x + b.w > c->width || b.y + v.y < 0 || b.y + v.y + b.h > c->height);
}
ITCM_CODE static int predict_inter(VXDecCtx *c, MBlock b, MV pred_vec, int has_delta, const VXPic *ref)
{
    MV vec = pred_vec;
    if (!ref || !ref->data[0]) return -1;
    if (has_delta) {
        vec.x += br_get_se(c->gb);
        vec.y += br_get_se(c->gb);
    }
    if (!mv_in_bounds(c, b, vec)) return -1;
    if ((vec.x | vec.y) || ref != c->refs[0]) c->mbd = 1;
    c->vectors[(b.y / 16 + 1) * c->vectors_stride + (b.x / 16 + 1)] = vec;
    /* The vector is inside the picture, so this is a plain rectangle copy; chroma
     * rectangles start at half the luma coordinates. */
    for (int plane = 0; plane < 3; plane++) {
        int sh = plane ? 1 : 0, ls = ref->linesize[plane], dls = c->dst.linesize[plane];
        const uint8_t *src = ref->data[plane] + ((b.y + vec.y) >> sh) * ls + ((b.x + vec.x) >> sh);
        uint8_t *d = c->dst.data[plane] + (b.y >> sh) * dls + (b.x >> sh);
        const int bw = b.w >> sh;
        if (!(((uintptr_t)src | (uintptr_t)d | (uintptr_t)ls | (uintptr_t)dls | (uintptr_t)bw) & 3)) {
            for (int j = 0; j < b.h >> sh; j++, src += ls, d += dls)
                for (int k = 0; k < (bw >> 2); k++)
                    ((uint32_t *)d)[k] = ((const uint32_t *)src)[k];
        } else {
            for (int j = 0; j < b.h >> sh; j++, src += ls, d += dls)
                memcpy(d, src, bw);
        }
    }
    return 0;
}
ITCM_CODE static int predict_inter_dc(VXDecCtx *c, MBlock b)
{
    MV vec;
    int dcy, dcu, dcv;
    const VXPic *ref = c->refs[0];
    vec.x = br_get_se(c->gb);
    vec.y = br_get_se(c->gb);
    if (!ref || !ref->data[0]) return -1;
    if (!mv_in_bounds(c, b, vec)) return -1;
    dcy = br_get_se(c->gb);
    if (dcy < -(1 << 16) || dcy >= (1 << 16)) return -1;
    dcy *= 2;
    dcu = br_get_se(c->gb);
    if (dcu < -(1 << 16) || dcu >= (1 << 16)) return -1;
    dcu *= 2;
    dcv = br_get_se(c->gb);
    if (dcv < -(1 << 16) || dcv >= (1 << 16)) return -1;
    dcv *= 2;
    int dc[3] = {dcy, dcu, dcv};
    for (int plane = 0; plane < 3; plane++) {
        int sh = plane ? 1 : 0, ls = ref->linesize[plane], dls = c->dst.linesize[plane];
        const uint8_t *src = ref->data[plane] + ((b.y + vec.y) >> sh) * ls + ((b.x + vec.x) >> sh);
        uint8_t *d = c->dst.data[plane] + (b.y >> sh) * dls + (b.x >> sh);
        for (int j = 0; j < b.h >> sh; j++, src += ls, d += dls)
            for (int i = 0; i < b.w >> sh; i++)
                d[i] = av_clip_uint8(src[i] + dc[plane]);
    }
    return 0;
}

ITCM_CODE static void idct_add(VXDecCtx *c, int x, int y, int plane, const int *dctv)
{
    int sh = plane ? 1 : 0, ls = c->dst.linesize[plane];
    uint8_t *d = c->dst.data[plane] + (y >> sh) * ls + (x >> sh);
    int dct[16];
    for (int i = 0; i < 16; i++) {
        int v = dctv[i];
        dct[zigzag_scan[i]] = v ? v * c->qz[i] : 0;
    }
    /* Often only the DC is coded: the transform then adds one constant to the block. */
    int ac = 0;
    for (int i = 1; i < 16; i++)
        ac |= dctv[i];
    if (!ac) {
        int add = (dct[0] + (1 << 5)) >> 6;
        for (int j = 0; j < 4; j++, d += ls)
            for (int i = 0; i < 4; i++)
                d[i] = av_clip_uint8(d[i] + add);
        return;
    }
    dct[0] += 1 << 5;
    for (int i = 0; i < 4; i++) {
        int z0 = dct[i + 4 * 0] + dct[i + 4 * 2], z1 = dct[i + 4 * 0] - dct[i + 4 * 2];
        int z2 = (dct[i + 4 * 1] >> 1) - dct[i + 4 * 3], z3 = dct[i + 4 * 1] + (dct[i + 4 * 3] >> 1);
        dct[i + 4 * 0] = z0 + z3;
        dct[i + 4 * 1] = z1 + z2;
        dct[i + 4 * 2] = z1 - z2;
        dct[i + 4 * 3] = z0 - z3;
    }
    for (int i = 0; i < 4; i++) {
        int z0 = dct[0 + 4 * i] + dct[2 + 4 * i], z1 = dct[0 + 4 * i] - dct[2 + 4 * i];
        int z2 = (dct[1 + 4 * i] >> 1) - dct[3 + 4 * i], z3 = dct[1 + 4 * i] + (dct[3 + 4 * i] >> 1);
        d[i] = av_clip_uint8(d[i] + ((z0 + z3) >> 6));
        d[ls + i] = av_clip_uint8(d[ls + i] + ((z1 + z2) >> 6));
        d[2 * ls + i] = av_clip_uint8(d[2 * ls + i] + ((z1 - z2) >> 6));
        d[3 * ls + i] = av_clip_uint8(d[3 * ls + i] + ((z0 - z3) >> 6));
    }
}

ITCM_CODE static int decode_residu_cavlc(VXDecCtx *c, int x, int y, int nc, int plane)
{
    BitReader *gb = c->gb;
    int coeff_token, total_coeff, trailing_ones, zeros_left;
    int level[16] = {0};
    int wpos = 15;
    if (nc < 0 || nc > 16) return -1;
    coeff_token = vxvlc_get(gb, &vx_coeff_token[coeff_token_table_index[nc]]);
    if (coeff_token < 0) return -1;
    trailing_ones = coeff_token & 3;
    total_coeff = coeff_token >> 2;
    if (total_coeff == 0) return 0;
    if (total_coeff > 16) return -1;
    if (total_coeff == 16)
        zeros_left = 0;
    else {
        zeros_left = vxvlc_get(gb, &vx_total_zeros[total_coeff]);
        if (zeros_left < 0) return -1;
        wpos -= (16 - (total_coeff + zeros_left));
    }
    {
        int suffix_length = 0, to = total_coeff, trailing = trailing_ones;
        while (1) {
            int val;
            if (trailing > 0) {
                trailing--;
                val = br_get1(gb) ? -1 : 1;
            } else {
                int level_prefix = 0, level_suffix, level_code;
                while (br_get1(gb) == 0) {
                    level_prefix++;
                    if (level_prefix > 32) return -1;
                }
                if (level_prefix == 15)
                    level_suffix = br_get(gb, 11);
                else
                    level_suffix = suffix_length ? br_get(gb, suffix_length) : 0;
                level_code = (level_prefix << suffix_length) + level_suffix + 1;
                if (level_code > cavlc_suffix_limit[suffix_length + 1]) suffix_length++;
                if (br_get1(gb)) level_code = -level_code;
                val = level_code;
            }
            if (wpos < 0) return -1;
            level[wpos--] = val;
            to--;
            if (to == 0) break;
            if (zeros_left != 0) {
                int run_before;
                if (zeros_left < 7)
                    run_before = vxvlc_get(gb, &vx_run[zeros_left]);
                else
                    run_before = vxvlc_get(gb, &vx_run7);
                if (run_before < 0) return -1;
                zeros_left -= run_before;
                wpos -= run_before;
            }
        }
    }
    idct_add(c, x, y, plane, level);
    return total_coeff;
}

ITCM_CODE static int decode_residu_blocks(VXDecCtx *c, MBlock b)
{
    for (int y = 0; y < b.h; y += 8) {
        for (int x = 0; x < b.w; x += 8) {
            int idx = br_get_ue(c->gb), mask, r;
            if (idx < 0 || idx > 0x1F) return -1;
            mask = residu_mask_new_tab[idx];
            if (mask & 1) {
                int nc = (coeff_y_get(c, b.x + x - 1, b.y + y) + coeff_y_get(c, b.x + x, b.y + y - 1) + 1) / 2;
                r = decode_residu_cavlc(c, b.x + x, b.y + y, nc, 0);
                if (r < 0) return r;
                coeff_y_set(c, b.x + x, b.y + y, r);
            } else
                coeff_y_set(c, b.x + x, b.y + y, 0);
            if (mask & 2) {
                int nc = (coeff_y_get(c, b.x + x + 4 - 1, b.y + y) + coeff_y_get(c, b.x + x + 4, b.y + y - 1) + 1) / 2;
                r = decode_residu_cavlc(c, b.x + x + 4, b.y + y, nc, 0);
                if (r < 0) return r;
                coeff_y_set(c, b.x + x + 4, b.y + y, r);
            } else
                coeff_y_set(c, b.x + x + 4, b.y + y, 0);
            if (mask & 4) {
                int nc = (coeff_y_get(c, b.x + x - 1, b.y + y + 4) + coeff_y_get(c, b.x + x, b.y + y + 4 - 1) + 1) / 2;
                r = decode_residu_cavlc(c, b.x + x, b.y + y + 4, nc, 0);
                if (r < 0) return r;
                coeff_y_set(c, b.x + x, b.y + y + 4, r);
            } else
                coeff_y_set(c, b.x + x, b.y + y + 4, 0);
            if (mask & 8) {
                int nc =
                    (coeff_y_get(c, b.x + x + 4 - 1, b.y + y + 4) + coeff_y_get(c, b.x + x + 4, b.y + y + 4 - 1) + 1) /
                    2;
                r = decode_residu_cavlc(c, b.x + x + 4, b.y + y + 4, nc, 0);
                if (r < 0) return r;
                coeff_y_set(c, b.x + x + 4, b.y + y + 4, r);
            } else
                coeff_y_set(c, b.x + x + 4, b.y + y + 4, 0);
            if (mask & 16) {
                int nc = (coeff_uv_get(c, b.x + x - 1, b.y + y) + coeff_uv_get(c, b.x + x, b.y + y - 1) + 1) / 2;
                int ru = decode_residu_cavlc(c, b.x + x, b.y + y, nc, 1);
                if (ru < 0) return ru;
                int rv = decode_residu_cavlc(c, b.x + x, b.y + y, nc, 2);
                if (rv < 0) return rv;
                coeff_uv_set(c, b.x + x, b.y + y, (ru + rv + 1) / 2);
            } else
                coeff_uv_set(c, b.x + x, b.y + y, 0);
        }
    }
    return 0;
}

ITCM_CODE static void clear_total_coeff(VXDecCtx *c, MBlock b)
{
    for (int y = 0; y < b.h; y += 8)
        for (int x = 0; x < b.w; x += 8) {
            coeff_y_set(c, b.x + x, b.y + y, 0);
            coeff_y_set(c, b.x + x, b.y + y + 4, 0);
            coeff_y_set(c, b.x + x + 4, b.y + y, 0);
            coeff_y_set(c, b.x + x + 4, b.y + y + 4, 0);
            coeff_uv_set(c, b.x + x, b.y + y, 0);
        }
}

static MBlock half_left(MBlock b)
{
    return (MBlock){b.x, b.y, b.w / 2, b.h};
}
static MBlock half_right(MBlock b)
{
    return (MBlock){b.x + b.w / 2, b.y, b.w / 2, b.h};
}
static MBlock half_up(MBlock b)
{
    return (MBlock){b.x, b.y, b.w, b.h / 2};
}
static MBlock half_down(MBlock b)
{
    return (MBlock){b.x, b.y + b.h / 2, b.w, b.h / 2};
}

ITCM_CODE static int decode_mb(VXDecCtx *c, MBlock b, MV pred_vec)
{
    int mode = br_get_ue(c->gb), ret;
    /* everything but a zero-vector copy of the previous picture (modes 0 and 2 only split) changes the pixels */
    if (mode >= 0 && mode < 32 && ((0x00FFBD88u >> mode) & 1)) c->mbd = 1;
    switch (mode) {
    case 0:
        if (b.w == 2) return -1;
        if ((ret = decode_mb(c, half_left(b), pred_vec)) < 0) return ret;
        if ((ret = decode_mb(c, half_right(b), pred_vec)) < 0) return ret;
        if (b.w == 8 && b.h >= 8) clear_total_coeff(c, b);
        break;
    case 1:
        if ((ret = predict_inter(c, b, pred_vec, 0, c->refs[0])) < 0) return ret;
        if (b.w >= 8 && b.h >= 8) clear_total_coeff(c, b);
        break;
    case 2:
        if (b.h == 2) return -1;
        if ((ret = decode_mb(c, half_up(b), pred_vec)) < 0) return ret;
        if ((ret = decode_mb(c, half_down(b), pred_vec)) < 0) return ret;
        if (b.w >= 8 && b.h == 8) clear_total_coeff(c, b);
        break;
    case 3:
        if ((ret = predict_inter_dc(c, b)) < 0) return ret;
        if (b.w >= 8 && b.h >= 8) clear_total_coeff(c, b);
        break;
    case 4:
        if ((ret = predict_inter(c, b, pred_vec, 1, c->refs[0])) < 0) return ret;
        if (b.w >= 8 && b.h >= 8) clear_total_coeff(c, b);
        break;
    case 5:
        if ((ret = predict_inter(c, b, pred_vec, 1, c->refs[1])) < 0) return ret;
        if (b.w >= 8 && b.h >= 8) clear_total_coeff(c, b);
        break;
    case 6:
        if ((ret = predict_inter(c, b, pred_vec, 1, c->refs[2])) < 0) return ret;
        if (b.w >= 8 && b.h >= 8) clear_total_coeff(c, b);
        break;
    case 7:
        if ((ret = predict_mb_plane(c, b)) < 0) return ret;
        if (b.w >= 8 && b.h >= 8) clear_total_coeff(c, b);
        break;
    case 8:
        if (b.w == 2) return -1;
        if ((ret = decode_mb(c, half_left(b), pred_vec)) < 0) return ret;
        if ((ret = decode_mb(c, half_right(b), pred_vec)) < 0) return ret;
        if ((ret = decode_residu_blocks(c, b)) < 0) return ret;
        break;
    case 9:
        if ((ret = predict_inter(c, b, pred_vec, 0, c->refs[1])) < 0) return ret;
        if (b.w >= 8 && b.h >= 8) clear_total_coeff(c, b);
        break;
    case 10:
        if ((ret = predict_inter_dc(c, b)) < 0) return ret;
        if ((ret = decode_residu_blocks(c, b)) < 0) return ret;
        break;
    case 11:
        if ((ret = predict_notile(c, b)) < 0) return ret;
        if (b.w >= 8 && b.h >= 8) clear_total_coeff(c, b);
        break;
    case 12:
        if ((ret = predict_inter(c, b, pred_vec, 0, c->refs[0])) < 0) return ret;
        if ((ret = decode_residu_blocks(c, b)) < 0) return ret;
        break;
    case 13:
        if (b.h == 2) return -1;
        if ((ret = decode_mb(c, half_up(b), pred_vec)) < 0) return ret;
        if ((ret = decode_mb(c, half_down(b), pred_vec)) < 0) return ret;
        if ((ret = decode_residu_blocks(c, b)) < 0) return ret;
        break;
    case 14:
        if ((ret = predict_inter(c, b, pred_vec, 0, c->refs[2])) < 0) return ret;
        if (b.w >= 8 && b.h >= 8) clear_total_coeff(c, b);
        break;
    case 15:
        if ((ret = predict4(c, b)) < 0) return ret;
        if (b.w >= 8 && b.h >= 8) clear_total_coeff(c, b);
        break;
    case 16:
        if ((ret = predict_inter(c, b, pred_vec, 1, c->refs[0])) < 0) return ret;
        if ((ret = decode_residu_blocks(c, b)) < 0) return ret;
        break;
    case 17:
        if ((ret = predict_inter(c, b, pred_vec, 1, c->refs[1])) < 0) return ret;
        if ((ret = decode_residu_blocks(c, b)) < 0) return ret;
        break;
    case 18:
        if ((ret = predict_inter(c, b, pred_vec, 1, c->refs[2])) < 0) return ret;
        if ((ret = decode_residu_blocks(c, b)) < 0) return ret;
        break;
    case 19:
        if ((ret = predict4(c, b)) < 0) return ret;
        if ((ret = decode_residu_blocks(c, b)) < 0) return ret;
        break;
    case 20:
        if ((ret = predict_inter(c, b, pred_vec, 0, c->refs[1])) < 0) return ret;
        if ((ret = decode_residu_blocks(c, b)) < 0) return ret;
        break;
    case 21:
        if ((ret = predict_inter(c, b, pred_vec, 0, c->refs[2])) < 0) return ret;
        if ((ret = decode_residu_blocks(c, b)) < 0) return ret;
        break;
    case 22:
        if ((ret = predict_notile(c, b)) < 0) return ret;
        if ((ret = decode_residu_blocks(c, b)) < 0) return ret;
        break;
    case 23:
        if ((ret = predict_mb_plane(c, b)) < 0) return ret;
        if ((ret = decode_residu_blocks(c, b)) < 0) return ret;
        break;
    default:
        return -1;
    }
    return 0;
}

static int vx_calc_qtab(int quantizer, uint16_t qtab[3])
{
    if (quantizer < 12 || quantizer > 161) return -1;
    int qx = quantizer % 6, qy = quantizer / 6;
    for (int i = 0; i < 3; i++)
        qtab[i] = quant4x4_tab[qx][i] << qy;
    return 0;
}

/* ===================================================================== */

struct VXDecoder {
    int width, height;
    uint16_t qtab[3];
    /* 4-frame ring of YUV420P planes (linesize == plane width, needed for the
     * negative-coord wraparound in px_get). */
    uint8_t *plane[4][3];
    int written[4];
    int cur;
    /* persistent scratch */
    uint8_t *coeff_y, *coeff_uv;
    MV *vectors;
    int coeff_y_stride, coeff_uv_stride, vectors_stride;
    uint8_t *bitstream;
    int bitstream_cap;
    uint8_t *rgb;
    uint8_t *dirty; /* per 16x16 macroblock of the last frame: 1 = differs from the previous picture */
    int mb_w;
    BitReader last_gb; /* reader state right after the video bits (for audio) */
};

VXDecoder *vx_open(int width, int height, int quantizer)
{
    if (width & 15 || height & 15) return NULL;
    VXDecoder *d = calloc(1, sizeof(*d));
    if (!d) return NULL;
    d->width = width;
    d->height = height;
    if (vx_calc_qtab(quantizer, d->qtab) < 0) {
        free(d);
        return NULL;
    }
    vx_vlc_init();
    for (int i = 0; i < 4; i++) {
        d->plane[i][0] = malloc(width * height);
        d->plane[i][1] = malloc((width / 2) * (height / 2));
        d->plane[i][2] = malloc((width / 2) * (height / 2));
        if (!d->plane[i][0] || !d->plane[i][1] || !d->plane[i][2]) {
            vx_close(d);
            return NULL;
        }
    }
    d->coeff_y_stride = width / 4 + 1;
    d->coeff_uv_stride = width / 8 + 1;
    d->vectors_stride = width / 16 + 2;
    d->coeff_y = malloc((size_t)(height / 4 + 1) * d->coeff_y_stride);
    d->coeff_uv = malloc((size_t)(height / 8 + 1) * d->coeff_uv_stride);
    d->vectors = malloc((size_t)(height / 16 + 1) * d->vectors_stride * sizeof(MV));
    d->rgb = malloc((size_t)width * height * 3);
    d->mb_w = width / 16;
    d->dirty = malloc((size_t)d->mb_w * (height / 16));
    if (d->dirty) memset(d->dirty, 1, (size_t)d->mb_w * (height / 16));
    if (!d->dirty || !d->coeff_y || !d->coeff_uv || !d->vectors || !d->rgb) {
        vx_close(d);
        return NULL;
    }
    return d;
}

void vx_close(VXDecoder *d)
{
    if (!d) return;
    for (int i = 0; i < 4; i++)
        for (int p = 0; p < 3; p++)
            free(d->plane[i][p]);
    free(d->dirty);
    free(d->coeff_y);
    free(d->coeff_uv);
    free(d->vectors);
    free(d->bitstream);
    free(d->rgb);
    free(d);
}

uint8_t *vx_dirty(VXDecoder *d, int *mb_w)
{
    *mb_w = d->mb_w;
    return d->dirty;
}

int vx_width(VXDecoder *d)
{
    return d->width;
}
int vx_height(VXDecoder *d)
{
    return d->height;
}

/* Expose the bit reader state right after the last decoded video frame's bits,
 * so the audio decoder can continue reading AFrames from the same (bswapped)
 * bitstream. Valid until the next vx_decode() call. */
void vx_get_bits(VXDecoder *d, const uint8_t **buf, int *pos, int *size_bits)
{
    *buf = d->last_gb.buf;
    *pos = d->last_gb.pos;
    *size_bits = d->last_gb.size_bits;
}

static int vx_decode_impl(VXDecoder *d, const uint8_t *data, int size, uint8_t *planes[3])
{
    int w = d->width, h = d->height;
    int padded = ((size + 1) & ~1) + 8;
    if (padded > d->bitstream_cap) {
        uint8_t *nb = realloc(d->bitstream, padded);
        if (!nb) return -1;
        d->bitstream = nb;
        d->bitstream_cap = padded;
    }
    {
        /* swap each pair of bytes, four at a time when the source is word aligned */
        int i = 0;
        if (!((uintptr_t)data & 3) && !((uintptr_t)d->bitstream & 3))
            for (; i + 3 < size; i += 4) {
                const uint32_t v = *(const uint32_t *)(data + i);
                *(uint32_t *)(d->bitstream + i) = ((v & 0x00FF00FFu) << 8) | ((v >> 8) & 0x00FF00FFu);
            }
        for (; i + 1 < size; i += 2) {
            d->bitstream[i] = data[i + 1];
            d->bitstream[i + 1] = data[i];
        }
    }
    if (size & 1) {
        d->bitstream[size - 1] = 0;
        d->bitstream[size] = data[size - 1];
    }
    memset(d->bitstream + ((size + 1) & ~1), 0, padded - ((size + 1) & ~1));

    /* current reconstruction frame; zeroed like the reference. */
    VXPic dst;
    for (int p = 0; p < 3; p++) {
        dst.data[p] = d->plane[d->cur][p];
        dst.linesize[p] = p ? w / 2 : w;
    }
    /* Every mode of a valid stream writes each block it codes in full, so the planes are not cleared. */

    VXPic refs[3];
    for (int i = 0; i < 3; i++) {
        int slot = ((d->cur - 1 - i) % 4 + 4) % 4;
        if (d->written[slot]) {
            for (int p = 0; p < 3; p++) {
                refs[i].data[p] = d->plane[slot][p];
                refs[i].linesize[p] = p ? w / 2 : w;
            }
        } else {
            refs[i].data[0] = refs[i].data[1] = refs[i].data[2] = NULL;
        }
    }

    BitReader gb;
    br_init(&gb, d->bitstream, (size + 1) & ~1);

    VXDecCtx c;
    memset(&c, 0, sizeof(c));
    c.gb = &gb;
    c.width = w;
    c.height = h;
    c.qtab = d->qtab;
    for (int i = 0; i < 16; i++)
        c.qz[i] = d->qtab[(zigzag_scan[i] & 1) + ((zigzag_scan[i] >> 2) & 1)];
    c.dst = dst;
    for (int i = 0; i < 3; i++)
        c.refs[i] = refs[i].data[0] ? &refs[i] : NULL;
    c.coeff_y = d->coeff_y;
    c.coeff_y_stride = d->coeff_y_stride;
    c.coeff_uv = d->coeff_uv;
    c.coeff_uv_stride = d->coeff_uv_stride;
    c.vectors = d->vectors;
    c.vectors_stride = d->vectors_stride;
    memset(c.coeff_y, 0, (size_t)(h / 4 + 1) * c.coeff_y_stride);
    memset(c.coeff_uv, 0, (size_t)(h / 8 + 1) * c.coeff_uv_stride);
    memset(c.vectors, 0, (size_t)(h / 16 + 1) * c.vectors_stride * sizeof(MV));

    for (int y = 0; y < h; y += 16) {
        for (int x = 0; x < w; x += 16) {
            MBlock b = {x, y, 16, 16};
            int by = y / 16, bx = x / 16;
            MV left = c.vectors[(by + 1) * c.vectors_stride + (bx + 0)];
            MV above = c.vectors[(by + 0) * c.vectors_stride + (bx + 1)];
            MV aboveright = c.vectors[(by + 0) * c.vectors_stride + (bx + 2)];
            MV pred_vec = {mid_pred3(left.x, above.x, aboveright.x), mid_pred3(left.y, above.y, aboveright.y)};
            if (br_left(&gb) < 0) return -1;
            c.mbd = 0;
            if (decode_mb(&c, b, pred_vec) < 0) return -1;
            d->dirty[by * d->mb_w + bx] = (uint8_t)c.mbd;
        }
    }
    d->written[d->cur] = 1;
    d->last_gb = gb; /* audio AFrames continue from here (same bswapped buffer) */

    for (int p = 0; p < 3; p++)
        planes[p] = dst.data[p];
    d->cur = (d->cur + 1) % 4;
    return 0;
}

int vx_decode_yuv(VXDecoder *d, const uint8_t *data, int size, const uint8_t *planes[3])
{
    uint8_t *pl[3];
    if (vx_decode_impl(d, data, size, pl) < 0) return -1;
    for (int p = 0; p < 3; p++)
        planes[p] = pl[p];
    return 0;
}

const uint8_t *vx_decode(VXDecoder *d, const uint8_t *data, int size)
{
    int w = d->width, h = d->height;
    uint8_t *pl[3];
    if (vx_decode_impl(d, data, size, pl) < 0) return NULL;
    /* YUV420P -> RGB24 (VX YCoCg-style; see vx_yuv_to_rgb24) */
    uint8_t *Y = pl[0], *U = pl[1], *V = pl[2];
    for (int y = 0; y < h; y++) {
        const uint8_t *ly = Y + y * w, *lu = U + (y >> 1) * (w / 2), *lv = V + (y >> 1) * (w / 2);
        uint8_t *o = d->rgb + (size_t)y * w * 3;
        for (int x = 0; x < w; x++, o += 3) {
            int yy = ly[x], cu = lu[x >> 1] - 128, cv = lv[x >> 1] - 128;
            o[0] = av_clip_uint8(yy + 2 * cv);
            o[1] = av_clip_uint8(yy - (cu >> 1) - cv);
            o[2] = av_clip_uint8(yy + 2 * cu);
        }
    }
    return d->rgb;
}
