/* See clip.h. Frame-stepper over MODS / VX / RVID / Flipnote, RGB24 output. */
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <ctype.h>
#include "clip.h"
#include "mobi_dec.h"
#include "vx_dec.h"
#include "flipnote.h"

typedef enum { CK_NONE, CK_MODS, CK_VX, CK_RVID, CK_FLIP } CKind;

struct Clip {
    CKind kind;
    int w, h, fps_num, fps_den, loops;
    FILE *fp;
    uint8_t *rgb; /* owned (MODS/RVID); NULL for VX/FLIP */

    /* MODS */
    MobiDecoder *mdec;
    int dw, dh;
    unsigned nframes;
    long frame_data_end, first;
    unsigned fidx;
    uint8_t *chunk;
    int ccap;

    /* VX */
    VXDecoder *vdec;

    /* RVID */
    uint16_t *frame;
    uint8_t *cbuf;
    uint32_t *offs, *sizes;
    int frame_px, frame_bytes, compressed, bmpMode;
    uint32_t rvframes;

    /* FLIP */
    Flipnote *flip;
    int fcount;
};

static unsigned rl16(FILE *f)
{
    int a = fgetc(f), b = fgetc(f);
    return (a & 0xFF) | ((b & 0xFF) << 8);
}
static unsigned rl32(FILE *f)
{
    unsigned a = rl16(f), b = rl16(f);
    return a | (b << 16);
}
static inline uint8_t clamp8(int v)
{
    return v < 0 ? 0 : (v > 255 ? 255 : (uint8_t)v);
}

static void ext_of(const char *name, char *e)
{
    const char *dot = strrchr(name, '.');
    e[0] = 0;
    if (!dot) return;
    for (int i = 0; i < 5 && dot[1 + i]; i++)
        e[i] = tolower((unsigned char)dot[1 + i]), e[i + 1] = 0;
}

/* ---- MODS ---- */
static void mods_frame_to_rgb(const MoFrame *f, uint8_t *rgb, int dw, int dh)
{
    const uint8_t *Y = f->data[0], *P1 = f->data[1], *P2 = f->data[2];
    int ls0 = f->linesize[0], ls1 = f->linesize[1], ls2 = f->linesize[2];
    for (int y = 0; y < dh; y++) {
        const uint8_t *yr = Y + y * ls0, *c1 = P1 + (y >> 1) * ls1, *c2 = P2 + (y >> 1) * ls2;
        uint8_t *d = rgb + (size_t)y * dw * 3;
        for (int x = 0; x < dw; x++, d += 3) {
            int yy = yr[x], a = c1[x >> 1] - 128, b = c2[x >> 1] - 128, r, g, bl;
            if (!f->moflex) {
                int t = yy - a;
                r = t + b;
                g = yy + a;
                bl = t - b;
            } else {
                r = yy + ((91881 * b) >> 16);
                g = yy - ((22554 * a) >> 16) - ((46802 * b) >> 16);
                bl = yy + ((116130 * a) >> 16);
            }
            d[0] = clamp8(r);
            d[1] = clamp8(g);
            d[2] = clamp8(bl);
        }
    }
}

static int mods_open(Clip *c)
{
    FILE *fp = c->fp;
    uint8_t magic[8];
    fseek(fp, 0, SEEK_SET);
    if (fread(magic, 1, 8, fp) != 8 || memcmp(magic, "MODSN3\x0a\x00", 8)) return -1;
    c->nframes = rl32(fp);
    int width = rl32(fp), height = rl32(fp);
    unsigned fps_num = rl32(fp);
    fseek(fp, 0x24, SEEK_SET);
    unsigned aoff = rl32(fp), kf = rl32(fp);
    if (!c->nframes || width <= 0 || height <= 0) return -1;
    c->frame_data_end = (aoff > kf) ? (long)aoff : 0;
    int cw = (width + 15) & ~15, ch = (height + 15) & ~15;
    c->w = width;
    c->h = height;
    c->dw = width;
    c->dh = height;
    c->mdec = mobi_open(cw, ch);
    c->rgb = malloc((size_t)width * height * 3);
    if (!c->mdec || !c->rgb) return -1;
    fseek(fp, kf + 4, SEEK_SET);
    c->first = (long)rl32(fp);
    double fps = fps_num ? (double)fps_num / 16777216.0 : 15.0;
    if (fps < 1) fps = 15;
    c->fps_num = (int)(fps * 1000);
    c->fps_den = 1000;
    c->fidx = 0;
    fseek(fp, c->first, SEEK_SET);
    return 0;
}
static int mods_next(Clip *c, const uint8_t **rgb, int *w, int *h)
{
    FILE *fp = c->fp;
    if (c->fidx >= c->nframes) return 0;
    if (c->frame_data_end && ftell(fp) >= c->frame_data_end) return 0;
    unsigned word = rl32(fp);
    if (feof(fp)) return 0;
    unsigned size = word >> 14;
    if (size == 0 || size > (16u << 20)) return 0;
    if ((int)size > c->ccap) {
        uint8_t *nb = realloc(c->chunk, size);
        if (!nb) return -1;
        c->chunk = nb;
        c->ccap = size;
    }
    if (fread(c->chunk, 1, size, fp) != size) return 0;
    MoFrame *mf = NULL;
    if (mobi_decode(c->mdec, c->chunk, size, &mf) < 0 || !mf) return -1;
    mods_frame_to_rgb(mf, c->rgb, c->dw, c->dh);
    c->fidx++;
    *rgb = c->rgb;
    *w = c->dw;
    *h = c->dh;
    return 1;
}

/* ---- VX ---- */
static int vx_open_clip(Clip *c)
{
    FILE *fp = c->fp;
    char m[4];
    fseek(fp, 0, SEEK_SET);
    if (fread(m, 1, 4, fp) != 4 || memcmp(m, "VXDS", 4)) return -1;
    c->nframes = rl32(fp);
    int width = rl32(fp), height = rl32(fp);
    unsigned fr = rl32(fp), q = rl32(fp);
    if (!c->nframes || width <= 0 || height <= 0 || (width % 16) || (height % 16)) return -1;
    c->w = width;
    c->h = height;
    c->vdec = vx_open(width, height, q);
    if (!c->vdec) return -1;
    double fps = fr ? (double)fr / 65536.0 : 30.0;
    if (fps < 1) fps = 30;
    c->fps_num = (int)(fps * 1000);
    c->fps_den = 1000;
    c->fidx = 0;
    fseek(fp, 0x30, SEEK_SET);
    return 0;
}
static int vx_next(Clip *c, const uint8_t **rgb, int *w, int *h)
{
    FILE *fp = c->fp;
    if (c->fidx >= c->nframes) return 0;
    int fsz = rl16(fp);
    rl16(fp);
    if (feof(fp)) return 0;
    int payload = fsz - 2;
    if (payload <= 0 || payload > (16 << 20)) return 0;
    if (payload > c->ccap) {
        uint8_t *nb = realloc(c->chunk, payload);
        if (!nb) return -1;
        c->chunk = nb;
        c->ccap = payload;
    }
    if ((int)fread(c->chunk, 1, payload, fp) != payload) return 0;
    const uint8_t *r = vx_decode(c->vdec, c->chunk, payload);
    if (!r) return -1;
    c->fidx++;
    *rgb = r;
    *w = c->w;
    *h = c->h;
    return 1;
}

/* ---- RVID ---- */
static int lz10(const uint8_t *src, int srcLen, uint8_t *dst, int dstCap)
{
    if (srcLen < 4 || src[0] != 0x10) return -1;
    int outLen = src[1] | (src[2] << 8) | (src[3] << 16);
    if (outLen > dstCap) return -1;
    int sp = 4, dp = 0;
    while (dp < outLen) {
        if (sp >= srcLen) return -1;
        uint8_t fl = src[sp++];
        for (int i = 0; i < 8 && dp < outLen; i++) {
            if (fl & 0x80) {
                if (sp + 1 >= srcLen) return -1;
                uint8_t b0 = src[sp++], b1 = src[sp++];
                int len = (b0 >> 4) + 3, back = (((b0 & 0xF) << 8) | b1) + 1;
                if (back > dp) return -1;
                for (int k = 0; k < len && dp < outLen; k++, dp++)
                    dst[dp] = dst[dp - back];
            } else
                dst[dp++] = src[sp++];
            fl <<= 1;
        }
    }
    return outLen;
}
static int rvid_open(Clip *c)
{
    FILE *fp = c->fp;
    uint8_t h[36];
    fseek(fp, 0, SEEK_SET);
    if (fread(h, 1, 36, fp) != 36) return -1;
    if (memcmp(h, "RVID", 4)) return -1;
    unsigned ver = h[4] | (h[5] << 8) | (h[6] << 16) | ((unsigned)h[7] << 24);
    if (ver < 3 || ver > 5) return -1;
    c->rvframes = h[8] | (h[9] << 8) | (h[10] << 16) | ((unsigned)h[11] << 24);
    int fps = h[12] ? h[12] : 30;
    int vRes = h[13];
    int dualScreen = h[15];
    c->bmpMode = h[19];
    unsigned sizeTableOff = h[24] | (h[25] << 8) | (h[26] << 16) | ((unsigned)h[27] << 24);
    if (dualScreen == 2 || c->bmpMode == 0 || c->rvframes == 0) return -1;
    int w = 256, hgt = vRes ? vRes : 192;
    c->w = w;
    c->h = hgt;
    c->frame_px = w * hgt;
    c->frame_bytes = c->frame_px * 2;
    c->compressed = (sizeTableOff != 0);
    c->frame = malloc(c->frame_bytes);
    c->rgb = malloc((size_t)c->frame_px * 3);
    c->cbuf = c->compressed ? malloc(c->frame_bytes + 16) : NULL;
    c->offs = malloc((size_t)c->rvframes * 4);
    if (!c->frame || !c->rgb || (c->compressed && !c->cbuf) || !c->offs) return -1;
    fseek(fp, 0x200, SEEK_SET);
    if (fread(c->offs, 4, c->rvframes, fp) != c->rvframes) return -1;
    if (c->compressed) {
        c->sizes = malloc((size_t)c->rvframes * 4);
        if (!c->sizes) return -1;
        fseek(fp, sizeTableOff, SEEK_SET);
        if (fread(c->sizes, 4, c->rvframes, fp) != c->rvframes) return -1;
    }
    if (fps >= 0x80) fps -= 0x80;
    if (fps <= 0) fps = 30;
    c->fps_num = fps;
    c->fps_den = 1;
    c->fidx = 0;
    return 0;
}
static int rvid_next(Clip *c, const uint8_t **rgb, int *w, int *h)
{
    FILE *fp = c->fp;
    if (c->fidx >= c->rvframes) return 0;
    fseek(fp, c->offs[c->fidx], SEEK_SET);
    if (c->compressed && c->sizes[c->fidx] != (uint32_t)c->frame_bytes) {
        uint32_t sz = c->sizes[c->fidx];
        if (sz == 0 || sz > (uint32_t)c->frame_bytes + 16) return 0;
        if (fread(c->cbuf, 1, sz, fp) != sz) return 0;
        if (lz10(c->cbuf, sz, (uint8_t *)c->frame, c->frame_bytes) < 0) return 0;
    } else if (fread(c->frame, 1, c->frame_bytes, fp) != (size_t)c->frame_bytes)
        return 0;
    if (c->bmpMode == 2)
        for (int p = 0; p < c->frame_px; p++) {
            uint16_t v = c->frame[p];
            c->frame[p] = ((v & 0xFFC0) >> 1) | (v & 0x1F);
        }
    for (int p = 0; p < c->frame_px; p++) {
        uint16_t v = c->frame[p];
        int r = v & 0x1F, g = (v >> 5) & 0x1F, b = (v >> 10) & 0x1F;
        c->rgb[p * 3 + 0] = (r << 3) | (r >> 2);
        c->rgb[p * 3 + 1] = (g << 3) | (g >> 2);
        c->rgb[p * 3 + 2] = (b << 3) | (b >> 2);
    }
    c->fidx++;
    *rgb = c->rgb;
    *w = c->w;
    *h = c->h;
    return 1;
}

/* ---- Flipnote ---- */
static int flip_open_clip(Clip *c, const char *path)
{
    c->flip = flip_open(path);
    if (!c->flip) return -1;
    c->w = flip_width(c->flip);
    c->h = flip_height(c->flip);
    c->fcount = flip_frame_count(c->flip);
    c->fps_num = flip_fps_num(c->flip);
    c->fps_den = flip_fps_den(c->flip);
    c->loops = 1;
    c->fidx = 0;
    return 0;
}
static int flip_next(Clip *c, const uint8_t **rgb, int *w, int *h)
{
    if ((int)c->fidx >= c->fcount) return 0;
    const uint8_t *r = flip_decode(c->flip, (int)c->fidx);
    if (!r) return -1;
    c->fidx++;
    *rgb = r;
    *w = c->w;
    *h = c->h;
    return 1;
}

/* ---- public ---- */
Clip *clip_open(const char *path)
{
    char e[8];
    ext_of(path, e);
    Clip *c = calloc(1, sizeof(*c));
    if (!c) return NULL;
    if (!strcmp(e, "ppm") || !strcmp(e, "kwz")) {
        c->kind = CK_FLIP;
        if (flip_open_clip(c, path) == 0) return c;
        clip_close(c);
        return NULL;
    }
    c->fp = fopen(path, "rb");
    if (!c->fp) {
        free(c);
        return NULL;
    }
    if (!strcmp(e, "mods")) {
        c->kind = CK_MODS;
        if (mods_open(c) == 0) return c;
    } else if (!strcmp(e, "vx")) {
        c->kind = CK_VX;
        if (vx_open_clip(c) == 0) return c;
    } else if (!strcmp(e, "rvid")) {
        c->kind = CK_RVID;
        if (rvid_open(c) == 0) return c;
    }
    clip_close(c);
    return NULL;
}

void clip_close(Clip *c)
{
    if (!c) return;
    if (c->fp) fclose(c->fp);
    if (c->mdec) mobi_close(c->mdec);
    if (c->vdec) vx_close(c->vdec);
    if (c->flip) flip_close(c->flip);
    free(c->rgb);
    free(c->chunk);
    free(c->frame);
    free(c->cbuf);
    free(c->offs);
    free(c->sizes);
    free(c);
}

int clip_width(Clip *c)
{
    return c->w;
}
int clip_height(Clip *c)
{
    return c->h;
}
int clip_fps_num(Clip *c)
{
    return c->fps_num;
}
int clip_fps_den(Clip *c)
{
    return c->fps_den;
}
int clip_loops(Clip *c)
{
    return c->loops;
}

int clip_next(Clip *c, const uint8_t **rgb, int *w, int *h)
{
    switch (c->kind) {
    case CK_MODS:
        return mods_next(c, rgb, w, h);
    case CK_VX:
        return vx_next(c, rgb, w, h);
    case CK_RVID:
        return rvid_next(c, rgb, w, h);
    case CK_FLIP:
        return flip_next(c, rgb, w, h);
    default:
        return -1;
    }
}

void clip_reset(Clip *c)
{
    c->fidx = 0;
    switch (c->kind) {
    case CK_MODS:
        fseek(c->fp, c->first, SEEK_SET);
        break;
    case CK_VX:
        fseek(c->fp, 0x30, SEEK_SET);
        break; /* note: VX P-frames need refs; reset is best-effort */
    case CK_RVID:
        break; /* seeks per-frame via offs[] */
    case CK_FLIP:
        flip_reset(c->flip);
        break;
    default:
        break;
    }
}
