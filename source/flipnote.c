/* See flipnote.h. Ported to match the mobipeg ffmpeg demuxers
 * (libavformat/ppmflipdec.c, kwzdec.c), themselves ported from flipnote.js.
 *
 * Video decode stays FILE*-based (low memory); the multi-track audio master
 * (BGM + sound effects, resampled and mixed to 32768 Hz mono) is built once at
 * open time to mirror ppm_build_audio() / kwz_build_audio().
 */
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <math.h>
#include "flipnote.h"

#define FFMAX(a, b)      ((a) > (b) ? (a) : (b))
#define FFMIN(a, b)      ((a) < (b) ? (a) : (b))

#define PPM_W            256
#define PPM_H            192
#define KWZ_W            320
#define KWZ_H            240

/* Both formats mix down to this master rate (see reference demuxers). */
#define MASTER_RATE      32768
/* Bound the master buffer so a long note can't exhaust DS main RAM
 * (~2 MB at this cap; audio past it is truncated). */
#define FLIP_MAX_SAMPLES 1000000

struct Flipnote {
    FILE *fp;
    FlipKind kind;
    int w, h;
    int frame_count;
    int next_frame; /* sequential decode cursor */
    int fps_num, fps_den;

    /* mixed mono master audio at MASTER_RATE */
    int16_t *audio;
    int audio_len;

    uint8_t *rgb; /* output buffer w*h*3 */

    /* ---- PPM ---- */
    uint32_t *ppm_off; /* per-frame data offset */
    uint8_t *ppm_layer[2];
    uint8_t *ppm_prev[2];

    /* ---- KWZ ---- */
    struct {
        uint32_t data_offset, meta_offset;
        uint16_t layer_size[3];
    } *kwz_frames;
    uint8_t *kwz_layer[3];
    uint8_t *kwz_line; /* 6561*8 */
    uint8_t *kwz_line_shift;
    uint8_t kwz_common[32 * 8];
    uint8_t kwz_common_shift[32 * 8];
};

/* ---- FILE* helpers (little-endian unless noted) ---------------------- */
static int r8(FILE *f)
{
    int c = fgetc(f);
    return c < 0 ? 0 : c;
}
static unsigned rl16(FILE *f)
{
    unsigned a = r8(f), b = r8(f);
    return a | (b << 8);
}
static unsigned rl32(FILE *f)
{
    unsigned a = rl16(f), b = rl16(f);
    return a | (b << 16);
}
static unsigned rb32(FILE *f)
{
    unsigned a = r8(f), b = r8(f), c = r8(f), d = r8(f);
    return (a << 24) | (b << 16) | (c << 8) | d;
}
static void sk(FILE *f, long o)
{
    fseek(f, o, SEEK_SET);
}
static long fsize(FILE *f)
{
    long p = ftell(f);
    fseek(f, 0, SEEK_END);
    long s = ftell(f);
    fseek(f, p, SEEK_SET);
    return s;
}
static unsigned rl32_at(FILE *f, long off)
{
    sk(f, off);
    return rl32(f);
}
static int byte_at(FILE *f, long off)
{
    sk(f, off);
    return r8(f);
}

/* read n bytes at off into a fresh malloc'd buffer, or NULL */
static uint8_t *read_alloc(FILE *f, long off, int n)
{
    if (n <= 0) return NULL;
    uint8_t *b = malloc(n);
    if (!b) return NULL;
    sk(f, off);
    if ((int)fread(b, 1, n, f) != n) {
        free(b);
        return NULL;
    }
    return b;
}

static int clip_i(int v, int lo, int hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}
static int16_t clip_i16(int v)
{
    return (int16_t)clip_i(v, -32768, 32767);
}

/* ---- shared IMA-ADPCM tables ---------------------------------------- */
static const int8_t ADPCM_IDX_2[4] = {-1, 2, -1, 2};
static const int8_t ADPCM_IDX_4[16] = {-1, -1, -1, -1, 2, 4, 6, 8, -1, -1, -1, -1, 2, 4, 6, 8};
static const int16_t ADPCM_STEP[90] = {
    7,    8,     9,     10,    11,    12,    13,    14,    16,    17,    19,    21,    23,    25,    28,
    31,   34,    37,    41,    45,    50,    55,    60,    66,    73,    80,    88,    97,    107,   118,
    130,  143,   157,   173,   190,   209,   230,   253,   279,   307,   337,   371,   408,   449,   494,
    544,  598,   658,   724,   796,   876,   963,   1060,  1166,  1282,  1411,  1552,  1707,  1878,  2066,
    2272, 2499,  2749,  3024,  3327,  3660,  4026,  4428,  4871,  5358,  5894,  6484,  7132,  7845,  8630,
    9493, 10442, 11487, 12635, 13899, 15289, 16818, 18500, 20350, 22385, 24623, 27086, 29794, 32767, 0};

/* ---- resample / mix (open-time only; double math is fine here) ------- */
static int16_t *resample_nn(const int16_t *src, int src_len, double src_freq, double dst_freq, int *out_len)
{
    int dst_len = (int)((double)src_len / src_freq * dst_freq);
    double adj = src_freq / dst_freq;
    *out_len = 0;
    if (dst_len <= 0) return NULL;
    int16_t *dst = malloc((size_t)dst_len * 2);
    if (!dst) return NULL;
    for (int i = 0; i < dst_len; i++) {
        int sp = (int)(i * adj);
        dst[i] = (sp >= 0 && sp < src_len) ? src[sp] : 0;
    }
    *out_len = dst_len;
    return dst;
}

static int16_t *resample_linear(const int16_t *src, int src_len, double src_freq, double dst_freq, int *out_len)
{
    int dst_len = (int)((double)src_len / src_freq * dst_freq);
    double adj = src_freq / dst_freq;
    *out_len = 0;
    if (dst_len <= 0) return NULL;
    int16_t *dst = malloc((size_t)dst_len * 2);
    if (!dst) return NULL;
    for (int i = 0; i < dst_len; i++) {
        double a = i * adj;
        int sp = (int)a;
        double w = a - sp;
        int s0 = (sp >= 0 && sp < src_len) ? src[sp] : 0;
        int s1 = (sp + 1 >= 0 && sp + 1 < src_len) ? src[sp + 1] : 0;
        dst[i] = (int16_t)lrint(s0 + w * (s1 - s0));
    }
    *out_len = dst_len;
    return dst;
}

static void mix_half(int16_t *dst, int dst_len, const int16_t *src, int src_len, int off)
{
    for (int n = 0; n < src_len; n++) {
        int idx = off + n;
        if (idx >= dst_len) break;
        dst[idx] = clip_i16(dst[idx] + src[n] / 2);
    }
}

static void mix_full(int16_t *dst, int dst_len, const int16_t *src, int src_len, int off)
{
    for (int n = 0; n < src_len; n++) {
        int idx = off + n;
        if (idx >= dst_len) break;
        dst[idx] = clip_i16(dst[idx] + src[n]);
    }
}

/* =====================================================================
 *  PPM  (Flipnote Studio, DSi)
 * ===================================================================== */

static const uint8_t ppm_palette[4][3] = {
    {0xff, 0xff, 0xff},
    {0x0e, 0x0e, 0x0e},
    {0xff, 0x2a, 0x2a},
    {0x0a, 0x39, 0xff},
};
static const float PPM_FRAMERATES[9] = {0.5f, 0.5f, 1, 2, 4, 6, 12, 20, 30};
#define PPM_RAW_RATE 8192

/* PPM ADPCM: 4-bit IMA, low nibble first, predictor clipped to int16. */
static int16_t *ppm_decode_track(const uint8_t *p, int len, int *out_len)
{
    *out_len = 0;
    if (len <= 0) return NULL;
    int16_t *dst = malloc((size_t)len * 2 * 2);
    if (!dst) return NULL;
    int predictor = 0, step_index = 0, low_nibble = 1, dp = 0;
    for (int i = 0; i < len;) {
        int sample = low_nibble ? (p[i] & 0xF) : (p[i++] >> 4);
        low_nibble = !low_nibble;
        int step = ADPCM_STEP[step_index], diff = step >> 3;
        if (sample & 1) diff += step >> 2;
        if (sample & 2) diff += step >> 1;
        if (sample & 4) diff += step;
        if (sample & 8) diff = -diff;
        predictor = clip_i16(predictor + diff);
        step_index = clip_i(step_index + ADPCM_IDX_4[sample], 0, 88);
        dst[dp++] = predictor;
    }
    *out_len = dp;
    return dst;
}

static void ppm_build_audio(Flipnote *f, long fdlen, int frame_speed, int bgm_speed)
{
    FILE *p = f->fp;
    long size = fsize(p);
    double framerate = PPM_FRAMERATES[frame_speed];
    double bgmrate = PPM_FRAMERATES[bgm_speed];
    double duration = f->frame_count / framerate;
    int master_len = (int)ceil(duration * MASTER_RATE);
    if (master_len <= 0) return;
    if (master_len > FLIP_MAX_SAMPLES) master_len = FLIP_MAX_SAMPLES;

    long sound_off = 0x6A0 + fdlen + f->frame_count;
    if (sound_off % 4) sound_off += 4 - (sound_off % 4);
    if (sound_off + 32 > size) return;

    uint32_t track_len[4];
    long track_ptr[4];
    for (int t = 0; t < 4; t++)
        track_len[t] = rl32_at(p, sound_off + t * 4);
    track_ptr[0] = sound_off + 32;
    for (int t = 1; t < 4; t++)
        track_ptr[t] = track_ptr[t - 1] + track_len[t - 1];
    int total = 0;
    for (int t = 0; t < 4; t++)
        total += track_len[t];
    if (total == 0) return;

    int16_t *master = calloc(master_len, 2);
    if (!master) return;

    /* BGM (track 0) at offset 0 */
    if (track_len[0] > 0 && track_ptr[0] + track_len[0] <= size) {
        uint8_t *raw = read_alloc(p, track_ptr[0], track_len[0]);
        if (raw) {
            int raw_len, res_len;
            int16_t *dec = ppm_decode_track(raw, track_len[0], &raw_len);
            free(raw);
            if (dec) {
                double src_freq = PPM_RAW_RATE * (framerate / bgmrate);
                int16_t *bgm = resample_nn(dec, raw_len, src_freq, MASTER_RATE, &res_len);
                free(dec);
                if (bgm) {
                    mix_half(master, master_len, bgm, res_len, 0);
                    free(bgm);
                }
            }
        }
    }

    /* Sound effects (tracks 1..3) at per-frame offsets when flagged */
    int16_t *se[3] = {0, 0, 0};
    int se_len[3] = {0, 0, 0};
    for (int t = 1; t < 4; t++) {
        if (track_len[t] > 0 && track_ptr[t] + track_len[t] <= size) {
            uint8_t *raw = read_alloc(p, track_ptr[t], track_len[t]);
            if (raw) {
                int raw_len;
                int16_t *dec = ppm_decode_track(raw, track_len[t], &raw_len);
                free(raw);
                if (dec) {
                    se[t - 1] = resample_nn(dec, raw_len, PPM_RAW_RATE, MASTER_RATE, &se_len[t - 1]);
                    free(dec);
                }
            }
        }
    }
    if (se[0] || se[1] || se[2]) {
        double spf = (double)MASTER_RATE / framerate;
        long flags_ptr = 0x6A0 + fdlen;
        for (int i = 0; i < f->frame_count; i++) {
            if (flags_ptr + i >= size) break;
            int flag = byte_at(p, flags_ptr + i);
            int off = (int)ceil(i * spf);
            if (se[0] && (flag & 1)) mix_half(master, master_len, se[0], se_len[0], off);
            if (se[1] && (flag & 2)) mix_half(master, master_len, se[1], se_len[1], off);
            if (se[2] && (flag & 4)) mix_half(master, master_len, se[2], se_len[2], off);
        }
    }
    for (int t = 0; t < 3; t++)
        free(se[t]);

    f->audio = master;
    f->audio_len = master_len;
}

static int ppm_open(Flipnote *f)
{
    FILE *p = f->fp;
    sk(p, 0);
    if (rl32(p) != (('P') | ('A' << 8) | ('R' << 16) | ((unsigned)'A' << 24))) return -1;
    uint32_t frame_data_len = rl32(p);
    rl32(p); /* sound data length */
    f->frame_count = rl16(p) + 1;
    if (f->frame_count <= 0) return -1;

    sk(p, 0x06A0);
    int otl = rl16(p);
    int num_off = otl / 4;
    if (num_off <= 0) return -1;
    if (f->frame_count > num_off) f->frame_count = num_off;

    f->ppm_off = calloc(f->frame_count, sizeof(uint32_t));
    if (!f->ppm_off) return -1;
    for (int n = 0; n < f->frame_count; n++) {
        sk(p, 0x06A8 + n * 4);
        f->ppm_off[n] = 0x06A8 + otl + rl32(p);
    }

    /* sound header holds frame + bgm speed */
    long sound_off = 0x06A0 + frame_data_len + f->frame_count;
    if (sound_off % 4) sound_off += 4 - (sound_off % 4);
    int frame_speed = 4, bgm_speed = 4;
    long sz = fsize(p);
    if (sound_off + 17 <= sz) {
        frame_speed = 8 - byte_at(p, sound_off + 16);
        bgm_speed = 8 - byte_at(p, sound_off + 17);
        if (frame_speed < 0 || frame_speed > 8) frame_speed = 4;
        if (bgm_speed < 0 || bgm_speed > 8) bgm_speed = frame_speed;
    }
    f->fps_num = (int)(PPM_FRAMERATES[frame_speed] * 2 + 0.5);
    f->fps_den = 2;

    for (int i = 0; i < 2; i++) {
        f->ppm_layer[i] = calloc(1, PPM_W * PPM_H);
        f->ppm_prev[i] = calloc(1, PPM_W * PPM_H);
        if (!f->ppm_layer[i] || !f->ppm_prev[i]) return -1;
    }
    f->w = PPM_W;
    f->h = PPM_H;

    ppm_build_audio(f, frame_data_len, frame_speed, bgm_speed);
    return 0;
}

static const uint8_t *ppm_decode(Flipnote *f, int fi)
{
    FILE *p = f->fp;
    sk(p, f->ppm_off[fi]);
    int header = r8(p);
    int is_key = (header >> 7) & 1;
    int translated = (header >> 5) & 3;
    int tx = 0, ty = 0;
    if (translated) {
        tx = (int8_t)r8(p);
        ty = (int8_t)r8(p);
    }

    int inverted = (header & 1) != 1;
    int pen[4] = {inverted ? 0 : 1, inverted ? 0 : 1, 2, 3};
    int paper = inverted ? 1 : 0;
    int c1 = pen[(header >> 1) & 3];
    int c2 = pen[(header >> 3) & 3];

    memset(f->ppm_layer[0], 0, PPM_W * PPM_H);
    memset(f->ppm_layer[1], 0, PPM_W * PPM_H);

    uint8_t le[2][PPM_H];
    for (int li = 0; li < 2; li++) {
        int ptr = 0;
        memset(le[li], 0, PPM_H);
        while (ptr < PPM_H) {
            int byte = r8(p);
            if (byte == 0) {
                ptr += 4;
                continue;
            }
            le[li][ptr++] = byte & 3;
            if (ptr < PPM_H) le[li][ptr++] = (byte >> 2) & 3;
            if (ptr < PPM_H) le[li][ptr++] = (byte >> 4) & 3;
            if (ptr < PPM_H) le[li][ptr++] = (byte >> 6) & 3;
        }
    }
    for (int li = 0; li < 2; li++) {
        uint8_t *pb_ = f->ppm_layer[li];
        for (int y = 0; y < PPM_H; y++) {
            int bp = y * PPM_W, lt = le[li][y];
            if (lt == 0) continue;
            if (lt == 1 || lt == 2) {
                if (lt == 2) memset(pb_ + bp, 1, PPM_W);
                uint32_t lh = rb32(p);
                for (; lh != 0; lh <<= 1, bp += 8) {
                    if (lh & 0x80000000u) {
                        int chunk = r8(p);
                        if (lt == 1) {
                            for (int px = 0; chunk; px++, chunk >>= 1)
                                pb_[bp + px] = chunk & 1;
                        } else {
                            for (int px = 0; px < 8; px++, chunk >>= 1)
                                pb_[bp + px] = chunk & 1;
                        }
                    }
                }
            } else { /* raw */
                int chunk = 0;
                for (int i = 0; i < PPM_W; i++) {
                    if ((i & 7) == 0) chunk = r8(p);
                    pb_[bp + i] = chunk & 1;
                    chunk >>= 1;
                }
            }
        }
    }
    if (!is_key && tx == 0 && ty == 0) {
        for (int i = 0; i < PPM_W * PPM_H; i++) {
            f->ppm_layer[0][i] ^= f->ppm_prev[0][i];
            f->ppm_layer[1][i] ^= f->ppm_prev[1][i];
        }
    } else if (!is_key) {
        int sh = ty * PPM_W + tx, sx = FFMAX(tx, 0), sy = FFMAX(ty, 0);
        int ex = FFMIN(PPM_W + tx, PPM_W), ey = FFMIN(PPM_H + ty, PPM_H);
        for (int y = sy; y < ey; y++)
            for (int x = sx; x < ex; x++) {
                int d = y * PPM_W + x, sr = d - sh;
                f->ppm_layer[0][d] ^= f->ppm_prev[0][sr];
                f->ppm_layer[1][d] ^= f->ppm_prev[1][sr];
            }
    }
    memcpy(f->ppm_prev[0], f->ppm_layer[0], PPM_W * PPM_H);
    memcpy(f->ppm_prev[1], f->ppm_layer[1], PPM_W * PPM_H);

    /* composite to RGB24: paper, then layer 2 (buffer 1), then layer 1
     * (buffer 0) on top -- matches ppm_read_packet draw order {1,0}. */
    uint8_t *dst = f->rgb;
    const uint8_t *pc = ppm_palette[paper & 3];
    for (int i = 0; i < PPM_W * PPM_H; i++)
        memcpy(dst + i * 3, pc, 3);
    const uint8_t *col[2] = {ppm_palette[c1 & 3], ppm_palette[c2 & 3]};
    static const int order[2] = {1, 0};
    for (int o = 0; o < 2; o++) {
        int li = order[o];
        for (int i = 0; i < PPM_W * PPM_H; i++)
            if (f->ppm_layer[li][i]) memcpy(dst + i * 3, col[li], 3);
    }
    return dst;
}

/* =====================================================================
 *  KWZ  (Flipnote Studio 3D)
 * ===================================================================== */

static const uint8_t kwz_palette[7][3] = {
    {0xff, 0xff, 0xff}, {0x10, 0x10, 0x10}, {0xff, 0x10, 0x10}, {0xff, 0xe7, 0x00},
    {0x00, 0x86, 0x31}, {0x00, 0x38, 0xce}, {0xff, 0xff, 0xff},
};
static const float KWZ_FRAMERATES[11] = {.2f, .5f, 1, 2, 4, 6, 8, 12, 20, 24, 30};
#define KWZ_RAW_RATE 16364

static const uint16_t kwz_common_idx[32] = {
    0x0000, 0x0CD0, 0x19A0, 0x02D9, 0x088B, 0x0051, 0x00F3, 0x0009, 0x001B, 0x0001, 0x0003,
    0x05B2, 0x1116, 0x00A2, 0x01E6, 0x0012, 0x0036, 0x0002, 0x0006, 0x0B64, 0x08DC, 0x0144,
    0x00FC, 0x0024, 0x001C, 0x0004, 0x0334, 0x099C, 0x0668, 0x1338, 0x1004, 0x166C,
};

static void kwz_build_tables(Flipnote *k)
{
    int off = 0;
    for (int a = 0; a < 3; a++)
        for (int b = 0; b < 3; b++)
            for (int c = 0; c < 3; c++)
                for (int d = 0; d < 3; d++)
                    for (int e = 0; e < 3; e++)
                        for (int ff = 0; ff < 3; ff++)
                            for (int g = 0; g < 3; g++)
                                for (int h = 0; h < 3; h++) {
                                    uint8_t l[8] = {b, a, d, c, ff, e, h, g}, ls[8] = {a, d, c, ff, e, h, g, b};
                                    memcpy(k->kwz_line + off, l, 8);
                                    memcpy(k->kwz_line_shift + off, ls, 8);
                                    off += 8;
                                }
    for (int i = 0; i < 32; i++) {
        int ptr = kwz_common_idx[i] * 8;
        memcpy(k->kwz_common + i * 8, k->kwz_line + ptr, 8);
        memcpy(k->kwz_common_shift + i * 8, k->kwz_line_shift + ptr, 8);
    }
}

typedef struct {
    const uint8_t *buf;
    int size, pos, bit_index;
    unsigned bit_value;
} KBits;
static void kb_init(KBits *b, const uint8_t *buf, int size)
{
    b->buf = buf;
    b->size = size;
    b->pos = 0;
    b->bit_index = 16;
    b->bit_value = 0;
}
static unsigned kb(KBits *b, int n)
{
    if (b->bit_index + n > 16) {
        unsigned nb = 0;
        if (b->pos + 1 < b->size)
            nb = b->buf[b->pos] | (b->buf[b->pos + 1] << 8);
        else if (b->pos < b->size)
            nb = b->buf[b->pos];
        b->pos += 2;
        b->bit_value |= nb << (16 - b->bit_index);
        b->bit_index -= 16;
    }
    unsigned r = b->bit_value & ((1u << n) - 1);
    b->bit_value >>= n;
    b->bit_index += n;
    return r;
}

static void kwz_decode_layer(Flipnote *k, const uint8_t *data, int size, uint8_t *pb)
{
    KBits br;
    int skip = 0;
    kb_init(&br, data, size);
    for (int toy = 0; toy < 240; toy += 128)
        for (int tox = 0; tox < 320; tox += 128)
            for (int sty = 0; sty < 128; sty += 8) {
                int y = toy + sty;
                if (y >= 240) break;
                for (int stx = 0; stx < 128; stx += 8) {
                    int x = tox + stx;
                    if (x >= 320) break;
                    if (skip > 0) {
                        skip--;
                        continue;
                    }
                    int p = y * KWZ_W + x;
                    int t = kb(&br, 3);
                    const uint8_t *a, *b;
                    if (t == 0) {
                        a = k->kwz_common + kb(&br, 5) * 8;
                        for (int r = 0; r < 8; r++)
                            memcpy(pb + p + r * KWZ_W, a, 8);
                    } else if (t == 1) {
                        a = k->kwz_line + kb(&br, 13) * 8;
                        for (int r = 0; r < 8; r++)
                            memcpy(pb + p + r * KWZ_W, a, 8);
                    } else if (t == 2) {
                        int i = kb(&br, 5);
                        a = k->kwz_common + i * 8;
                        b = k->kwz_common_shift + i * 8;
                        for (int r = 0; r < 8; r++)
                            memcpy(pb + p + r * KWZ_W, (r & 1) ? b : a, 8);
                    } else if (t == 3) {
                        int i = kb(&br, 13);
                        a = k->kwz_line + i * 8;
                        b = k->kwz_line_shift + i * 8;
                        for (int r = 0; r < 8; r++)
                            memcpy(pb + p + r * KWZ_W, (r & 1) ? b : a, 8);
                    } else if (t == 4) {
                        int fl = kb(&br, 8), q = p, m = 1;
                        while (m < 0xFF) {
                            const uint8_t *ln =
                                (fl & m) ? k->kwz_common + kb(&br, 5) * 8 : k->kwz_line + kb(&br, 13) * 8;
                            memcpy(pb + q, ln, 8);
                            q += KWZ_W;
                            m <<= 1;
                        }
                    } else if (t == 5) {
                        skip = kb(&br, 5);
                        continue;
                    } else if (t == 7) {
                        int pattern = kb(&br, 2), use_common = kb(&br, 1);
                        if (use_common) {
                            a = k->kwz_common + kb(&br, 5) * 8;
                            b = k->kwz_common + kb(&br, 5) * 8;
                            pattern += 1;
                        } else {
                            a = k->kwz_line + kb(&br, 13) * 8;
                            b = k->kwz_line + kb(&br, 13) * 8;
                        }
                        static const uint8_t seq[4][8] = {{0, 1, 0, 1, 0, 1, 0, 1},
                                                          {0, 0, 1, 0, 0, 1, 0, 0},
                                                          {0, 1, 0, 0, 1, 0, 0, 1},
                                                          {0, 1, 1, 0, 1, 1, 0, 1}};
                        const uint8_t *s = seq[pattern & 3];
                        for (int r = 0; r < 8; r++)
                            memcpy(pb + p + r * KWZ_W, s[r] ? b : a, 8);
                    }
                }
            }
}

/* KWZ ADPCM: adaptive 2/4-bit, initial step index 40, predictor<<4. */
static int16_t *kwz_decode_track(const uint8_t *src, int src_size, int *out_len)
{
    *out_len = 0;
    if (src_size <= 0) return NULL;
    int16_t *dst = malloc((size_t)src_size * 8 * 2);
    if (!dst) return NULL;
    int predictor = 0, step_index = 40, dp = 0;
    for (int i = 0; i < src_size; i++) {
        int cur = src[i], bit = 0;
        while (bit < 8) {
            int sample, step, diff;
            if (step_index < 18 || bit > 4) {
                sample = cur & 3;
                step = ADPCM_STEP[step_index];
                diff = step >> 3;
                if (sample & 1) diff += step;
                if (sample & 2) diff = -diff;
                predictor += diff;
                step_index += ADPCM_IDX_2[sample];
                cur >>= 2;
                bit += 2;
            } else {
                sample = cur & 0xf;
                step = ADPCM_STEP[step_index];
                diff = step >> 3;
                if (sample & 1) diff += step >> 2;
                if (sample & 2) diff += step >> 1;
                if (sample & 4) diff += step;
                if (sample & 8) diff = -diff;
                predictor += diff;
                step_index += ADPCM_IDX_4[sample];
                cur >>= 4;
                bit += 4;
            }
            step_index = clip_i(step_index, 0, 79);
            predictor = clip_i(predictor, -2048, 2047);
            dst[dp++] = predictor * 16;
        }
    }
    *out_len = dp;
    return dst;
}

static void kwz_build_audio(Flipnote *f, long ksn_off, int ksn_size, int frame_speed)
{
    if (!ksn_off || ksn_size < 28) return;
    FILE *p = f->fp;
    long size = fsize(p);
    double framerate = KWZ_FRAMERATES[frame_speed];
    double duration = f->frame_count / framerate;
    int master_len = (int)ceil(duration * MASTER_RATE);
    if (master_len <= 0) return;
    if (master_len > FLIP_MAX_SAMPLES) master_len = FLIP_MAX_SAMPLES;

    unsigned bgm_speed = rl32_at(p, ksn_off);
    if (bgm_speed > 10) bgm_speed = frame_speed;
    double bgmrate = KWZ_FRAMERATES[bgm_speed];

    uint32_t track_len[5];
    long track_ptr[5];
    for (int t = 0; t < 5; t++)
        track_len[t] = rl32_at(p, ksn_off + 4 + t * 4);
    long base = ksn_off + 28;
    track_ptr[0] = base;
    for (int t = 1; t < 5; t++)
        track_ptr[t] = track_ptr[t - 1] + track_len[t - 1];
    int total = 0;
    for (int t = 0; t < 5; t++)
        total += track_len[t];
    if (total == 0) return;

    int16_t *master = calloc(master_len, 2);
    if (!master) return;

    /* BGM (track 0) at offset 0 */
    if (track_len[0] > 0 && track_ptr[0] + track_len[0] <= size) {
        uint8_t *raw = read_alloc(p, track_ptr[0], track_len[0]);
        if (raw) {
            int raw_len, res_len;
            int16_t *dec = kwz_decode_track(raw, track_len[0], &raw_len);
            free(raw);
            if (dec) {
                double src_freq = KWZ_RAW_RATE * (framerate / bgmrate);
                int16_t *bgm = resample_linear(dec, raw_len, src_freq, MASTER_RATE, &res_len);
                free(dec);
                if (bgm) {
                    mix_full(master, master_len, bgm, res_len, 0);
                    free(bgm);
                }
            }
        }
    }

    /* SE1..SE4 (tracks 1..4) at per-frame offsets when flagged */
    int16_t *se[4] = {0, 0, 0, 0};
    int se_len[4] = {0, 0, 0, 0};
    for (int t = 1; t < 5; t++) {
        if (track_len[t] > 0 && track_ptr[t] + track_len[t] <= size) {
            uint8_t *raw = read_alloc(p, track_ptr[t], track_len[t]);
            if (raw) {
                int raw_len;
                int16_t *dec = kwz_decode_track(raw, track_len[t], &raw_len);
                free(raw);
                if (dec) {
                    se[t - 1] = resample_linear(dec, raw_len, KWZ_RAW_RATE, MASTER_RATE, &se_len[t - 1]);
                    free(dec);
                }
            }
        }
    }
    if (se[0] || se[1] || se[2] || se[3]) {
        double spf = (double)MASTER_RATE / framerate;
        for (int i = 0; i < f->frame_count; i++) {
            int flag = byte_at(p, f->kwz_frames[i].meta_offset + 0x17);
            int off = (int)ceil(i * spf);
            for (int kk = 0; kk < 4; kk++)
                if (se[kk] && (flag & (1 << kk))) mix_full(master, master_len, se[kk], se_len[kk], off);
        }
    }
    for (int t = 0; t < 4; t++)
        free(se[t]);

    f->audio = master;
    f->audio_len = master_len;
}

static int kwz_open(Flipnote *f)
{
    FILE *p = f->fp;
    long file_size = fsize(p);
    sk(p, 0);
    uint8_t hdr[8];
    long kfh_off = 0, kmi_off = 0, kmc_off = 0, ksn_off = 0;
    uint32_t kmi_size = 0, ksn_size = 0;

    while (fread(hdr, 1, 8, p) == 8) {
        if (hdr[0] < 32 || hdr[0] > 126) break;
        uint32_t size = hdr[4] | (hdr[5] << 8) | (hdr[6] << 16) | ((unsigned)hdr[7] << 24);
        long data = ftell(p);
        if (!memcmp(hdr, "KFH", 3)) {
            kfh_off = data;
        } else if (!memcmp(hdr, "KMI", 3)) {
            kmi_off = data;
            kmi_size = size;
        } else if (!memcmp(hdr, "KMC", 3)) {
            kmc_off = data;
        } else if (!memcmp(hdr, "KSN", 3)) {
            ksn_off = data;
            ksn_size = size;
        }
        if (size == 0 || data + size > file_size) break;
        sk(p, data + size);
    }
    if (!kfh_off || !kmi_off || !kmc_off) return -1;

    /* frame count / speed from KFH header (matches kwz_read_header) */
    if (kfh_off + 0xCB > file_size) return -1;
    f->frame_count = byte_at(p, kfh_off + 0xC4) | (byte_at(p, kfh_off + 0xC5) << 8);
    int frame_speed = byte_at(p, kfh_off + 0xCA);
    if (frame_speed > 10) frame_speed = 10;
    if (f->frame_count <= 0) return -1;
    if ((int64_t)f->frame_count * 28 > kmi_size) return -1;

    f->kwz_frames = calloc(f->frame_count, sizeof(*f->kwz_frames));
    if (!f->kwz_frames) return -1;
    uint32_t data_ptr = kmc_off + 4;
    long meta_ptr = kmi_off;
    for (int i = 0; i < f->frame_count; i++) {
        f->kwz_frames[i].meta_offset = meta_ptr;
        f->kwz_frames[i].layer_size[0] = byte_at(p, meta_ptr + 4) | (byte_at(p, meta_ptr + 5) << 8);
        f->kwz_frames[i].layer_size[1] = byte_at(p, meta_ptr + 6) | (byte_at(p, meta_ptr + 7) << 8);
        f->kwz_frames[i].layer_size[2] = byte_at(p, meta_ptr + 8) | (byte_at(p, meta_ptr + 9) << 8);
        f->kwz_frames[i].data_offset = data_ptr;
        data_ptr += f->kwz_frames[i].layer_size[0] + f->kwz_frames[i].layer_size[1] + f->kwz_frames[i].layer_size[2];
        meta_ptr += 28;
        if (data_ptr > (uint32_t)file_size) return -1;
    }

    for (int i = 0; i < 3; i++) {
        f->kwz_layer[i] = calloc(1, KWZ_W * KWZ_H);
        if (!f->kwz_layer[i]) return -1;
    }
    f->kwz_line = malloc(6561 * 8);
    f->kwz_line_shift = malloc(6561 * 8);
    if (!f->kwz_line || !f->kwz_line_shift) return -1;
    kwz_build_tables(f);

    f->fps_num = (int)(KWZ_FRAMERATES[frame_speed] * 5 + 0.5);
    f->fps_den = 5;
    f->w = KWZ_W;
    f->h = KWZ_H;

    kwz_build_audio(f, ksn_off, ksn_size, frame_speed);
    return 0;
}

static const uint8_t *kwz_decode(Flipnote *f, int fi)
{
    FILE *p = f->fp;
    /* per-frame palette from KMI flags (u32 at meta_offset) */
    uint32_t flags = rl32_at(p, f->kwz_frames[fi].meta_offset);
    int pal[7];
    static const int shf[7] = {0, 8, 12, 16, 20, 24, 28};
    for (int i = 0; i < 7; i++) {
        pal[i] = (flags >> shf[i]) & 0xF;
        if (pal[i] > 6) pal[i] = 6;
    }

    uint32_t off = f->kwz_frames[fi].data_offset;
    for (int L = 0; L < 3; L++) {
        int ls = f->kwz_frames[fi].layer_size[L];
        if (ls != 38) { /* 38 => layer unchanged, keep persistent buffer */
            uint8_t *buf = malloc(ls + 8);
            if (buf) {
                sk(p, off);
                if ((int)fread(buf, 1, ls, p) == ls) kwz_decode_layer(f, buf, ls, f->kwz_layer[L]);
                free(buf);
            }
        }
        off += ls;
    }
    uint8_t *dst = f->rgb;
    const uint8_t *paper = kwz_palette[pal[0]];
    for (int i = 0; i < KWZ_W * KWZ_H; i++)
        memcpy(dst + i * 3, paper, 3);
    static const int order[3] = {2, 1, 0};
    for (int o = 0; o < 3; o++) {
        int L = order[o];
        const uint8_t *lb = f->kwz_layer[L];
        for (int i = 0; i < KWZ_W * KWZ_H; i++) {
            int v = lb[i];
            if (!v) continue;
            int ci = pal[1 + L * 2 + (v - 1)];
            if (ci == 6) continue; /* NONE = transparent */
            memcpy(dst + i * 3, kwz_palette[ci], 3);
        }
    }
    return dst;
}

/* =====================================================================
 *  Public API
 * ===================================================================== */

Flipnote *flip_open(const char *path)
{
    FILE *fp = fopen(path, "rb");
    if (!fp) return NULL;
    uint8_t magic[4] = {0};
    fread(magic, 1, 4, fp);

    Flipnote *f = calloc(1, sizeof(*f));
    if (!f) {
        fclose(fp);
        return NULL;
    }
    f->fp = fp;
    f->fps_num = 1;
    f->fps_den = 1;

    int ok = -1;
    if (magic[0] == 'P' && magic[1] == 'A' && magic[2] == 'R' && magic[3] == 'A') {
        f->kind = FN_PPM;
        ok = ppm_open(f);
    } else if (magic[0] == 'K' && magic[1] == 'F' && magic[2] == 'H') {
        f->kind = FN_KWZ;
        ok = kwz_open(f);
    }

    if (ok != 0) {
        flip_close(f);
        return NULL;
    }
    f->rgb = malloc(f->w * f->h * 3);
    if (!f->rgb) {
        flip_close(f);
        return NULL;
    }
    return f;
}

void flip_close(Flipnote *f)
{
    if (!f) return;
    if (f->fp) fclose(f->fp);
    free(f->rgb);
    free(f->audio);
    free(f->ppm_off);
    for (int i = 0; i < 2; i++) {
        free(f->ppm_layer[i]);
        free(f->ppm_prev[i]);
    }
    free(f->kwz_frames);
    for (int i = 0; i < 3; i++)
        free(f->kwz_layer[i]);
    free(f->kwz_line);
    free(f->kwz_line_shift);
    free(f);
}

FlipKind flip_kind(Flipnote *f)
{
    return f->kind;
}
int flip_width(Flipnote *f)
{
    return f->w;
}
int flip_height(Flipnote *f)
{
    return f->h;
}
int flip_frame_count(Flipnote *f)
{
    return f->frame_count;
}
int flip_fps_num(Flipnote *f)
{
    return f->fps_num;
}
int flip_fps_den(Flipnote *f)
{
    return f->fps_den;
}

const uint8_t *flip_decode(Flipnote *f, int index)
{
    if (index < 0 || index >= f->frame_count) return NULL;
    const uint8_t *r = (f->kind == FN_PPM) ? ppm_decode(f, index) : kwz_decode(f, index);
    f->next_frame = index + 1;
    return r;
}

void flip_reset(Flipnote *f)
{
    f->next_frame = 0;
    /* Clear persistent inter-frame buffers so frame 0 decodes as a key frame. */
    for (int i = 0; i < 2; i++) {
        if (f->ppm_layer[i]) memset(f->ppm_layer[i], 0, PPM_W * PPM_H);
        if (f->ppm_prev[i]) memset(f->ppm_prev[i], 0, PPM_W * PPM_H);
    }
    for (int i = 0; i < 3; i++)
        if (f->kwz_layer[i]) memset(f->kwz_layer[i], 0, KWZ_W * KWZ_H);
}

int flip_audio_rate(Flipnote *f)
{
    return f->audio ? MASTER_RATE : 0;
}
int flip_audio_samples(Flipnote *f)
{
    return f->audio_len;
}
const int16_t *flip_audio_data(Flipnote *f)
{
    return f->audio;
}
