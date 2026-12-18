#include <stdlib.h>
#include <string.h>
#include "mp2.h"
#include "mp2_tables.h"

/* Fixed-point formats:
 *  - dequantised subband samples are +-2^16 (pl_mpeg's integer scale), mixed to
 *    mono and pre-shifted left by SH for precision;
 *  - the DCT works in 32-bit with Q27 constants (FM);
 *  - the window table is Q20 (MP2_WS), accumulated in 64 bits. */
#ifdef ARM9 /* the 64-bit multiplies need ARM mode; the build defaults to Thumb */
#define MP2_ARM __attribute__((target("arm")))
#else
#define MP2_ARM
#endif

#define SH       4
#define FM(x, c) ((int32_t)(((int64_t)(x) * (c)) >> 27))

#include "mp2_dct.inc"

#define MAX_FRAME 1792 /* 384 kbit/s at 32 kHz = 1729 bytes, + padding */

struct Mp2 {
    FILE *fp;
    long pos, end; /* own read position: the handle may be shared with another reader */
    int samplerate_index, bitrate_index, mode;
    int have_header;
    int v_pos;
    uint8_t buf[MAX_FRAME + 8]; /* zero padded so the bit reader may read ahead */
    int bp, bits;               /* bit reader position and frame length in bits */
    int32_t V[1024];
};

/* ---- one-time tables ------------------------------------------------------ */
static int32_t g_win[1024]; /* window, duplicated so the ring walk needs no wrap */
static int32_t g_sf[64];    /* scale factor index -> pl_mpeg's resolved multiplier */
static uint8_t g_grp3[27][3], g_grp5[125][3], g_grp9[729][3];
static int g_qadj[17], g_qscale[17];
static int g_ready;

static void init_tables(void)
{
    if (g_ready) return;
    for (int i = 0; i < 1024; i++)
        g_win[i] = MP2_WINDOW[i & 511];
    for (int sf = 0; sf < 64; sf++) {
        if (sf == 63) {
            g_sf[sf] = 0;
        } else {
            int shift = sf / 3;
            g_sf[sf] = (MP2_SCALEFACTOR_BASE[sf % 3] + ((1 << shift) >> 1)) >> shift;
        }
    }
    for (int v = 0; v < 27; v++) {
        g_grp3[v][0] = v % 3;
        g_grp3[v][1] = (v / 3) % 3;
        g_grp3[v][2] = v / 9;
    }
    for (int v = 0; v < 125; v++) {
        g_grp5[v][0] = v % 5;
        g_grp5[v][1] = (v / 5) % 5;
        g_grp5[v][2] = v / 25;
    }
    for (int v = 0; v < 729; v++) {
        g_grp9[v][0] = v % 9;
        g_grp9[v][1] = (v / 9) % 9;
        g_grp9[v][2] = v / 81;
    }
    for (int i = 0; i < 17; i++) {
        int levels = MP2_QUANT_TAB[i].levels;
        /* ISO 11172-3: (2*raw - (L-1)) / L. (pl_mpeg divides by L+1, which makes the
         * coarse quantisers up to 25% too quiet.) */
        g_qscale[i] = (65536 + levels / 2) / levels;
        g_qadj[i] = ((levels + 1) >> 1) - 1;
    }
    g_ready = 1;
}

/* ---- bit reader ----------------------------------------------------------- */
MP2_ARM static inline uint32_t rd(Mp2 *m, int n) /* n <= 16 */
{
    int p = m->bp;
    if (p + n > m->bits) {
        m->bp = m->bits;
        return 0;
    }
    const uint8_t *b = m->buf + (p >> 3);
    uint32_t w = ((uint32_t)b[0] << 16) | ((uint32_t)b[1] << 8) | b[2];
    m->bp = p + n;
    return (w >> (24 - (p & 7) - n)) & ((1u << n) - 1);
}

/* ---- stream --------------------------------------------------------------- */
/* Parse the header at the start of m->buf. Returns the frame size in bytes
 * (header included), 0 if this is not an acceptable header. */
static int parse_header(Mp2 *m, int *has_crc)
{
    const uint8_t *b = m->buf;
    if (b[0] != 0xFF || (b[1] & 0xFE) != 0xFC) return 0; /* MPEG-1, Layer II */
    int br = b[2] >> 4, sr = (b[2] >> 2) & 3, pad = (b[2] >> 1) & 1;
    if (br == 0 || br == 15 || sr == 3) return 0;
    int mode = b[3] >> 6;
    if (m->have_header && (m->bitrate_index != br - 1 || m->samplerate_index != sr || m->mode != mode)) return 0;
    m->bitrate_index = br - 1;
    m->samplerate_index = sr;
    m->mode = mode;
    *has_crc = !(b[1] & 1);
    int size = 144000 * MP2_BIT_RATE[m->bitrate_index] / MP2_SAMPLE_RATE[sr] + pad;
    return size <= MAX_FRAME ? size : 0;
}

/* Read the next frame into m->buf. Returns its size or 0 at the end/stream. */
static int next_frame(Mp2 *m, int *has_crc)
{
    while (m->pos + 4 <= m->end) {
        fseek(m->fp, m->pos, SEEK_SET);
        if (fread(m->buf, 1, 4, m->fp) != 4) return 0;
        int size = parse_header(m, has_crc);
        if (size >= 6 && m->pos + size <= m->end) {
            if ((int)fread(m->buf + 4, 1, size - 4, m->fp) != size - 4) return 0;
            memset(m->buf + size, 0, 8);
            m->have_header = 1;
            m->pos += size;
            return size;
        }
        m->pos++; /* resync one byte on */
    }
    return 0;
}

Mp2 *mp2_open(FILE *fp, long start, long end)
{
    init_tables();
    Mp2 *m = calloc(1, sizeof(Mp2));
    if (!m) return NULL;
    m->fp = fp;
    m->pos = start;
    m->end = end;
    int crc;
    if (!next_frame(m, &crc)) {
        free(m);
        return NULL;
    }
    m->pos = start; /* the first frame is decoded by the first mp2_decode */
    return m;
}

int mp2_samplerate(const Mp2 *m)
{
    return MP2_SAMPLE_RATE[m->samplerate_index];
}

void mp2_close(Mp2 *m)
{
    free(m);
}

/* ---- frame decode --------------------------------------------------------- */
MP2_ARM static inline int32_t deq(int raw, int adj, int scale, int sf)
{
    int val = (adj - raw) * scale;
    return (val * (sf >> 12) + ((val * (sf & 4095) + 2048) >> 12)) >> 12;
}

MP2_ARM static void read_raw(Mp2 *m, const mp2_quant_t *q, int *raw)
{
    if (q->group) {
        uint32_t v = rd(m, q->bits);
        const uint8_t *g = q->levels == 3   ? g_grp3[v < 27 ? v : 0]
                           : q->levels == 5 ? g_grp5[v < 125 ? v : 0]
                                            : g_grp9[v < 729 ? v : 0];
        raw[0] = g[0];
        raw[1] = g[1];
        raw[2] = g[2];
    } else {
        raw[0] = rd(m, q->bits);
        raw[1] = rd(m, q->bits);
        raw[2] = rd(m, q->bits);
    }
}

/* One 32-sample block of the synthesis filterbank, mono. The ring walk is
 * pl_mpeg's (the ISO V-buffer scheme): 16 rows of window/V pairs, 32 wide, are
 * summed per output sample. The row pointers are collected first so each output
 * accumulates in registers (a 64-bit smlal chain) instead of read-modify-writing
 * a 32-entry int64 array 16 times. */
MP2_ARM static void synth(Mp2 *m, const int32_t *sub, int16_t *out)
{
    m->v_pos = (m->v_pos - 64) & 1023;
    mp2_idct36(sub, m->V + m->v_pos);

    const int32_t *wp[16], *vp[16];
    int nr = 0;
    int d_index = 512 - (m->v_pos >> 1);
    int v_index = (m->v_pos % 128) >> 1;
    while (v_index < 1024) {
        wp[nr] = g_win + d_index;
        vp[nr++] = m->V + v_index;
        v_index += 128;
        d_index += 64;
    }
    d_index -= 512 - 32;
    v_index = (128 - 32 + 1024) - v_index;
    while (v_index < 1024) {
        wp[nr] = g_win + d_index;
        vp[nr++] = m->V + v_index;
        v_index += 128;
        d_index += 64;
    }

    const int rs = MP2_WS + SH;
    const int64_t rnd = (int64_t)1 << (rs - 1);
    for (int i = 0; i < 32; i += 4) {
        int64_t a0 = rnd, a1 = rnd, a2 = rnd, a3 = rnd;
        for (int r = 0; r < nr; r++) {
            const int32_t *w = wp[r] + i, *v = vp[r] + i;
            a0 += (int64_t)w[0] * v[0];
            a1 += (int64_t)w[1] * v[1];
            a2 += (int64_t)w[2] * v[2];
            a3 += (int64_t)w[3] * v[3];
        }
        int32_t s0 = (int32_t)(a0 >> rs), s1 = (int32_t)(a1 >> rs), s2 = (int32_t)(a2 >> rs), s3 = (int32_t)(a3 >> rs);
        out[i] = s0 > 32767 ? 32767 : s0 < -32768 ? -32768 : s0;
        out[i + 1] = s1 > 32767 ? 32767 : s1 < -32768 ? -32768 : s1;
        out[i + 2] = s2 > 32767 ? 32767 : s2 < -32768 ? -32768 : s2;
        out[i + 3] = s3 > 32767 ? 32767 : s3 < -32768 ? -32768 : s3;
    }
}

MP2_ARM int mp2_decode(Mp2 *m, int16_t *pcm)
{
    int has_crc;
    int size = next_frame(m, &has_crc);
    if (!size) return 0;

    m->bp = 8 * (has_crc ? 6 : 4);
    m->bits = size * 8;

    const int mono = m->mode == 3;
    const int nch = mono ? 1 : 2;
    int bound = mono ? 0 : m->mode == 1 ? (int)(((m->buf[3] >> 4) & 3) + 1) << 2 : 32;
    int tab2 = MP2_QUANT_LUT_STEP_1[mono ? 0 : 1][m->bitrate_index];
    int tab3 = MP2_QUANT_LUT_STEP_2[tab2][m->samplerate_index];
    int sblimit = tab3 & 63;
    tab3 >>= 6;
    if (bound > sblimit) bound = sblimit;

    const mp2_quant_t *alloc[2][32];
    uint8_t scfsi[2][32];
    int scf[2][32][3];
    memset(alloc, 0, sizeof(alloc));

    for (int sb = 0; sb < sblimit; sb++) {
        int tab4 = MP2_QUANT_LUT_STEP_3[tab3][sb];
        int nread = sb < bound ? 2 : 1;
        for (int c = 0; c < nread; c++) {
            int qi = MP2_QUANT_LUT_STEP_4[tab4 & 15][rd(m, tab4 >> 4)];
            alloc[c][sb] = qi ? &MP2_QUANT_TAB[qi - 1] : NULL;
        }
        if (nread == 1) alloc[1][sb] = alloc[0][sb];
    }
    for (int sb = 0; sb < sblimit; sb++)
        for (int c = 0; c < nch; c++)
            if (alloc[c][sb]) scfsi[c][sb] = rd(m, 2);
    for (int sb = 0; sb < sblimit; sb++) {
        for (int c = 0; c < nch; c++) {
            if (!alloc[c][sb]) continue;
            int *sf = scf[c][sb];
            switch (scfsi[c][sb]) {
            case 0:
                sf[0] = rd(m, 6);
                sf[1] = rd(m, 6);
                sf[2] = rd(m, 6);
                break;
            case 1:
                sf[0] = sf[1] = rd(m, 6);
                sf[2] = rd(m, 6);
                break;
            case 2:
                sf[0] = sf[1] = sf[2] = rd(m, 6);
                break;
            default:
                sf[0] = rd(m, 6);
                sf[1] = sf[2] = rd(m, 6);
                break;
            }
        }
    }

    int out = 0;
    for (int part = 0; part < 3; part++) {
        for (int gr = 0; gr < 4; gr++) {
            int32_t mix[3][32];
            memset(mix, 0, sizeof(mix));
            for (int sb = 0; sb < sblimit; sb++) {
                const mp2_quant_t *q0 = alloc[0][sb], *q1 = alloc[1][sb];
                int raw0[3] = {0, 0, 0}, raw1[3] = {0, 0, 0};
                if (q0) read_raw(m, q0, raw0);
                if (nch == 2) {
                    if (sb < bound) {
                        if (q1) read_raw(m, q1, raw1);
                    } else if (q0) {
                        memcpy(raw1, raw0, sizeof(raw1)); /* intensity: shared samples, own scale factors */
                    }
                }
                int i0 = q0 ? (int)(q0 - MP2_QUANT_TAB) : 0;
                int i1 = q1 ? (int)(q1 - MP2_QUANT_TAB) : 0;
                int sf0 = q0 ? g_sf[scf[0][sb][part]] : 0;
                int sf1 = (nch == 2 && q1) ? g_sf[scf[1][sb][part]] : 0;
                for (int p = 0; p < 3; p++) {
                    int32_t a = q0 ? deq(raw0[p], g_qadj[i0], g_qscale[i0], sf0) : 0;
                    if (nch == 2) {
                        int32_t b = q1 ? deq(raw1[p], g_qadj[i1], g_qscale[i1], sf1) : 0;
                        mix[p][sb] = (a + b) * (1 << (SH - 1));
                    } else {
                        mix[p][sb] = a * (1 << SH);
                    }
                }
            }
            for (int p = 0; p < 3; p++) {
                synth(m, mix[p], pcm + out);
                out += 32;
            }
        }
    }
    return MP2_SAMPLES_PER_FRAME;
}
