#include <nds.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "modsaud.h"
#include "sndstream.h"

/* ===================================================================== *
 *  Shared helpers                                                        *
 * ===================================================================== */

static inline int clip16(int v)
{
    if (v > 32767) return 32767;
    if (v < -32768) return -32768;
    return v;
}

/* Ensure the per-channel scratch holds `n` int16 samples per channel. */
static int16_t *tmp_ensure(MaStream *s, int n_per_ch)
{
    int need = n_per_ch * 2; /* two channels' worth */
    if (need > s->tmpcap) {
        int16_t *nb = realloc(s->tmp, need * (int)sizeof(int16_t));
        if (!nb) return NULL;
        s->tmp = nb;
        s->tmpcap = need;
    }
    return s->tmp;
}

/* Downmix a decoded 256-sample block (planar in scratch: ch0 then ch1) to mono
 * in place at the front of the scratch and push it. */
static void push_block(MaStream *s, int16_t *buf, int nsamp)
{
    if (s->nch == 2) {
        int16_t *l = buf, *r = buf + nsamp;
        for (int i = 0; i < nsamp; i++)
            buf[i] = (int16_t)((l[i] + r[i]) / 2);
    }
    snd_stream_push(buf, nsamp);
}

/* ===================================================================== *
 *  IMA-ADPCM (Nintendo DS)                                               *
 * ===================================================================== */

static const int16_t ima_step[89] = {
    7,    8,     9,     10,    11,    12,    13,    14,    16,    17,    19,    21,    23,    25,   28,
    31,   34,    37,    41,    45,    50,    55,    60,    66,    73,    80,    88,    97,    107,  118,
    130,  143,   157,   173,   190,   209,   230,   253,   279,   307,   337,   371,   408,   449,  494,
    544,  598,   658,   724,   796,   876,   963,   1060,  1166,  1282,  1411,  1552,  1707,  1878, 2066,
    2272, 2499,  2749,  3024,  3327,  3660,  4026,  4428,  4871,  5358,  5894,  6484,  7132,  7845, 8630,
    9493, 10442, 11487, 12635, 13899, 15289, 16818, 18500, 20350, 22385, 24623, 27086, 29794, 32767};
static const int8_t ima_index[16] = {-1, -1, -1, -1, 2, 4, 6, 8, -1, -1, -1, -1, 2, 4, 6, 8};

/* adpcm_ima_expand_nibble_ref: the "series" form the NDS codec uses. */
static inline int16_t ima_expand(int *predictor, int *step_index, int nibble)
{
    int step = ima_step[*step_index];
    int diff = step >> 3;
    if (nibble & 4) diff += step;
    if (nibble & 2) diff += step >> 1;
    if (nibble & 1) diff += step >> 2;
    if (nibble & 8) diff = -diff;

    int p = clip16(*predictor + diff);
    int si = *step_index + ima_index[nibble & 0x0F];
    if (si < 0)
        si = 0;
    else if (si > 88)
        si = 88;
    *predictor = p;
    *step_index = si;
    return (int16_t)p;
}

static void adpcm_frame(MaStream *s, const uint8_t *chunk, int size, int vfield, int key_frame, unsigned blocks)
{
    if (blocks == 0) return;
    int ch = s->nch;
    const uint8_t *p = chunk + vfield;
    const uint8_t *end = chunk + size;
    if (key_frame) p += 4; /* re-prime word */

    int16_t *scratch = tmp_ensure(s, 256);
    if (!scratch) return;

    for (unsigned b = 0; b < blocks; b++) {
        for (int c = 0; c < ch; c++) {
            if (key_frame && b == 0) {
                if (p + 4 > end) return;
                /* The primer is the encoder's IMA state at this frame's start,
                 * emitted at every keyframe for seeking. In LINEAR playback our
                 * carried state already equals it, so applying it is a no-op at
                 * best and a click if our decode drifted a hair -- so only apply
                 * it when we actually need to resync (start / after a seek). The
                 * bytes are always present, so always advance past them. */
                if (s->need_prime) {
                    s->step_index[c] = p[0] | (p[1] << 8);
                    s->predictor[c] = (int16_t)(p[2] | (p[3] << 8));
                    if ((unsigned)s->step_index[c] > 88u) s->step_index[c] = 88;
                }
                p += 4;
            }
            if (p + 128 > end) return;
            int16_t *o = scratch + c * 256;
            for (int n = 0; n < 128; n++) {
                int v = *p++;
                *o++ = ima_expand(&s->predictor[c], &s->step_index[c], v & 0x0F);
                *o++ = ima_expand(&s->predictor[c], &s->step_index[c], v >> 4);
            }
        }
        push_block(s, scratch, 256);
    }
    if (key_frame) s->need_prime = 0; /* resynced (or intentionally kept state) */
}

/* ===================================================================== *
 *  PCM16 (planar per 512-byte / 256-sample block)                        *
 * ===================================================================== */

static void pcm_frame(MaStream *s, const uint8_t *chunk, int size, unsigned blocks)
{
    int ch = s->nch;
    int blk = ch * 512;
    int audio_size, start;

    /* Match the demuxer split: a valid [pad<=3][0x00][asize u16le] suffix wins
     * over the block count (a keyframe/scene-cut chunk can carry a bogus block
     * count that the suffix corrects — e.g. asize=1 => zero real blocks). */
    int stored = (size >= 4) ? (chunk[size - 2] | (chunk[size - 1] << 8)) : 0;
    int spad = (size >= 4) ? chunk[size - 4] : 255;
    if (stored > 0 && stored <= size && spad <= 3) {
        audio_size = stored;
        start = size - 4 - spad - stored;
    } else {
        audio_size = (int)blocks * blk;
        start = size - audio_size;
    }
    if (start < 0 || audio_size < blk) return;

    int nfull = audio_size / blk; /* discard any trailing partial block */
    int16_t *scratch = tmp_ensure(s, 256);
    if (!scratch) return;

    const uint8_t *p = chunk + start;
    for (int b = 0; b < nfull; b++) {
        for (int c = 0; c < ch; c++) {
            int16_t *o = scratch + c * 256;
            for (int n = 0; n < 256; n++) {
                o[n] = (int16_t)(p[0] | (p[1] << 8));
                p += 2;
            }
        }
        push_block(s, scratch, 256);
    }
}

/* ===================================================================== *
 *  FastAudio (MOFLEX float lattice)                                      *
 * ===================================================================== */

#define P2_116 8.3076749736557242e+34 /* powf(2.f, 116.f) */

static void fastaudio_build_table(float t[8][64])
{
    for (int i = 0; i < 8; i++)
        t[0][i] = (i - 159.5f) / 160.f;
    for (int i = 0; i < 11; i++)
        t[0][i + 8] = (i - 37.5f) / 40.f;
    for (int i = 0; i < 27; i++)
        t[0][i + 8 + 11] = (i - 13.f) / 20.f;
    for (int i = 0; i < 11; i++)
        t[0][i + 8 + 11 + 27] = (i + 27.5f) / 40.f;
    for (int i = 0; i < 7; i++)
        t[0][i + 8 + 11 + 27 + 11] = (i + 152.5f) / 160.f;
    memcpy(t[1], t[0], sizeof(t[0]));
    for (int i = 0; i < 7; i++)
        t[2][i] = (i - 33.5f) / 40.f;
    for (int i = 0; i < 25; i++)
        t[2][i + 7] = (i - 13.f) / 20.f;
    for (int i = 0; i < 32; i++)
        t[3][i] = -t[2][31 - i];
    for (int i = 0; i < 16; i++)
        t[4][i] = i * 0.22f / 3.f - 0.6f;
    for (int i = 0; i < 16; i++)
        t[5][i] = i * 0.20f / 3.f - 0.3f;
    for (int i = 0; i < 8; i++)
        t[6][i] = i * 0.36f / 3.f - 0.4f;
    for (int i = 0; i < 8; i++)
        t[7][i] = i * 0.34f / 3.f - 0.2f;
}

static const uint8_t fa_bits[8] = {6, 6, 5, 5, 4, 0, 3, 3};

static int fa_read_bits(int bits, int *ppos, const unsigned *src)
{
    int pos = *ppos;
    pos += bits;
    int r = src[(pos - 1) / 32] >> ((-pos) & 31);
    *ppos = pos;
    return r & ((1 << bits) - 1);
}

static inline float int2float(uint32_t u)
{
    union
    {
        uint32_t i;
        float f;
    } t;
    t.i = u;
    return t.f;
}

/* Fixed-point lattice constants. Coeffs Q18, state Q28. Validated on-host vs the
 * float reference: ~2 LSB mean error over the coefficient range the tables
 * produce (transparent). STATE_CLAMP guards int32 against a pathological
 * (unstable) coefficient run wrapping; real trained coeffs never reach it. */
#define FA_CB          18
#define FA_SB          28
#define FA_STATE_CLAMP (1 << 30)

static inline int fa_clampstate(int v)
{
    if (v > FA_STATE_CLAMP) return FA_STATE_CLAMP;
    if (v < -FA_STATE_CLAMP) return -FA_STATE_CLAMP;
    return v;
}

/* Decode one channel's 256-sample subframe (40 bytes = 10 le32) to int16 out.
 * ARM mode (not THUMB): the fixed-point lattice's 32x32->64 products emit SMULL
 * in ARM but call the slow __aeabi_lmul in THUMB -- the whole point of going
 * fixed-point is lost otherwise. */
__attribute__((target("arm"))) static void fastaudio_subframe(MaStream *s, int c, const uint8_t *in, int16_t *out)
{
    unsigned src[10];
    int inds[4], pads[4];
    float m[8];
    float band[256]; /* per-band amplitudes from the bitstream (setup only) */
    int pos = 0;

    for (int i = 0; i < 10; i++)
        src[i] = (unsigned)in[i * 4] | ((unsigned)in[i * 4 + 1] << 8) | ((unsigned)in[i * 4 + 2] << 16) |
                 ((unsigned)in[i * 4 + 3] << 24);

    memset(band, 0, sizeof(band));

    for (int i = 0; i < 8; i++)
        m[7 - i] = s->table[i][fa_read_bits(fa_bits[i], &pos, src)];
    for (int i = 0; i < 4; i++)
        inds[3 - i] = fa_read_bits(6, &pos, src);
    for (int i = 0; i < 4; i++)
        pads[3 - i] = fa_read_bits(2, &pos, src);

    for (int i = 0, index5 = 0; i < 4; i++) {
        float value = int2float((unsigned)((inds[i] + 1) << 20)) * (float)P2_116;
        for (int j = 0, tmp = 0; j < 21; j++) {
            float v_out;
            if (j == 20)
                v_out = (float)tmp - 7.0f;
            else
                v_out = 2.0f * fa_read_bits(3, &pos, src) - 7.0f;
            band[i * 64 + pads[i] + j * 3] = value * v_out;
            if (j % 10 == 9) tmp = 4 * tmp + fa_read_bits(2, &pos, src);
            if (j == 20) {
                int t5 = 2 * index5 + tmp % 2;
                index5 = t5 < 63 ? t5 : 63;
            }
        }
        m[2] = s->table[5][index5];
    }

    /* 8-tap lattice + one-pole smoother, fixed-point. */
    int mfx[8];
    for (int j = 0; j < 8; j++)
        mfx[j] = (int)(m[j] * (float)(1 << FA_CB));
    int *fch = s->f[c];    /* Q28 */
    int last = s->last[c]; /* Q28 */
    for (int i = 0; i < 256; i++) {
        int x = (int)(band[i] * (float)(1 << FA_SB)); /* Q28 */
        for (int j = 0; j < 8; j++) {
            x -= (int)(((int64_t)mfx[j] * fch[j]) >> FA_CB);
            fch[j] = fa_clampstate(fch[j] + (int)(((int64_t)mfx[j] * x) >> FA_CB));
        }
        x = fa_clampstate(x);
        memmove(&fch[0], &fch[1], sizeof(int) * 7);
        fch[7] = x;
        last = x + (int)(((int64_t)last * 56361) >> 16); /* * 0.86 (Q16) */
        /* Q28 -> int16: result = 2*last, sample = result*32768 = last >> (28-16). */
        out[i] = (int16_t)clip16(last >> (FA_SB - 16));
    }
    s->last[c] = last;
}

static void fastaudio_frame(MaStream *s, const uint8_t *chunk, int size, int vfield, int key_frame, unsigned blocks)
{
    if (blocks == 0) return;
    int ch = s->nch;
    int start = vfield + (key_frame ? 4 : 0); /* keyframe word precedes blocks */
    int audio_size = (int)blocks * ch * 40;
    if (start < 0 || start + audio_size > size) return;

    int16_t *scratch = tmp_ensure(s, 256);
    if (!scratch) return;

    const uint8_t *p = chunk + start;
    for (unsigned b = 0; b < blocks; b++) {
        for (int c = 0; c < ch; c++) {
            fastaudio_subframe(s, c, p, scratch + c * 256); /* writes int16 direct */
            p += 40;
        }
        push_block(s, scratch, 256);
    }
}

/* ===================================================================== *
 *  Public API                                                            *
 * ===================================================================== */

int ma_open(MaStream *s, int codec, int nch, int arate)
{
    memset(s, 0, sizeof(*s));
    if (nch < 1 || nch > 2) return -1;
    if (codec != 2 && codec != 3 && codec != 4) return -1;
    s->codec = codec;
    s->nch = nch;
    s->need_prime = 1; /* first keyframe must set the initial ADPCM state */
    if (codec == 2) fastaudio_build_table(s->table);
    snd_stream_start(arate);
    return 0;
}

void ma_reprime(MaStream *s)
{
    s->need_prime = 1;
}

void ma_frame(MaStream *s, const uint8_t *chunk, int size, int vfield, int key_frame, unsigned blocks)
{
    if (!s->codec) return;
    switch (s->codec) {
    case 2:
        fastaudio_frame(s, chunk, size, vfield, key_frame, blocks);
        break;
    case 3:
        adpcm_frame(s, chunk, size, vfield, key_frame, blocks);
        break;
    case 4:
        pcm_frame(s, chunk, size, blocks);
        break;
    }
}

void ma_close(MaStream *s)
{
    free(s->tmp);
    snd_stream_stop();
    memset(s, 0, sizeof(*s));
}
