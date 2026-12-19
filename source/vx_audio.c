/* ActImagine / MobiClip DS (.vx) audio decoder. See vx_audio.h.
 * Straight port of mobipeg libavcodec/vx_audio.c (decode_aframe + helpers).
 * BitReader (mobi_bits.h) is MSB-first, so br_get(gb,n) == ffmpeg get_bits. */
#include <stdlib.h>
#include <string.h>
#ifdef ARM9
#include <nds.h>
#else
#define ITCM_CODE
#endif
#include "vx_audio.h"

#define AFRAME_SAMPLES VXA_AFRAME_SAMPLES

static inline int imin(int a, int b)
{
    return a < b ? a : b;
}
static inline int imin3(int a, int b, int c)
{
    return imin(imin(a, b), c);
}
static inline int16_t clip_s16(int v)
{
    return v < -32768 ? -32768 : (v > 32767 ? 32767 : (int16_t)v);
}

static inline uint16_t rl16(const uint8_t *p)
{
    return p[0] | (p[1] << 8);
}
static inline uint32_t rl32(const uint8_t *p)
{
    return rl16(p) | ((uint32_t)rl16(p + 2) << 16);
}

typedef struct {
    int16_t lpc_codebooks[3][64][8];
    uint16_t scale_modifiers[8];
    int32_t lpc_base[8];
    uint32_t scale_initial;
} AudioExtraData;

struct VxAudio {
    AudioExtraData ed;
    /* per-stream state carried across AFrames */
    int have_prev, have_prev2;
    int pulses_prev[AFRAME_SAMPLES];
    int pulses_prev2[AFRAME_SAMPLES];
    int samples_prev[8];
    int scale_prev;
    int lpc_filter_prev[8];
    int influence_prev[8];
};

static const uint8_t pulse_data_len[4] = {8, 5, 4, 3};
static const uint8_t pulse_distance[4] = {3, 3, 4, 5};

VxAudio *vxa_open(const uint8_t *p)
{
    VxAudio *a = calloc(1, sizeof(*a));
    if (!a) return NULL;
    AudioExtraData *ed = &a->ed;
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 64; j++)
            for (int k = 0; k < 8; k++) {
                ed->lpc_codebooks[i][j][k] = (int16_t)rl16(p);
                p += 2;
            }
    for (int i = 0; i < 8; i++) {
        ed->scale_modifiers[i] = rl16(p);
        p += 2;
    }
    for (int i = 0; i < 8; i++) {
        ed->lpc_base[i] = (int32_t)rl32(p);
        p += 4;
    }
    ed->scale_initial = rl32(p);
    return a;
}

void vxa_close(VxAudio *a)
{
    free(a);
}

static void unpack_pulse_values(int mode, const uint16_t *pulse_data, int *out, int *out_qty)
{
    int n = 0;
    if (mode == 0) {
        for (int i = 0; i < 8; i++)
            for (int j = 16 - 3; j >= 0; j -= 3)
                out[n++] = (pulse_data[i] >> j) & 0x7;
        out[n++] = ((pulse_data[0] & 1) << 2) | ((pulse_data[1] & 1) << 1) | (pulse_data[2] & 1);
        out[n++] = ((pulse_data[3] & 1) << 2) | ((pulse_data[4] & 1) << 1) | (pulse_data[5] & 1);
        for (int i = 0; i < n; i++)
            out[i] = out[i] * 2 - 7;
    } else {
        int words = pulse_data_len[mode];
        for (int i = 0; i < words; i++)
            for (int j = 16 - 2; j >= 0; j -= 2)
                out[n++] = (pulse_data[i] >> j) & 0x3;
        for (int i = 0; i < n; i++)
            out[i] = out[i] * 2 - 3;
    }
    *out_qty = n;
}

/* Decode one 128-sample AFrame into out[] (contiguous mono). 0 ok, -1 error.
 * Built in ARM mode (not THUMB): the LPC-synth inner loop's 32x32->64 products
 * emit a single SMULL in ARM, but call the slow __aeabi_lmul in THUMB. */
ITCM_CODE __attribute__((target("arm"))) static int decode_aframe(VxAudio *s, BitReader *gb, int16_t *out)
{
    int word1, word2;
    int prev_frame_offset, scale_modifier_index, pulse_start_position, pulse_packing_mode;
    int lpc_idx[3];
    uint16_t pulse_data[8];
    int pulse_values[42], pulse_qty;
    int distance;
    int pulses[AFRAME_SAMPLES];
    int samples[AFRAME_SAMPLES];
    int scale;
    int lpc_filter[8];
    int influence[8];
    int quarters[4][8];

    if (br_left(gb) < 32) return -1;
    word1 = br_get(gb, 16);
    word2 = br_get(gb, 16);

    prev_frame_offset = (word1 >> 9) & 0x7f;
    scale_modifier_index = (word1 >> 6) & 0x7;
    pulse_start_position = (word2 >> 14) & 0x3;
    pulse_packing_mode = (word2 >> 12) & 0x3;
    lpc_idx[0] = word1 & 0x3f;
    lpc_idx[1] = (word2 >> 6) & 0x3f;
    lpc_idx[2] = word2 & 0x3f;

    if (br_left(gb) < 16 * pulse_data_len[pulse_packing_mode]) return -1;
    for (int i = 0; i < pulse_data_len[pulse_packing_mode]; i++)
        pulse_data[i] = br_get(gb, 16);
    unpack_pulse_values(pulse_packing_mode, pulse_data, pulse_values, &pulse_qty);

    if (prev_frame_offset != 0x7f && !s->have_prev) return -1;

    scale = s->have_prev ? s->scale_prev : (int)s->ed.scale_initial;
    if (prev_frame_offset == 0x7f) scale = (int)s->ed.scale_initial;
    scale = (scale * (int)s->ed.scale_modifiers[scale_modifier_index]) >> 13;

    if (prev_frame_offset == 0x7f)
        for (int i = 0; i < 8; i++)
            lpc_filter[i] = s->ed.lpc_base[i];
    else
        for (int i = 0; i < 8; i++)
            lpc_filter[i] = s->lpc_filter_prev[i];
    for (int k = 0; k < 8; k++) {
        int sum = 0;
        for (int i = 0; i < 3; i++)
            sum += s->ed.lpc_codebooks[i][lpc_idx[i]][k];
        lpc_filter[k] += sum;
    }

    distance = pulse_distance[pulse_packing_mode];

    if (prev_frame_offset < 0x7e) {
        int concat[AFRAME_SAMPLES * 2];
        for (int i = 0; i < AFRAME_SAMPLES; i++)
            concat[i] = s->have_prev2 ? s->pulses_prev2[i] : 0;
        for (int i = 0; i < AFRAME_SAMPLES; i++)
            concat[AFRAME_SAMPLES + i] = s->have_prev ? s->pulses_prev[i] : 0;
        for (int i = 0; i < AFRAME_SAMPLES; i++) {
            int volume = imin3(8, i + 1, AFRAME_SAMPLES - i);
            pulses[i] = (concat[i + 0x7f - prev_frame_offset] * volume) >> 4;
        }
    } else {
        memset(pulses, 0, sizeof(pulses));
    }

    /* Pulses land only at pulse_start_position + idx*distance; step those
     * directly instead of a per-sample modulo (avoids __aeabi_idivmod x128). */
    for (int idx = 0; idx < pulse_qty; idx++) {
        int i = pulse_start_position + idx * distance;
        if (i >= 0 && i < AFRAME_SAMPLES) pulses[i] += pulse_values[idx] * scale;
    }

    /* prev_sample_influence: recursive lattice transform of lpc_filter */
    {
        int psi[8], old[8];
        int len = 0;
        for (int i = 0; i < 8; i++) {
            int coeff = lpc_filter[i];
            memcpy(old, psi, sizeof(int) * len);
            for (int j = 0; j < i; j++)
                psi[j] = old[j] + (int)(((int64_t)old[i - j - 1] * coeff) >> 15);
            psi[i] = coeff;
            len = i + 1;
        }
        for (int i = 0; i < 8; i++)
            influence[i] = -(psi[i] >> 1);
    }

    if (prev_frame_offset != 0x7f) {
        for (int j = 0; j < 8; j++)
            quarters[3][j] = influence[j];
        for (int j = 0; j < 8; j++)
            quarters[1][j] = (s->influence_prev[j] + quarters[3][j]) >> 1;
        for (int j = 0; j < 8; j++)
            quarters[0][j] = (s->influence_prev[j] + quarters[1][j]) >> 1;
        for (int j = 0; j < 8; j++)
            quarters[2][j] = (quarters[1][j] + quarters[3][j]) >> 1;
    } else {
        for (int q = 0; q < 4; q++)
            for (int j = 0; j < 8; j++)
                quarters[q][j] = influence[j];
    }

    {
        /* history line: the last 8 samples of the previous AFrame, then this AFrame's samples, so
         * the 8 taps need no edge test */
        int hist[8 + AFRAME_SAMPLES];
        memcpy(hist, s->samples_prev, sizeof(s->samples_prev));
        for (int q = 0; q < 4; q++) {
            const int i0 = quarters[q][0], i1 = quarters[q][1], i2 = quarters[q][2], i3 = quarters[q][3];
            const int i4 = quarters[q][4], i5 = quarters[q][5], i6 = quarters[q][6], i7 = quarters[q][7];
            for (int i = q * (AFRAME_SAMPLES / 4); i < (q + 1) * (AFRAME_SAMPLES / 4); i++) {
                const int *h = hist + 8 + i;
                int64_t sample = (int64_t)pulses[i] * 0x4000;
                sample += (int64_t)h[-1] * i0;
                sample += (int64_t)h[-2] * i1;
                sample += (int64_t)h[-3] * i2;
                sample += (int64_t)h[-4] * i3;
                sample += (int64_t)h[-5] * i4;
                sample += (int64_t)h[-6] * i5;
                sample += (int64_t)h[-7] * i6;
                sample += (int64_t)h[-8] * i7;
                hist[8 + i] = (int)(sample >> 14);
            }
        }
        memcpy(samples, hist + 8, sizeof(samples));
    }

    for (int i = 0; i < AFRAME_SAMPLES; i++)
        out[i] = clip_s16(samples[i]);

    memcpy(s->pulses_prev2, s->pulses_prev, sizeof(s->pulses_prev2));
    s->have_prev2 = s->have_prev;
    memcpy(s->pulses_prev, pulses, sizeof(s->pulses_prev));
    memcpy(s->samples_prev, &samples[AFRAME_SAMPLES - 8], sizeof(s->samples_prev));
    s->scale_prev = scale;
    memcpy(s->lpc_filter_prev, lpc_filter, sizeof(s->lpc_filter_prev));
    memcpy(s->influence_prev, influence, sizeof(s->influence_prev));
    s->have_prev = 1;
    return 0;
}

__attribute__((target("arm"))) int vxa_decode(VxAudio *a, BitReader *gb, int nb_aframes, int16_t *out)
{
    int n = 0;
    for (int i = 0; i < nb_aframes; i++) {
        if (decode_aframe(a, gb, out + n) < 0) return -1;
        n += AFRAME_SAMPLES;
    }
    return n;
}
