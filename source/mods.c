#include <nds.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "mods.h"
#include "mobi_dec.h"
#include "vx_audio.h"
#include "mobi_bits.h"
#include "video_ds.h"
#include "pbctrl.h"
#include "sndstream.h"

/* ---- little-endian file helpers ------------------------------------- */
static unsigned rl16(FILE *f){ int a=fgetc(f),b=fgetc(f); return (a&0xFF)|((b&0xFF)<<8); }
static unsigned rl32(FILE *f){ unsigned a=rl16(f),b=rl16(f); return a|(b<<16); }

/* Per-channel clamp+shift+pack LUTs for BGR555: index (value + 256), value may
 * be out of [0,255] before clamping. r5 holds bits 0-4, g5 bits 5-9, b5 bits
 * 10-14, each already the clamped 5-bit channel shifted into place. Verified
 * bit-identical to the arithmetic clamp8()/rgb_to_bgr555() path over the full
 * Y/chroma input space, index range [1,767] within the 1024-entry tables. */
static uint16_t g_r5[1024], g_g5[1024], g_b5[1024];
static int g_lut_ready;
static void build_bgr555_lut(void)
{
    for (int i = 0; i < 1024; i++) {
        int v = i - 256;
        if (v < 0) v = 0; else if (v > 255) v = 255;
        int c = v >> 3;
        g_r5[i] = c;
        g_g5[i] = c << 5;
        g_b5[i] = c << 10;
    }
    g_lut_ready = 1;
}

/* Convert YUV frame directly to BGR555 for DS display (skips RGB24 intermediate).
 * moflex==0 => YCgCo (native DS), else BT.601 YCbCr. Chroma-derived offsets are
 * computed once per 2x1 luma pair (YUV420P), then each channel is clamped and
 * packed with a table lookup instead of a branch. `stride` is in u16s.
 * Built in ARM mode (not THUMB): this is the hottest per-frame loop. noinline
 * keeps it a standalone ARM function (else it inlines into THUMB mods_play). */
__attribute__((target("arm"), noinline))
static void frame_to_bgr555(const MoFrame *f, uint16_t *bgr555, int dw, int dh, int stride)
{
    const uint8_t *Y  = f->data[0];
    const uint8_t *P1 = f->data[1];   /* YCgCo: Cg   | YCbCr: Cb */
    const uint8_t *P2 = f->data[2];   /* YCgCo: Co   | YCbCr: Cr */
    int ls0 = f->linesize[0], ls1 = f->linesize[1], ls2 = f->linesize[2];
    int is_ycgco = !f->moflex;

    for (int y = 0; y < dh; y++) {
        const uint8_t *yr = Y + y * ls0;
        const uint8_t *c1_row = P1 + (y >> 1) * ls1;
        const uint8_t *c2_row = P2 + (y >> 1) * ls2;
        uint16_t *d = bgr555 + (size_t)y * stride;
        int x = 0;
        for (; x + 1 < dw; x += 2, d += 2) {
            int c1 = c1_row[x >> 1] - 128;
            int c2 = c2_row[x >> 1] - 128;
            int rOff, gOff, bOff;
            if (is_ycgco) {  /* R=Y+(Co-Cg), G=Y+Cg, B=Y-(Cg+Co) */
                rOff = c2 - c1; gOff = c1; bOff = -(c1 + c2);
            } else {         /* BT.601 */
                rOff = (91881 * c2) >> 16;
                gOff = -((22554 * c1) >> 16) - ((46802 * c2) >> 16);
                bOff = (116130 * c1) >> 16;
            }
            int y0 = yr[x], y1 = yr[x + 1];
            d[0] = 0x8000 | g_b5[y0 + bOff + 256] | g_g5[y0 + gOff + 256] | g_r5[y0 + rOff + 256];
            d[1] = 0x8000 | g_b5[y1 + bOff + 256] | g_g5[y1 + gOff + 256] | g_r5[y1 + rOff + 256];
        }
        if (x < dw) {
            int c1 = c1_row[x >> 1] - 128, c2 = c2_row[x >> 1] - 128, yy = yr[x];
            int rOff, gOff, bOff;
            if (is_ycgco) { rOff = c2 - c1; gOff = c1; bOff = -(c1 + c2); }
            else {
                rOff = (91881 * c2) >> 16;
                gOff = -((22554 * c1) >> 16) - ((46802 * c2) >> 16);
                bOff = (116130 * c1) >> 16;
            }
            d[0] = 0x8000 | g_b5[yy + bOff + 256] | g_g5[yy + gOff + 256] | g_r5[yy + rOff + 256];
        }
    }
}

/* ---- streaming SX audio (retail acodec==1): decode each frame's AFrames
 * inline during playback and push them to the sound stream. State (LPC/scale)
 * is carried across frames per channel; stereo is downmixed to mono. */
typedef struct { VxAudio *a[2]; int nch; uint8_t *abuf; int acap; } SxStream;

static int sx_open(SxStream *s, FILE *fp, unsigned aoff, int achan, int arate)
{
    memset(s, 0, sizeof(*s));
    if (achan < 1 || achan > 2) return -1;
    uint8_t *cbk = malloc(VXA_EXTRADATA_SIZE);
    if (!cbk) return -1;
    for (int c = 0; c < achan; c++) {
        fseek(fp, aoff + (long)c * VXA_EXTRADATA_SIZE, SEEK_SET);
        if (fread(cbk, 1, VXA_EXTRADATA_SIZE, fp) != VXA_EXTRADATA_SIZE) { free(cbk); goto fail; }
        s->a[c] = vxa_open(cbk);
        if (!s->a[c]) { free(cbk); goto fail; }
    }
    free(cbk);
    s->nch = achan;
    snd_stream_start(arate);
    return 0;
fail:
    for (int c = 0; c < 2; c++) if (s->a[c]) vxa_close(s->a[c]);
    memset(s, 0, sizeof(*s));
    return -1;
}

/* Decode the audio tail of one frame chunk (already read) and stream it. */
static void sx_frame(SxStream *s, const uint8_t *chunk, int size, int consumed,
                     int key_frame, unsigned periods)
{
    if (!s->nch || periods == 0) return;
    int audio_start = consumed + (key_frame ? 4 : 0);   /* skip keyframe reprime */
    int audio_size = size - audio_start;
    if (audio_start < 0 || audio_size <= 0) return;
    int pad = (audio_size + 1) & ~1;
    if (pad > s->acap) { uint8_t *nb = realloc(s->abuf, pad); if (!nb) return; s->abuf = nb; s->acap = pad; }
    for (int k = 0; k + 1 < audio_size; k += 2) { s->abuf[k] = chunk[audio_start+k+1]; s->abuf[k+1] = chunk[audio_start+k]; }
    if (audio_size & 1) s->abuf[audio_size-1] = chunk[audio_start+audio_size-1];

    BitReader gb; br_init(&gb, s->abuf, pad);
    for (unsigned p = 0; p < periods; p++) {
        int16_t chb[2][VXA_AFRAME_SAMPLES], mono[VXA_AFRAME_SAMPLES];
        int bad = 0;
        for (int c = 0; c < s->nch; c++) if (vxa_decode(s->a[c], &gb, 1, chb[c]) < 0) { bad = 1; break; }
        if (bad) break;
        if (s->nch == 2) for (int i = 0; i < VXA_AFRAME_SAMPLES; i++) mono[i] = (chb[0][i] + chb[1][i]) / 2;
        else             memcpy(mono, chb[0], VXA_AFRAME_SAMPLES * 2);
        snd_stream_push(mono, VXA_AFRAME_SAMPLES);
    }
}

static void sx_close(SxStream *s)
{
    for (int c = 0; c < 2; c++) if (s->a[c]) vxa_close(s->a[c]);
    free(s->abuf);
    snd_stream_stop();
    memset(s, 0, sizeof(*s));
}

int mods_play(const char *path)
{
    FILE *fp = fopen(path, "rb");
    if (!fp) return -1;

    uint8_t magic[8];
    if (fread(magic, 1, 8, fp) != 8 || memcmp(magic, "MODSN3\x0a\x00", 8) != 0) {
        fclose(fp); return -1;
    }

    unsigned nframes = rl32(fp);          /* 0x08 */
    unsigned width   = rl32(fp);          /* 0x0C */
    unsigned height  = rl32(fp);          /* 0x10 */
    unsigned fps_num = rl32(fp);          /* 0x14 */
    unsigned acodec  = rl16(fp);          /* 0x18: 1=SX/codebook */
    unsigned achan   = rl16(fp);          /* 0x1A */
    unsigned arate   = rl32(fp);          /* 0x1C */
    fseek(fp, 0x24, SEEK_SET);
    unsigned acodec_info_off = rl32(fp);  /* 0x24: SX codebooks; also end of frame data */
    unsigned kf_table_off    = rl32(fp);  /* 0x28 */
    unsigned nkf             = rl32(fp);  /* 0x2C: keyframe count */

    if (nframes == 0 || width == 0 || height == 0) { fclose(fp); return -1; }

    /* keyframe table [u32 frame_no][u32 data_offset], for LEFT/RIGHT seeking */
    if (nkf > 8192) nkf = 8192;
    uint32_t *kf_frame = NULL, *kf_off = NULL;
    if (nkf > 0) {
        kf_frame = malloc((size_t)nkf * 4);
        kf_off   = malloc((size_t)nkf * 4);
        if (kf_frame && kf_off) {
            fseek(fp, kf_table_off, SEEK_SET);
            for (unsigned k = 0; k < nkf; k++) { kf_frame[k] = rl32(fp); kf_off[k] = rl32(fp); }
        } else { free(kf_frame); free(kf_off); kf_frame = kf_off = NULL; nkf = 0; }
    }

    long frame_data_end = (acodec_info_off > kf_table_off) ? (long)acodec_info_off : 0;

    /* Coded dimensions are macroblock (16px) aligned. */
    int cw = (width  + 15) & ~15;
    int ch = (height + 15) & ~15;
    int dw = width  < VID_DS_W ? width  : VID_DS_W;
    int dh = height < VID_DS_H ? height : VID_DS_H;

    /* ---- retail SX audio (acodec==1): stream inline, no pre-decode pass ---- */
    SxStream sx; int sx_on = 0;
    if (acodec == 1 && achan >= 1 && achan <= 2 && arate > 0 && acodec_info_off > 0)
        sx_on = (sx_open(&sx, fp, acodec_info_off, (int)achan, (int)arate) == 0);

    MobiDecoder *dec = mobi_open(cw, ch);
    if (!dec) { if (sx_on) sx_close(&sx); fclose(fp); return -1; }

    /* First frame offset lives in the keyframe table: [u32 frame_no][u32 off]. */
    fseek(fp, kf_table_off + 4, SEEK_SET);
    long first = (long)rl32(fp);
    fseek(fp, first, SEEK_SET);

    double fps = fps_num ? (double)fps_num / 16777216.0 : 15.0;
    if (fps < 1.0) fps = 15.0;
    int vpf = (int)(60.0 / fps + 0.5);
    if (vpf < 1) vpf = 1;

    uint8_t *chunk = NULL;
    int chunk_cap = 0;

    if (!g_lut_ready) build_bgr555_lut();
    vid_ds_clear();

    PbCtrl ctrl; pb_init(&ctrl, nframes);
    int stop = 0, unsupported = 0;
    for (unsigned i = 0; i < nframes && !stop; i++) {
        long pos = ftell(fp);
        if (frame_data_end && pos >= frame_data_end) break;

        unsigned word;
        {
            int a = fgetc(fp);
            if (a < 0) break;
            unsigned b = fgetc(fp) & 0xFF, c = fgetc(fp) & 0xFF, d = fgetc(fp) & 0xFF;
            word = (a & 0xFF) | (b << 8) | (c << 16) | (d << 24);
        }
        unsigned size = word >> 14;          /* low 14 bits are chunk flags */
        if (size == 0 || size > (16u << 20)) break;

        if ((int)size > chunk_cap) {
            uint8_t *nb = realloc(chunk, size);
            if (!nb) break;
            chunk = nb; chunk_cap = size;
        }
        if (fread(chunk, 1, size, fp) != size) break;

        MoFrame *out = NULL;
        /* Feed the whole chunk; the MobiClip decoder stops after the video
         * bitstream and ignores any embedded audio tail. */
        if (mobi_decode(dec, chunk, size, &out) < 0 || !out) {
            unsupported = 1;
            break;
        }

        /* YUV -> BGR555 straight into the top-screen framebuffer (no RGB24). */
        {
            int stride;
            uint16_t *fb = vid_ds_lock_top(dw, dh, &stride);
            if (fb) frame_to_bgr555(out, fb, dw, dh, stride);
        }

        /* decode + stream this frame's SX audio before pacing the frame */
        if (sx_on)
            sx_frame(&sx, chunk, (int)size, mobi_consumed_bytes(dec), out->key_frame, word & 0x3FFF);

        pb_wait(&ctrl, (int)i, vpf);
        if (ctrl.stop) stop = 1;

        /* LEFT/RIGHT: jump to the previous/next keyframe (intra, so no decoder
         * reset needed) and resync the SX audio to that position. */
        if (ctrl.seek_delta && nkf > 0 && !stop) {
            int ki = 0;
            for (unsigned j = 0; j < nkf; j++) { if ((int)kf_frame[j] <= (int)i) ki = (int)j; else break; }
            ki += ctrl.seek_delta;
            if (ki < 0) ki = 0;
            if (ki >= (int)nkf) ki = (int)nkf - 1;
            fseek(fp, kf_off[ki], SEEK_SET);
            i = kf_frame[ki] - 1;               /* for-loop i++ lands on kf_frame[ki] */
            /* the keyframe's first AFrame is intra (self-resets the SX state),
             * so just drop the buffered audio and let it refill from here. */
            if (sx_on) snd_stream_flush();
        }
    }

    if (unsupported) {
        iprintf("\n  MODS: unsupported video\n  (retail H.264?)\n");
        for (int i = 0; i < 120; i++) { swiWaitForVBlank(); scanKeys(); if (keysDown() & (KEY_B | KEY_START)) break; }
    }

    if (sx_on) sx_close(&sx);
    free(kf_frame); free(kf_off);
    free(chunk);
    mobi_close(dec);
    fclose(fp);
    vid_ds_clear();
    return unsupported ? -1 : 0;
}
