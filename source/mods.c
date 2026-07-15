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

static inline uint8_t clamp8(int v){ return v<0?0:(v>255?255:(uint8_t)v); }

static inline uint16_t rgb_to_bgr555(int r, int g, int b) {
    return 0x8000 | (((uint8_t)b >> 3) << 10) | (((uint8_t)g >> 3) << 5) | ((uint8_t)r >> 3);
}

/* Convert YUV frame directly to BGR555 for DS display (skips RGB24 intermediate).
 * moflex==0 => YCgCo (native DS), else BT.601 YCbCr. */
static void frame_to_bgr555(const MoFrame *f, uint16_t *bgr555, int dw, int dh)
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
        uint16_t *d = bgr555 + (size_t)y * 256;
        for (int x = 0; x < dw; x++) {
            int c1 = c1_row[x >> 1] - 128;
            int c2 = c2_row[x >> 1] - 128;
            int yy = yr[x];
            int r, g, b;
            if (is_ycgco) {  /* YCgCo: c1=Cg, c2=Co */
                int t = yy - c1;
                r = clamp8(t + c2);
                g = clamp8(yy + c1);
                b = clamp8(t - c2);
            } else {  /* BT.601: c1=Cb, c2=Cr */
                r = clamp8(yy + ((91881  * c2) >> 16));
                g = clamp8(yy - ((22554  * c1) >> 16) - ((46802 * c2) >> 16));
                b = clamp8(yy + ((116130 * c1) >> 16));
            }
            d[x] = rgb_to_bgr555(r, g, b);
        }
    }
}

/* Convert one decoded YUV420P frame (coded planes) to a packed RGB24 buffer of
 * the display size. moflex==0 => YCgCo (native DS), else BT.601 YCbCr. */
static void frame_to_rgb(const MoFrame *f, uint8_t *rgb, int dw, int dh)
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
        uint8_t *d = rgb + (size_t)y * dw * 3;
        for (int x = 0; x < dw; x += 2, d += 6) {
            int c1 = c1_row[x >> 1] - 128;
            int c2 = c2_row[x >> 1] - 128;

            if (is_ycgco) {  /* YCgCo: c1=Cg, c2=Co */
                int t0 = yr[x] - c1;
                int r0 = clamp8(t0 + c2);
                int g0 = clamp8(yr[x] + c1);
                int b0 = clamp8(t0 - c2);
                d[0] = r0; d[1] = g0; d[2] = b0;
                if (x + 1 < dw) {
                    int t1 = yr[x + 1] - c1;
                    int r1 = clamp8(t1 + c2);
                    int g1 = clamp8(yr[x + 1] + c1);
                    int b1 = clamp8(t1 - c2);
                    d[3] = r1; d[4] = g1; d[5] = b1;
                }
            } else {  /* BT.601: c1=Cb, c2=Cr */
                int r0 = clamp8(yr[x] + ((91881  * c2) >> 16));
                int g0 = clamp8(yr[x] - ((22554  * c1) >> 16) - ((46802 * c2) >> 16));
                int b0 = clamp8(yr[x] + ((116130 * c1) >> 16));
                d[0] = r0; d[1] = g0; d[2] = b0;
                if (x + 1 < dw) {
                    int r1 = clamp8(yr[x + 1] + ((91881  * c2) >> 16));
                    int g1 = clamp8(yr[x + 1] - ((22554  * c1) >> 16) - ((46802 * c2) >> 16));
                    int b1 = clamp8(yr[x + 1] + ((116130 * c1) >> 16));
                    d[3] = r1; d[4] = g1; d[5] = b1;
                }
            }
        }
        if (dw & 1) {
            uint8_t *d = rgb + (size_t)y * dw * 3 + (dw - 1) * 3;
            int c1 = c1_row[(dw - 1) >> 1] - 128;
            int c2 = c2_row[(dw - 1) >> 1] - 128;
            int yy = yr[dw - 1];
            int r, g, bl;
            if (is_ycgco) {
                int t = yy - c1;
                r = clamp8(t + c2);
                g = clamp8(yy + c1);
                bl = clamp8(t - c2);
            } else {
                r = clamp8(yy + ((91881  * c2) >> 16));
                g = clamp8(yy - ((22554  * c1) >> 16) - ((46802 * c2) >> 16));
                bl = clamp8(yy + ((116130 * c1) >> 16));
            }
            d[0] = r; d[1] = g; d[2] = bl;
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
    uint8_t *rgb = malloc((size_t)dw * dh * 3);
    if (!dec || !rgb) { if (sx_on) sx_close(&sx); free(rgb); if (dec) mobi_close(dec); fclose(fp); return -1; }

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

    vid_ds_clear();

    PbCtrl ctrl; pb_init(&ctrl, nframes);
    int stop = 0, unsupported = 0;
    uint32_t prof_decode = 0, prof_convert = 0, prof_draw = 0, prof_audio = 0, prof_wait = 0;
    int prof_frames = 0;
    timerStart(3, ClockDivider_1, 0, NULL);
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
        u16 t0 = timerElapsed(3);
        if (mobi_decode(dec, chunk, size, &out) < 0 || !out) {
            unsupported = 1;
            break;
        }
        u16 t1 = timerElapsed(3);

        frame_to_rgb(out, rgb, dw, dh);
        u16 t2 = timerElapsed(3);
        vid_ds_draw_rgb24(rgb, dw, dh);
        u16 t3 = timerElapsed(3);

        /* decode + stream this frame's SX audio before pacing the frame */
        if (sx_on)
            sx_frame(&sx, chunk, (int)size, mobi_consumed_bytes(dec), out->key_frame, word & 0x3FFF);
        u16 t4 = timerElapsed(3);

        pb_wait(&ctrl, (int)i, vpf);
        u16 t5 = timerElapsed(3);

        prof_decode += t1 - t0;
        prof_convert += t2 - t1;
        prof_draw += t3 - t2;
        prof_audio += t4 - t3;
        prof_wait += t5 - t4;
        prof_frames++;
        if (prof_frames == 30) {
            u32 total = prof_decode + prof_convert + prof_draw + prof_audio + prof_wait;
            iprintf("Profile (30 frames):\n");
            iprintf("  decode:  %5u (%3u%%)\n", prof_decode / prof_frames, (prof_decode*100)/total);
            iprintf("  convert: %5u (%3u%%)\n", prof_convert / prof_frames, (prof_convert*100)/total);
            iprintf("  draw:    %5u (%3u%%)\n", prof_draw / prof_frames, (prof_draw*100)/total);
            iprintf("  audio:   %5u (%3u%%)\n", prof_audio / prof_frames, (prof_audio*100)/total);
            iprintf("  wait:    %5u (%3u%%)\n", prof_wait / prof_frames, (prof_wait*100)/total);
            prof_decode = prof_convert = prof_draw = prof_audio = prof_wait = prof_frames = 0;
        }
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
    free(rgb);
    mobi_close(dec);
    fclose(fp);
    vid_ds_clear();
    return unsupported ? -1 : 0;
}
