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
#include "modsaud.h"

/* On-screen per-phase profiler: prints avg microseconds/frame for video decode,
 * YUV->BGR555 convert, and audio decode, plus effective fps, to the bottom
 * console (unused during MODS playback) once per second. Set to 0 to disable. */
#define MODS_PROFILE 1

/* ---- little-endian file helpers ------------------------------------- */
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

/* The clamp+shift+pack LUTs for BGR555 live in DTCM, shared with the other
 * players (video_ds.c). */
#define g_r5 vid_r5
#define g_g5 vid_g5
#define g_b5 vid_b5
/* BT.601 chroma contributions per raw chroma byte (same arithmetic as the generic loop). */
static int16_t bt601_r[256], bt601_g1[256], bt601_g2[256], bt601_b[256];
static int g_lut_ready;
static void build_bgr555_lut(void)
{
    vid_ds_build_lut();
    for (int i = 0; i < 256; i++) {
        const int c = i - 128;
        bt601_r[i] = (91881 * c) >> 16;
        bt601_g1[i] = -((22554 * c) >> 16);
        bt601_g2[i] = -((46802 * c) >> 16);
        bt601_b[i] = (116130 * c) >> 16;
    }
    g_lut_ready = 1;
}

/* Convert YUV frame directly to BGR555 for DS display (skips RGB24 intermediate).
 * moflex==0 => YCgCo (native DS), else BT.601 YCbCr. Chroma-derived offsets are
 * computed once per 2x1 luma pair (YUV420P), then each channel is clamped and
 * packed with a table lookup instead of a branch. `stride` is in u16s.
 * Only the macroblocks marked in `dirty` (16x16, `mbw` per row) are converted and
 * then cleared; the rest of the picture is still in VRAM from an earlier frame.
 * Built in ARM mode (not THUMB): this is the hottest per-frame loop. noinline
 * keeps it a standalone ARM function (else it inlines into THUMB mods_play). */
__attribute__((target("arm"), noinline)) static void frame_to_bgr555(const MoFrame *f, uint16_t *bgr555, int dw, int dh,
                                                                     int stride, int half, uint8_t *dirty, int mbw)
{
    const uint8_t *Y = f->data[0];
    const uint8_t *P1 = f->data[1]; /* YCgCo: Cg   | YCbCr: Cb */
    const uint8_t *P2 = f->data[2]; /* YCgCo: Co   | YCbCr: Cr */
    int ls0 = f->linesize[0], ls1 = f->linesize[1], ls2 = f->linesize[2];
    int is_ycgco = !f->moflex;
    int ystep = half ? 2 : 1; /* half: convert even rows, duplicate to y+1 */

    for (int by = 0; by * 16 < dh; by++) {
        const int ya = by * 16, yb = ya + 16 < dh ? ya + 16 : dh;
        for (int bx = 0; bx * 16 < dw;) {
            if (!dirty[by * mbw + bx]) {
                bx++;
                continue;
            }
            int bend = bx;
            while (bend * 16 < dw && dirty[by * mbw + bend])
                dirty[by * mbw + bend++] = 0;
            const int xs = bx * 16, xe = bend * 16 < dw ? bend * 16 : dw;
            bx = bend;

            for (int y = ya; y < yb; y += ystep) {
                const uint8_t *yr = Y + y * ls0;
                const uint8_t *c1_row = P1 + (y >> 1) * ls1;
                const uint8_t *c2_row = P2 + (y >> 1) * ls2;
                uint16_t *d = bgr555 + (size_t)y * stride + xs;
                int dup = (half && y + 1 < dh);
                int x = xs;
                if (!(((uintptr_t)d) & 2)) {
                    /* Common case, word aligned. The three table bases are set once per chroma
                     * pair so each channel is a single indexed load, and a pixel pair leaves in
                     * one 32-bit store. */
                    if (is_ycgco) {
                        for (; x + 1 < xe; x += 2, d += 2) {
                            const int c1 = c1_row[x >> 1] - 128;
                            const int c2 = c2_row[x >> 1] - 128;
                            const uint16_t *rt = g_r5 + 256 + (c2 - c1);
                            const uint16_t *gt = g_g5 + 256 + c1;
                            const uint16_t *bt = g_b5 + 256 - (c1 + c2);
                            const unsigned y0 = yr[x], y1 = yr[x + 1];
                            const uint32_t pp =
                                (0x8000u | bt[y0] | gt[y0] | rt[y0]) | (0x8000u | bt[y1] | gt[y1] | rt[y1]) << 16;
                            *(uint32_t *)d = pp;
                            if (dup) *(uint32_t *)(d + stride) = pp; /* line-double */
                        }
                    } else {
                        for (; x + 1 < xe; x += 2, d += 2) {
                            const int u = c1_row[x >> 1], v = c2_row[x >> 1];
                            const uint16_t *rt = g_r5 + 256 + bt601_r[v];
                            const uint16_t *gt = g_g5 + 256 + bt601_g1[u] + bt601_g2[v];
                            const uint16_t *bt = g_b5 + 256 + bt601_b[u];
                            const unsigned y0 = yr[x], y1 = yr[x + 1];
                            const uint32_t pp =
                                (0x8000u | bt[y0] | gt[y0] | rt[y0]) | (0x8000u | bt[y1] | gt[y1] | rt[y1]) << 16;
                            *(uint32_t *)d = pp;
                            if (dup) *(uint32_t *)(d + stride) = pp;
                        }
                    }
                }
                for (; x + 1 < xe; x += 2, d += 2) {
                    int c1 = c1_row[x >> 1] - 128;
                    int c2 = c2_row[x >> 1] - 128;
                    int rOff, gOff, bOff;
                    if (is_ycgco) { /* R=Y+(Co-Cg), G=Y+Cg, B=Y-(Cg+Co) */
                        rOff = c2 - c1;
                        gOff = c1;
                        bOff = -(c1 + c2);
                    } else { /* BT.601 */
                        rOff = (91881 * c2) >> 16;
                        gOff = -((22554 * c1) >> 16) - ((46802 * c2) >> 16);
                        bOff = (116130 * c1) >> 16;
                    }
                    int y0 = yr[x], y1 = yr[x + 1];
                    unsigned p0 = 0x8000 | g_b5[y0 + bOff + 256] | g_g5[y0 + gOff + 256] | g_r5[y0 + rOff + 256];
                    unsigned p1 = 0x8000 | g_b5[y1 + bOff + 256] | g_g5[y1 + gOff + 256] | g_r5[y1 + rOff + 256];
                    d[0] = p0;
                    d[1] = p1;
                    if (dup) {
                        d[stride] = p0;
                        d[stride + 1] = p1;
                    } /* line-double */
                }
                if (x < xe) {
                    int c1 = c1_row[x >> 1] - 128, c2 = c2_row[x >> 1] - 128, yy = yr[x];
                    int rOff, gOff, bOff;
                    if (is_ycgco) {
                        rOff = c2 - c1;
                        gOff = c1;
                        bOff = -(c1 + c2);
                    } else {
                        rOff = (91881 * c2) >> 16;
                        gOff = -((22554 * c1) >> 16) - ((46802 * c2) >> 16);
                        bOff = (116130 * c1) >> 16;
                    }
                    unsigned p = 0x8000 | g_b5[yy + bOff + 256] | g_g5[yy + gOff + 256] | g_r5[yy + rOff + 256];
                    d[0] = p;
                    if (dup) d[stride] = p;
                }
            }
        }
    }
}

/* ---- streaming SX audio (retail acodec==1): decode each frame's AFrames
 * inline during playback and push them to the sound stream. State (LPC/scale)
 * is carried across frames per channel; stereo is downmixed to mono. */
typedef struct {
    VxAudio *a[2];
    int nch;
    uint8_t *abuf;
    int acap;
} SxStream;

static int sx_open(SxStream *s, FILE *fp, unsigned aoff, int achan, int arate)
{
    memset(s, 0, sizeof(*s));
    if (achan < 1 || achan > 2) return -1;
    uint8_t *cbk = malloc(VXA_EXTRADATA_SIZE);
    if (!cbk) return -1;
    for (int c = 0; c < achan; c++) {
        fseek(fp, aoff + (long)c * VXA_EXTRADATA_SIZE, SEEK_SET);
        if (fread(cbk, 1, VXA_EXTRADATA_SIZE, fp) != VXA_EXTRADATA_SIZE) {
            free(cbk);
            goto fail;
        }
        s->a[c] = vxa_open(cbk);
        if (!s->a[c]) {
            free(cbk);
            goto fail;
        }
    }
    free(cbk);
    s->nch = achan;
    snd_stream_start(arate);
    return 0;
fail:
    for (int c = 0; c < 2; c++)
        if (s->a[c]) vxa_close(s->a[c]);
    memset(s, 0, sizeof(*s));
    return -1;
}

/* Decode the audio tail of one frame chunk (already read) and stream it. */
static void sx_frame(SxStream *s, const uint8_t *chunk, int size, int consumed, int key_frame, unsigned periods)
{
    if (!s->nch || periods == 0) return;
    int audio_start = consumed + (key_frame ? 4 : 0); /* skip keyframe reprime */
    int audio_size = size - audio_start;
    if (audio_start < 0 || audio_size <= 0) return;
    int pad = (audio_size + 1) & ~1;
    if (pad > s->acap) {
        uint8_t *nb = realloc(s->abuf, pad);
        if (!nb) return;
        s->abuf = nb;
        s->acap = pad;
    }
    for (int k = 0; k + 1 < audio_size; k += 2) {
        s->abuf[k] = chunk[audio_start + k + 1];
        s->abuf[k + 1] = chunk[audio_start + k];
    }
    if (audio_size & 1) s->abuf[audio_size - 1] = chunk[audio_start + audio_size - 1];

    BitReader gb;
    br_init(&gb, s->abuf, pad);
    for (unsigned p = 0; p < periods; p++) {
        int16_t chb[2][VXA_AFRAME_SAMPLES], mono[VXA_AFRAME_SAMPLES];
        int bad = 0;
        for (int c = 0; c < s->nch; c++)
            if (vxa_decode(s->a[c], &gb, 1, chb[c]) < 0) {
                bad = 1;
                break;
            }
        if (bad) break;
        if (s->nch == 2)
            for (int i = 0; i < VXA_AFRAME_SAMPLES; i++)
                mono[i] = (chb[0][i] + chb[1][i]) / 2;
        else
            memcpy(mono, chb[0], VXA_AFRAME_SAMPLES * 2);
        snd_stream_push(mono, VXA_AFRAME_SAMPLES);
    }
}

static void sx_close(SxStream *s)
{
    for (int c = 0; c < 2; c++)
        if (s->a[c]) vxa_close(s->a[c]);
    free(s->abuf);
    snd_stream_stop();
    memset(s, 0, sizeof(*s));
}

/* Exact audio-region start from modsenc's always-present 4-byte chunk suffix
 * [u8 pad][u8 0][u16le asize]: the audio (incl. any keyframe skip word) begins
 * at size-4-pad-asize -- i.e. the video decoder-stop offset (`vfield`). This is
 * exact regardless of any drift between our decoder's consumed-byte count and
 * the encoder's ceil(mb_bits/16)*2, which is what silences the strict FastAudio
 * path. Returns -1 if the suffix doesn't validate (older/loose files). */
static int chunk_audio_start(const uint8_t *chunk, int size)
{
    if (size < 4) return -1;
    int asize = chunk[size - 2] | (chunk[size - 1] << 8);
    int pad = chunk[size - 4];
    if (chunk[size - 3] != 0 || pad > 3 || asize <= 0 || asize + pad + 4 > size) return -1;
    return size - 4 - pad - asize;
}

int mods_play(const char *path)
{
    FILE *fp = fopen(path, "rb");
    if (!fp) return -1;

    uint8_t magic[8];
    if (fread(magic, 1, 8, fp) != 8 || memcmp(magic, "MODSN3\x0a\x00", 8) != 0) {
        fclose(fp);
        return -1;
    }

    unsigned nframes = rl32(fp); /* 0x08 */
    unsigned width = rl32(fp);   /* 0x0C */
    unsigned height = rl32(fp);  /* 0x10 */
    unsigned fps_num = rl32(fp); /* 0x14 */
    unsigned acodec = rl16(fp);  /* 0x18: 1=SX/codebook */
    unsigned achan = rl16(fp);   /* 0x1A */
    unsigned arate = rl32(fp);   /* 0x1C */
    fseek(fp, 0x24, SEEK_SET);
    unsigned acodec_info_off = rl32(fp); /* 0x24: SX codebooks; also end of frame data */
    unsigned kf_table_off = rl32(fp);    /* 0x28 */
    unsigned nkf = rl32(fp);             /* 0x2C: keyframe count */

    if (nframes == 0 || width == 0 || height == 0) {
        fclose(fp);
        return -1;
    }

    /* keyframe table [u32 frame_no][u32 data_offset], for LEFT/RIGHT seeking */
    if (nkf > 8192) nkf = 8192;
    uint32_t *kf_frame = NULL, *kf_off = NULL;
    if (nkf > 0) {
        kf_frame = malloc((size_t)nkf * 4);
        kf_off = malloc((size_t)nkf * 4);
        if (kf_frame && kf_off) {
            fseek(fp, kf_table_off, SEEK_SET);
            for (unsigned k = 0; k < nkf; k++) {
                kf_frame[k] = rl32(fp);
                kf_off[k] = rl32(fp);
            }
        } else {
            free(kf_frame);
            free(kf_off);
            kf_frame = kf_off = NULL;
            nkf = 0;
        }
    }

    long frame_data_end = (acodec_info_off > kf_table_off) ? (long)acodec_info_off : 0;

    /* Coded dimensions are macroblock (16px) aligned. */
    int cw = (width + 15) & ~15;
    int ch = (height + 15) & ~15;
    int dw = width < VID_DS_W ? width : VID_DS_W;
    int dh = height < VID_DS_H ? height : VID_DS_H;

    /* ---- retail SX audio (acodec==1): stream inline, no pre-decode pass ---- */
    SxStream sx;
    int sx_on = 0;
    if (acodec == 1 && achan >= 1 && achan <= 2 && arate > 0 && acodec_info_off > 0)
        sx_on = (sx_open(&sx, fp, acodec_info_off, (int)achan, (int)arate) == 0);

    /* ---- embedded FastAudio(2)/IMA-ADPCM(3)/PCM16(4): stream inline too ---- */
    MaStream ma;
    int ma_on = 0;
    if (!sx_on && (acodec == 2 || acodec == 3 || acodec == 4) && achan >= 1 && achan <= 2 && arate > 0)
        ma_on = (ma_open(&ma, (int)acodec, (int)achan, (int)arate) == 0);

    MobiDecoder *dec = mobi_open(cw, ch);
    if (!dec) {
        if (sx_on) sx_close(&sx);
        if (ma_on) ma_close(&ma);
        fclose(fp);
        return -1;
    }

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

    int last_half = 0;
    const int dec_h = ch;
    PbCtrl ctrl;
    if (sx_on || ma_on)
        pb_init_audio(&ctrl, nframes, (int)arate);
    else
        pb_init(&ctrl, nframes);
    int stop = 0, unsupported = 0;
#if MODS_PROFILE
    u32 pf_dec = 0, pf_cvt = 0, pf_aud = 0, pf_max = 0;
    int pf_n = 0;
    u32 pf_wall = cpuGetTiming();
#endif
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
        unsigned size = word >> 14; /* low 14 bits are chunk flags */
        if (size == 0 || size > (16u << 20)) break;

        if ((int)size > chunk_cap) {
            uint8_t *nb = realloc(chunk, size);
            if (!nb) break;
            chunk = nb;
            chunk_cap = size;
        }
        if (fread(chunk, 1, size, fp) != size) break;

        /* Advance the frame deadline; `skip` means we're out of slack. */
        int skip = pb_begin(&ctrl, (int)i, vpf);

        /* VIDEO: ALWAYS decode -- every MODS P-frame references the previous
         * frame, so skipping a decode breaks the chain until the next keyframe
         * and, on sparse-keyframe clips, the picture would freeze for good.
         * Only the (still costly) BGR555 convert + display is dropped when
         * we're behind, so the picture frame-drops instead of freezing. */
#if MODS_PROFILE
        u32 pt0 = cpuGetTiming();
#endif
        MoFrame *out = NULL;
        if (mobi_decode(dec, chunk, size, &out) < 0 || !out) {
            unsupported = 1;
            break;
        }
#if MODS_PROFILE
        u32 pt1 = cpuGetTiming();
#endif
        if (!skip) {
            int stride;
            uint16_t *fb = vid_ds_lock_top(dw, dh, &stride);
            if (fb) {
                int mbw;
                uint8_t *dirty = mobi_dirty(dec, &mbw);
                /* the line-doubled and the full picture differ below the first row of
                 * each pair: redraw everything when the mode flips */
                if (ctrl.half_res != last_half) memset(dirty, 1, (size_t)mbw * (dec_h / 16));
                last_half = ctrl.half_res;
                frame_to_bgr555(out, fb, dw, dh, stride, ctrl.half_res, dirty, mbw);
            }
        }
#if MODS_PROFILE
        u32 pt2 = cpuGetTiming();
#endif

        /* AUDIO: stream this frame's tail. Prefer the EXACT audio offset from
         * the chunk suffix (decode-independent, and precise enough for the
         * strict FastAudio path); fall back to the decoder's consumed-byte count
         * for older files that lack the suffix. word&0x3FFF is the per-frame
         * audio block/period count; out->key_frame is the reprime flag. */
        if (sx_on || ma_on) {
            int aoff = chunk_audio_start(chunk, (int)size);
            if (aoff < 0) aoff = mobi_consumed_bytes(dec);
            if (sx_on)
                sx_frame(&sx, chunk, (int)size, aoff, out->key_frame, word & 0x3FFF);
            else
                ma_frame(&ma, chunk, (int)size, aoff, out->key_frame, word & 0x3FFF);
        }

#if MODS_PROFILE
        u32 pt3 = cpuGetTiming();
        u32 pf_frame = pt3 - pt0;
        pf_dec += pt1 - pt0;
        pf_cvt += pt2 - pt1;
        pf_aud += pt3 - pt2;
        pf_n++;
        if (pf_frame > pf_max) pf_max = pf_frame;
        if (pf_n >= 30) {
            u32 wall = cpuGetTiming() - pf_wall;
            unsigned ud = (unsigned)((u64)pf_dec * 1000000 / BUS_CLOCK / pf_n);
            unsigned uc = (unsigned)((u64)pf_cvt * 1000000 / BUS_CLOCK / pf_n);
            unsigned ua = (unsigned)((u64)pf_aud * 1000000 / BUS_CLOCK / pf_n);
            unsigned umax = (unsigned)((u64)pf_max * 1000000 / BUS_CLOCK);
            unsigned fx10 = wall ? (unsigned)((u64)pf_n * 10 * BUS_CLOCK / wall) : 0;
            iprintf("\x1b[17;0H"
                    "dec %5u us  cvt %5u us \n"
                    "aud %5u us  fps %2u.%1u   \n"
                    "peakframe %6u us       \n"
                    "abuf %6ld /131072 samp  \n"
                    "budget/frame ~33333 us  ",
                    ud, uc, ua, fx10 / 10, fx10 % 10, umax, pb_buffered(&ctrl));
            pf_dec = pf_cvt = pf_aud = 0;
            pf_max = 0;
            pf_n = 0;
            pf_wall = cpuGetTiming();
        }
#endif

        pb_wait(&ctrl);
        if (ctrl.stop) stop = 1;

        /* LEFT/RIGHT: jump to the previous/next keyframe (intra, so no decoder
         * reset needed) and resync the SX audio to that position. */
        if (ctrl.seek_delta && nkf > 0 && !stop) {
            int ki = 0;
            for (unsigned j = 0; j < nkf; j++) {
                if ((int)kf_frame[j] <= (int)i)
                    ki = (int)j;
                else
                    break;
            }
            ki += ctrl.seek_delta;
            if (ki < 0) ki = 0;
            if (ki >= (int)nkf) ki = (int)nkf - 1;
            fseek(fp, kf_off[ki], SEEK_SET);
            i = kf_frame[ki] - 1; /* for-loop i++ lands on kf_frame[ki] */
            /* the keyframe's first AFrame is intra (self-resets the SX state),
             * so just drop the buffered audio and let it refill from here. */
            if (sx_on || ma_on) snd_stream_flush();
            if (ma_on) ma_reprime(&ma); /* ADPCM must re-apply its state primer */
        }
    }

    if (unsupported) {
        iprintf("\n  MODS: unsupported video\n  (retail H.264?)\n");
        for (int i = 0; i < 120; i++) {
            swiWaitForVBlank();
            scanKeys();
            if (keysDown() & (KEY_B | KEY_START)) break;
        }
    }

    if (sx_on) sx_close(&sx);
    if (ma_on) ma_close(&ma);
    free(kf_frame);
    free(kf_off);
    free(chunk);
    mobi_close(dec);
    fclose(fp);
    vid_ds_clear();
    return unsupported ? -1 : 0;
}
