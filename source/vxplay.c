/* ActImagine / MobiClip DS (.vx) player for Mobiflip-DS: video + SX audio.
 *
 * Audio AFrames follow the video bits in the same byte-swapped bitstream, so
 * they can only be located by decoding the video. We therefore pre-decode the
 * whole audio track in a first pass (video decoded to a throwaway, audio
 * appended to a PCM buffer), then play the video in a second pass with the PCM
 * as one hardware sample synced to frame 0. */
#include <nds.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "vxplay.h"
#include "vx_dec.h"
#include "vx_audio.h"
#include "mobi_bits.h"
#include "video_ds.h"
#include "pbctrl.h"
#include "sndstream.h"

#ifdef ARM9
#define VX_ARM __attribute__((target("arm"), noinline))
#else
#define VX_ARM
#endif

/* VX's YCoCg-style YUV420P -> BGR555 straight into the framebuffer through the
 * shared clamp/pack tables (the same result as the RGB24 path, which clamped to
 * 8 bits and then dropped the low 3). Chroma is shared between 2x2 pixels. */
ITCM_CODE VX_ARM static void yuv_rect(const uint8_t *Y, const uint8_t *U, const uint8_t *V, int pw, int rw, int rh,
                                      uint16_t *dst, int stride)
{
    if (!(((uintptr_t)Y | (uintptr_t)dst | (unsigned)pw | (unsigned)rw | (unsigned)stride) & 3)) {
        /* word-aligned: four pixels (two chroma pairs) per step, Y read as words, pixels written in pairs */
        for (int y = 0; y < rh; y += 2) {
            const uint32_t *y0 = (const uint32_t *)(Y + y * pw), *y1 = (const uint32_t *)(Y + (y + 1) * pw);
            const uint8_t *u = U + (y >> 1) * (pw >> 1), *v = V + (y >> 1) * (pw >> 1);
            uint32_t *d0 = (uint32_t *)(dst + y * stride), *d1 = (uint32_t *)(dst + (y + 1) * stride);
            for (int x = 0; x < rw; x += 4) {
                const uint32_t ya = *y0++, yb = *y1++;
                for (int k = 0; k < 2; k++) {
                    const int cu = u[(x >> 1) + k] - 128, cv = v[(x >> 1) + k] - 128;
                    const uint16_t *rp = vid_r5 + (2 * cv + 256), *gp = vid_g5 + (-(cu >> 1) - cv + 256),
                                   *bp = vid_b5 + (2 * cu + 256);
                    const unsigned sh = 16 * k;
                    const unsigned a = (ya >> sh) & 0xFF, b = (ya >> (sh + 8)) & 0xFF;
                    const unsigned c = (yb >> sh) & 0xFF, e = (yb >> (sh + 8)) & 0xFF;
                    d0[k] = (0x8000 | rp[a] | gp[a] | bp[a]) | ((0x8000 | rp[b] | gp[b] | bp[b]) << 16);
                    d1[k] = (0x8000 | rp[c] | gp[c] | bp[c]) | ((0x8000 | rp[e] | gp[e] | bp[e]) << 16);
                }
                d0 += 2;
                d1 += 2;
            }
        }
        return;
    }
    for (int y = 0; y < rh; y += 2) {
        const uint8_t *y0 = Y + y * pw, *y1 = y0 + pw;
        const uint8_t *u = U + (y >> 1) * (pw >> 1), *v = V + (y >> 1) * (pw >> 1);
        uint16_t *d0 = dst + y * stride, *d1 = d0 + stride;
        for (int x = 0; x < rw; x += 2) {
            int cu = u[x >> 1] - 128, cv = v[x >> 1] - 128;
            int ro = 2 * cv + 256, go = -(cu >> 1) - cv + 256, bo = 2 * cu + 256;
            int a = y0[x], b = y0[x + 1], c = y1[x], e = y1[x + 1];
#define VXPIX(yy) (0x8000 | vid_r5[(yy) + ro] | vid_g5[(yy) + go] | vid_b5[(yy) + bo])
            d0[x] = VXPIX(a);
            d0[x + 1] = VXPIX(b);
            d1[x] = VXPIX(c);
            d1[x + 1] = VXPIX(e);
#undef VXPIX
        }
    }
}

/* Convert only the macroblocks marked in dirty[] (runs per macroblock row), clearing the marks. */
static void yuv_dirty_to_bgr555(const uint8_t *const pl[3], int w, int h, uint16_t *dst, int stride, uint8_t *dirty,
                                int mbw)
{
    for (int my = 0; my < h / 16; my++) {
        uint8_t *row = dirty + my * mbw;
        for (int mx = 0; mx < mbw;) {
            if (!row[mx]) {
                mx++;
                continue;
            }
            int e = mx;
            while (e < mbw && row[e])
                row[e++] = 0;
            const int x0 = mx * 16;
            yuv_rect(pl[0] + my * 16 * w + x0, pl[1] + my * 8 * (w >> 1) + (x0 >> 1),
                     pl[2] + my * 8 * (w >> 1) + (x0 >> 1), w, (e - mx) * 16, 16, dst + my * 16 * stride + x0, stride);
            mx = e;
        }
    }
}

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

int vx_play(const char *path)
{
    FILE *fp = fopen(path, "rb");
    if (!fp) return -1;

    char magic[4];
    if (fread(magic, 1, 4, fp) != 4 || memcmp(magic, "VXDS", 4) != 0) {
        fclose(fp);
        return -1;
    }

    unsigned nframes = rl32(fp);    /* 0x04 */
    unsigned width = rl32(fp);      /* 0x08 */
    unsigned height = rl32(fp);     /* 0x0C */
    unsigned fr_fixed = rl32(fp);   /* 0x10 (16.16) */
    unsigned quantizer = rl32(fp);  /* 0x14 */
    unsigned samplerate = rl32(fp); /* 0x18 */
    unsigned channels = rl32(fp);   /* 0x1C (>0 => mono) */
    rl32(fp);                       /* 0x20 frame_data_size_max */
    unsigned aextra_off = rl32(fp); /* 0x24 audio_extradata_offset */

    if (nframes == 0 || width == 0 || height == 0 || (width % 16) || (height % 16)) {
        fclose(fp);
        return -1;
    }

    /* The VX decoder keeps 4 full YUV420P reference frames + an RGB buffer
     * (~9 bytes/pixel). The 4 MB DS can't hold big videos (e.g. 720p ≈ 8 MB),
     * and attempting it corrupts the stack -> crash. Refuse with a message. */
    if ((long)width * height > 250000) {
        vid_ds_clear();
        iprintf("\n  VX video too large for DS\n  (%ux%u; needs a smaller\n  resolution)\n", width, height);
        for (int i = 0; i < 180; i++) {
            swiWaitForVBlank();
            scanKeys();
            if (keysDown() & (KEY_B | KEY_START)) break;
        }
        fclose(fp);
        return -1;
    }

    /* ---- VX audio (mono): stream inline, no pre-decode pass ---- */
    /* Each channel has its own 3124-byte codec-info block (one after another) and
     * its own AFrame in every 128-sample period (ch0, ch1, ...). Real VX files are
     * mono; a stereo one is mixed down to the mono sound ring. */
    VxAudio *va[2] = {NULL, NULL};
    int nach = 0;
    if (samplerate > 0 && channels > 0 && aextra_off > 0) {
        nach = channels > 2 ? 2 : (int)channels;
        uint8_t *extra = malloc(VXA_EXTRADATA_SIZE);
        if (extra) {
            for (int ch = 0; ch < nach; ch++) {
                fseek(fp, aextra_off + (long)ch * VXA_EXTRADATA_SIZE, SEEK_SET);
                if (fread(extra, 1, VXA_EXTRADATA_SIZE, fp) == VXA_EXTRADATA_SIZE) va[ch] = vxa_open(extra);
            }
            free(extra);
        }
        if (!va[0] || (nach == 2 && !va[1])) {
            for (int ch = 0; ch < 2; ch++) {
                if (va[ch]) vxa_close(va[ch]);
                va[ch] = NULL;
            }
            nach = 0;
        }
        if (nach) snd_stream_start(samplerate);
    }
    int have_audio = nach > 0;

    VXDecoder *dec = vx_open(width, height, quantizer);
    if (!dec) {
        for (int ch = 0; ch < 2; ch++)
            if (va[ch]) vxa_close(va[ch]);
        snd_stream_stop();
        fclose(fp);
        return -1;
    }

    double fps = fr_fixed ? (double)fr_fixed / 65536.0 : 30.0;
    if (fps < 1.0) fps = 30.0;
    int vpf = (int)(60.0 / fps + 0.5);
    if (vpf < 1) vpf = 1;

    fseek(fp, 0x30, SEEK_SET);

    uint8_t *chunk = NULL;
    int cap = 0;
    vid_ds_clear();

    /* Pictures that fit the screen skip the RGB24 buffer and are written as BGR555 directly. */
    int direct = width <= VID_DS_W && height <= VID_DS_H;
    if (direct) vid_ds_build_lut();

    PbCtrl ctrl;
    /* With audio, the sound is the clock (see pb_init_audio); deadline pacing would
     * leave it about a lead cushion behind the picture. */
    if (have_audio)
        pb_init_audio(&ctrl, (int)nframes, (int)samplerate);
    else
        pb_init(&ctrl, nframes);
    int16_t apend[2][128];
    int ach = 0; /* channel of the next AFrame (carried across video frames) */
    int stop = 0, bad = 0, shown_prev = 0;
    for (unsigned i = 0; i < nframes && !stop; i++) {
        int fsz = rl16(fp);     /* frame_data_size (incl. aframes u16) */
        int aframes = rl16(fp); /* aframes in this frame's payload */
        if (feof(fp)) break;
        int payload = fsz - 2;
        if (payload <= 0 || payload > (16 << 20)) break;
        if (payload > cap) {
            uint8_t *nb = realloc(chunk, payload);
            if (!nb) break;
            chunk = nb;
            cap = payload;
        }
        if ((int)fread(chunk, 1, payload, fp) != payload) break;

        /* Advance the deadline; drop the draw (not the decode/audio) if behind
         * so the streamed audio keeps real time. */
        int skip = pb_begin(&ctrl, (int)i, vpf);

        if (direct) {
            const uint8_t *pl[3];
            if (vx_decode_yuv(dec, chunk, payload, pl) < 0) {
                bad = 1;
                break;
            }
            if (!skip) {
                int stride;
                uint16_t *fb = vid_ds_lock_top((int)width, (int)height, &stride);
                if (fb) {
                    int mbw;
                    uint8_t *dirty = vx_dirty(dec, &mbw);
                    /* the marks compare with the previous decoded picture: valid only if that one is on screen */
                    if (!shown_prev) memset(dirty, 1, (size_t)mbw * (height / 16));
                    yuv_dirty_to_bgr555(pl, (int)width, (int)height, fb, stride, dirty, mbw);
                }
            }
            shown_prev = !skip;
        } else {
            const uint8_t *rgb = vx_decode(dec, chunk, payload);
            if (!rgb) {
                bad = 1;
                break;
            }
            if (!skip) vid_ds_draw_rgb24(rgb, width, height);
        }

        /* AFrames follow the video bits in the same bswapped stream, on the
         * next 16-bit word boundary. Decode + stream them (mono, 128/AFrame). */
        if (have_audio && aframes > 0) {
            const uint8_t *bb;
            int bpos, bbits;
            vx_get_bits(dec, &bb, &bpos, &bbits);
            BitReader gb;
            br_init(&gb, bb, bbits / 8);
            gb.size_bits = bbits;
            gb.pos = (bpos + 15) & ~15;
            for (int af = 0; af < aframes; af++) {
                if (vxa_decode(va[ach], &gb, 1, apend[ach]) < 0) break;
                if (++ach < nach) continue;
                ach = 0;
                if (nach == 2)
                    for (int k = 0; k < 128; k++)
                        apend[0][k] = (int16_t)(((int)apend[0][k] + apend[1][k]) >> 1);
                snd_stream_push(apend[0], 128);
            }
        }

        pb_wait(&ctrl);
        if (ctrl.stop) stop = 1;
    }

    for (int ch = 0; ch < 2; ch++)
        if (va[ch]) vxa_close(va[ch]);
    snd_stream_stop();
    if (bad) {
        iprintf("\n  VX: decode error\n");
        for (int i = 0; i < 120; i++) {
            swiWaitForVBlank();
            scanKeys();
            if (keysDown() & (KEY_B | KEY_START)) break;
        }
    }

    free(chunk);
    vx_close(dec);
    fclose(fp);
    vid_ds_clear();
    return bad ? -1 : 0;
}
