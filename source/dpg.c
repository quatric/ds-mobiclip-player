#include <nds.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "dpg.h"
#include "pl_mpeg.h"
#include "video_ds.h"
#include "pbctrl.h"
#include "mp2.h"
#include "sndstream.h"

/* DPG player: MPEG-1 video through pl_mpeg, converted straight into the top-screen
 * BGR555 framebuffer, plus the MP2 audio track through the integer decoder in
 * mp2.c (pl_mpeg's own audio path is floating point and the ARM9 has no FPU).
 *
 * The audio is its own stream in the file, so it is decoded well ahead of the
 * picture and the picture is shown when the audio clock reaches each frame's
 * timestamp (pb_sync_*). */

/* A byte range of the DPG file fed to a pl_mpeg buffer on demand. */
typedef struct {
    FILE *fp;
    long pos;
    long end;
} Region;

static void region_load(plm_buffer_t *buf, void *user)
{
    Region *r = (Region *)user;
    if (r->pos >= r->end) {
        plm_buffer_signal_end(buf);
        return;
    }
    uint8_t tmp[4096];
    long want = r->end - r->pos;
    if (want > (long)sizeof(tmp)) want = sizeof(tmp);
    fseek(r->fp, r->pos, SEEK_SET);
    size_t got = fread(tmp, 1, want, r->fp);
    if (got == 0) {
        plm_buffer_signal_end(buf);
        return;
    }
    r->pos += got;
    plm_buffer_write(buf, tmp, got);
}

static uint32_t rd_le32(FILE *f)
{
    uint8_t b[4];
    if (fread(b, 1, 4, f) != 4) return 0;
    return b[0] | (b[1] << 8) | (b[2] << 16) | ((uint32_t)b[3] << 24);
}

/* BT.601 limited-range YCbCr -> BGR555 through the shared clamp+shift+pack LUTs
 * (index is value + 256, so out-of-range sums need no branch). */
#define g_r5 vid_r5
#define g_g5 vid_g5
#define g_b5 vid_b5
static int g_lut_ready;
static void build_lut(void)
{
    vid_ds_build_lut();
    g_lut_ready = 1;
}

#define LUMA(v)             ((((v) - 16) * 76284) >> 16)
#define PIX(yv, bo, go, ro) (0x8000 | g_b5[(yv) + (bo) + 256] | g_g5[(yv) + (go) + 256] | g_r5[(yv) + (ro) + 256])

/* Two rows per pass: the 4:2:0 chroma terms are computed once per 2x2 block. The rows are built
 * in a small cached buffer and then written to VRAM in bursts: a halfword store straight to VRAM
 * costs a bus access each (about 95 cycles per pixel for this convert before). */
static uint16_t g_rows[2][256] __attribute__((aligned(32)));

static inline void put_row(uint16_t *d, const uint16_t *s, int dw)
{
    int n = 0;
    if (!((uintptr_t)d & 3)) {
        n = dw & ~15;
        if (n) vid_ds_copy_words((uint32_t *)d, (const uint32_t *)s, n >> 1, 0);
    }
    for (; n < dw; n++)
        d[n] = s[n];
}

ITCM_CODE __attribute__((target("arm"), noinline)) static void frame_to_bgr555(const plm_frame_t *f, uint16_t *dst,
                                                                               int dw, int dh, int stride)
{
    if (dw > 256) dw = 256;
    for (int y = 0; y < dh; y += 2) {
        const uint8_t *yr0 = f->y.data + (size_t)y * f->y.width;
        const uint8_t *yr1 = yr0 + f->y.width;
        const uint8_t *cbr = f->cb.data + (size_t)(y >> 1) * f->cb.width;
        const uint8_t *crr = f->cr.data + (size_t)(y >> 1) * f->cr.width;
        uint16_t *r0 = g_rows[0], *r1 = g_rows[1];
        const int two = y + 1 < dh;
        for (int x = 0; x < dw; x += 2) {
            int cb = cbr[x >> 1] - 128, cr = crr[x >> 1] - 128;
            int rOff = (104597 * cr) >> 16;
            int gOff = -((25675 * cb) >> 16) - ((53279 * cr) >> 16);
            int bOff = (132201 * cb) >> 16;
            int a0 = LUMA(yr0[x]);
            int a1 = LUMA(yr0[x + 1]); /* the planes are padded to a multiple of 16, so x + 1 is readable */
            int b0 = LUMA(yr1[x]);
            int b1 = LUMA(yr1[x + 1]);
            *(uint32_t *)(r0 + x) = PIX(a0, bOff, gOff, rOff) | ((uint32_t)PIX(a1, bOff, gOff, rOff) << 16);
            *(uint32_t *)(r1 + x) = PIX(b0, bOff, gOff, rOff) | ((uint32_t)PIX(b1, bOff, gOff, rOff) << 16);
        }
        put_row(dst + (size_t)y * stride, r0, dw);
        if (two) put_row(dst + (size_t)(y + 1) * stride, r1, dw);
    }
}


/* Audio feed: MP2 frames decoded just ahead of the audio clock. */
typedef struct {
    Mp2 *mp2;
    PbCtrl *ctrl;
    long pushed; /* samples pushed so far */
    int started; /* the audio clock is running */
    int16_t pcm[MP2_SAMPLES_PER_FRAME];
} AudioFeed;

#ifdef SYNC_DEBUG
/* Debug build (-DSYNC_DEBUG): per-stage timing printed on the bottom screen. */
static unsigned dbg_mp2_ticks, dbg_mp2_n, dbg_mp2_max, dbg_vd_ticks, dbg_vd_n, dbg_cv_ticks, dbg_cv_n;
#define DBG_MS(t) ((int)(((unsigned long long)(t) * 1000) / BUS_CLOCK))
#endif

static void push_one(AudioFeed *a)
{
#ifdef SYNC_DEBUG
    unsigned t_dbg = cpuGetTiming();
#endif
    int n = a->mp2 ? mp2_decode(a->mp2, a->pcm) : 0;
#ifdef SYNC_DEBUG
    if (a->mp2) {
        unsigned d = cpuGetTiming() - t_dbg;
        dbg_mp2_ticks += d;
        dbg_mp2_n++;
        if (d > dbg_mp2_max) dbg_mp2_max = d;
    }
#endif
    if (!n) {
        /* End of the audio (or it ended before the video): keep the ring defined
         * with silence rather than letting the hardware loop stale samples. */
        a->mp2 = NULL;
        memset(a->pcm, 0, sizeof(a->pcm));
        n = MP2_SAMPLES_PER_FRAME;
    }
    snd_stream_push(a->pcm, n);
    a->pushed += n;
}

/* Keep the ring `lead` samples ahead of what has been played. At most two MP2
 * frames per call so a wake-up never holds the picture up for long. */
static void feed(void *user)
{
    AudioFeed *a = (AudioFeed *)user;
    long target = (a->started ? pb_sync_played(a->ctrl) : 0) + snd_stream_lead();
    for (int k = 0; k < 2 && a->pushed < target; k++)
        push_one(a);
}

/* GOP index: byte offsets (relative to the video stream) of every GOP header. */
typedef struct {
    uint32_t *off;
    int n;
} GopIndex;

static int dpg_play_video(FILE *fp, Mp2 *mp2, const GopIndex *gop, int version, uint32_t nframes, uint32_t fps_raw,
                          uint32_t vstart, uint32_t vsize);

int dpg_play(const char *path)
{
    FILE *fp = fopen(path, "rb");
    if (!fp) return -1;

    char magic[4];
    if (fread(magic, 1, 4, fp) != 4 || memcmp(magic, "DPG", 3) != 0 || magic[3] < '0' || magic[3] > '4') {
        fclose(fp);
        return -1;
    }
    int version = magic[3] - '0';

    /* frames, fps (whole frames/s up to DPG1, 8.8 fixed point from DPG2), audio
     * rate, audio channels, audio start, audio size, video start, video size
     * (all little-endian 32-bit). */
    uint32_t nframes = rd_le32(fp);
    uint32_t fps_raw = rd_le32(fp);
    rd_le32(fp); /* audio rate: read from the MP2 stream itself */
    rd_le32(fp); /* audio channels */
    uint32_t astart = rd_le32(fp);
    uint32_t asize = rd_le32(fp);
    uint32_t vstart = rd_le32(fp);
    uint32_t vsize = rd_le32(fp);
    if (vsize == 0) {
        fclose(fp);
        return -1;
    }

    /* DPG2 and later: GOP index (offset and size in bytes), then the pixel format. */
    GopIndex gop = {NULL, 0};
    if (version >= 2) {
        uint32_t goff = rd_le32(fp), gsize = rd_le32(fp);
        int n = (int)(gsize / 4);
        if (goff && n >= 2 && n <= 65536) {
            gop.off = malloc((size_t)n * 4);
            fseek(fp, (long)goff, SEEK_SET);
            if (gop.off && fread(gop.off, 4, (size_t)n, fp) == (size_t)n) {
                gop.n = n;
                for (int k = 0; k < n; k++) /* the file is little-endian; so is the ARM9 */
                    if (gop.off[k] >= vsize || (k && gop.off[k] <= gop.off[k - 1])) {
                        gop.n = 0; /* not a usable index */
                        break;
                    }
            }
        }
    }

    /* The audio stream gets its own handle so reading it never forces the video
     * reads to seek backwards. */
    FILE *afp = NULL;
    Mp2 *mp2 = NULL;
    if (asize > 0) {
        afp = fopen(path, "rb");
        if (afp) mp2 = mp2_open(afp, (long)astart, (long)astart + (long)asize);
    }

    int r = dpg_play_video(fp, mp2, &gop, version, nframes, fps_raw, vstart, vsize);

    free(gop.off);
    mp2_close(mp2);
    if (afp) fclose(afp);
    fclose(fp);
    return r;
}

static int dpg_play_video(FILE *fp, Mp2 *mp2, const GopIndex *gop, int version, uint32_t nframes, uint32_t fps_raw,
                          uint32_t vstart, uint32_t vsize)
{
    Region vreg = {fp, (long)vstart, (long)(vstart + vsize)};
    plm_buffer_t *vb = plm_buffer_create_with_capacity(PLM_BUFFER_DEFAULT_SIZE);
    plm_buffer_set_load_callback(vb, region_load, &vreg);
    plm_video_t *vd = plm_video_create_with_buffer(vb, TRUE);
    if (!vd) return -1;
    plm_video_set_no_delay(vd, TRUE); /* DPG has no B-frames */

    /* Wait for the sequence header so width/height/fps are known. */
    plm_frame_t *frame = plm_video_decode(vd);
    if (!frame) {
        plm_video_destroy(vd);
        return -1;
    }

    int w = frame->width, h = frame->height;
    int dw = w < VID_DS_W ? w : VID_DS_W;
    int dh = h < VID_DS_H ? h : VID_DS_H;

    /* Frame rate as a fraction; fall back to the MPEG sequence header. */
    uint32_t fps_num = fps_raw, fps_den = version >= 2 ? 256 : 1;
    if (fps_num == 0) {
        double f = plm_video_get_framerate(vd);
        fps_num = f >= 1.0 ? (uint32_t)(f * 1000.0 + 0.5) : 15000;
        fps_den = 1000;
    }
    int vpf = (int)((60u * fps_den + fps_num / 2) / fps_num);
    if (vpf < 1) vpf = 1;

    if (!g_lut_ready) build_lut();
    vid_ds_clear();

    PbCtrl ctrl;
    if (mp2) {
        int arate = mp2_samplerate(mp2);
        AudioFeed af = {mp2, &ctrl, 0, 0, {0}};
        snd_stream_start(arate);
        pb_init_sync(&ctrl, (int)nframes, arate);
        /* Pre-roll: fill the ring so playback starts, then start the audio clock
         * and show the first frame at time zero. */
        while (!snd_stream_playing())
            push_one(&af);
        pb_sync_start(&ctrl);
        af.started = 1;

        long period = ((long)arate * (long)fps_den) / (long)fps_num; /* samples per frame */
        int skipped = 0;

        /* Catch-up by GOP: when decoding can't keep up, jump to a later GOP so the
         * picture stays with the audio instead of drifting into slow motion. The
         * index gives byte offsets but not frame numbers, so the GOP length is
         * learned from the spacing of GOP boundaries during normal playback, and
         * skipping is only allowed while that spacing has been constant. */
        int G = 0, uniform = gop->n >= 2, k_next = 0, have_last = 0, d_last = 0;

        for (int i = 0; frame;) {
            long ts = (long)(((uint64_t)i * (uint64_t)arate * fps_den) / fps_num);

            if (G > 0 && uniform) {
                long late_by = pb_sync_played(&ctrl) - ts;
                if (late_by > arate / 4) {
                    /* frame due now, plus a few for the I-frame's own decode+draw */
                    long due = (long)(((uint64_t)pb_sync_played(&ctrl) * fps_num) / ((uint64_t)arate * fps_den));
                    int j = (int)((due + 4 + G - 1) / G);
                    if (j < gop->n && j * G > i + 1) {
                        vreg.pos = (long)vstart + (long)gop->off[j];
                        plm_video_rewind(vd);
                        frame = plm_video_decode(vd);
                        if (!frame) break;
                        i = j * G;
#ifdef SYNC_DEBUG
                        iprintf("skip to f%d (G%d late%dms)\n", i, G, (int)(late_by * 1000 / arate));
#endif
                        k_next = j + 1; /* boundaries up to j are behind us */
                        have_last = 0;
                        skipped = 0;
                        ts = (long)(((uint64_t)i * (uint64_t)arate * fps_den) / fps_num);
                    }
                }
            }

            pb_sync_wait(&ctrl, ts, feed, &af);
            if (ctrl.stop) break;
#ifdef SYNC_DEBUG
            if (i % 30 == 0 && i) {
                long pl = pb_sync_played(&ctrl);
                iprintf("f%d off%+d ahead%d mp2 %d/%d vd %d cv %d\n", i, (int)((pl - ts) * 1000 / arate),
                        (int)((af.pushed - pl) * 1000 / arate), dbg_mp2_n ? DBG_MS(dbg_mp2_ticks / dbg_mp2_n) : 0,
                        DBG_MS(dbg_mp2_max), dbg_vd_n ? DBG_MS(dbg_vd_ticks / dbg_vd_n) : 0,
                        dbg_cv_n ? DBG_MS(dbg_cv_ticks / dbg_cv_n) : 0);
                dbg_mp2_ticks = dbg_mp2_n = dbg_mp2_max = dbg_vd_ticks = dbg_vd_n = dbg_cv_ticks = dbg_cv_n = 0;
            }
#endif
            int late = pb_sync_played(&ctrl) - ts > period;
            if (late && skipped < 3) {
                skipped++;
            } else {
                skipped = 0;
                int stride;
                uint16_t *dst = vid_ds_lock_top(dw, dh, &stride);
#ifdef SYNC_DEBUG
                unsigned t_cv = cpuGetTiming();
#endif
                if (dst) frame_to_bgr555(frame, dst, dw, dh, stride);
#ifdef SYNC_DEBUG
                dbg_cv_ticks += cpuGetTiming() - t_cv;
                dbg_cv_n++;
#endif
            }
            feed(&af);
#ifdef SYNC_DEBUG
            unsigned t_vd = cpuGetTiming();
#endif
            frame = plm_video_decode(vd);
#ifdef SYNC_DEBUG
            dbg_vd_ticks += cpuGetTiming() - t_vd;
            dbg_vd_n++;
#endif
            i++;

            /* Learn/verify the GOP length from where the decoder is in the stream. */
            long used = vreg.pos - (long)plm_buffer_get_remaining(vb) - (long)vstart;
            while (k_next < gop->n && used > (long)gop->off[k_next]) {
                if (k_next >= 1) {
                    if (have_last) {
                        int gap = i - d_last;
                        if (G == 0)
                            G = gap;
                        else if (gap != G)
                            uniform = 0;
                    }
                    have_last = 1;
                    d_last = i;
                }
                k_next++;
            }
        }
        snd_stream_stop();
    } else {
        pb_init(&ctrl, (int)nframes);
        for (int i = 0; frame; i++) {
            int skip = pb_begin(&ctrl, i, vpf);
            if (!skip) {
                int stride;
                uint16_t *dst = vid_ds_lock_top(dw, dh, &stride);
                if (dst) frame_to_bgr555(frame, dst, dw, dh, stride);
            }
            pb_wait(&ctrl);
            if (ctrl.stop) break;
            frame = plm_video_decode(vd); /* P-frames chain: always decode */
        }
    }

    plm_video_destroy(vd);
    vid_ds_clear();
    return 0;
}
