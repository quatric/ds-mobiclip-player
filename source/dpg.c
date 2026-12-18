#include <nds.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "dpg.h"
#include "pl_mpeg.h"
#include "video_ds.h"
#include "pbctrl.h"

/* DPG video player: MPEG-1 video through pl_mpeg, converted straight into the
 * top-screen BGR555 framebuffer. The MP2 audio track is not decoded: pl_mpeg's
 * audio path is floating point, and the ARM9 has no FPU. */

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

/* BT.601 limited-range YCbCr -> BGR555 through clamp+shift+pack LUTs (index is
 * value + 256, so out-of-range sums need no branch). */
static uint16_t g_r5[1024], g_g5[1024], g_b5[1024];
static int g_lut_ready;
static void build_lut(void)
{
    for (int i = 0; i < 1024; i++) {
        int v = i - 256;
        if (v < 0)
            v = 0;
        else if (v > 255)
            v = 255;
        int c = v >> 3;
        g_r5[i] = c;
        g_g5[i] = c << 5;
        g_b5[i] = c << 10;
    }
    g_lut_ready = 1;
}

__attribute__((target("arm"), noinline)) static void frame_to_bgr555(const plm_frame_t *f, uint16_t *dst, int dw,
                                                                     int dh, int stride)
{
    for (int y = 0; y < dh; y++) {
        const uint8_t *yr = f->y.data + (size_t)y * f->y.width;
        const uint8_t *cbr = f->cb.data + (size_t)(y >> 1) * f->cb.width;
        const uint8_t *crr = f->cr.data + (size_t)(y >> 1) * f->cr.width;
        uint16_t *d = dst + (size_t)y * stride;
        for (int x = 0; x < dw; x += 2) {
            int cb = cbr[x >> 1] - 128, cr = crr[x >> 1] - 128;
            int rOff = (104597 * cr) >> 16;
            int gOff = -((25675 * cb) >> 16) - ((53279 * cr) >> 16);
            int bOff = (132201 * cb) >> 16;
            int y0 = ((yr[x] - 16) * 76284) >> 16;
            d[x] = 0x8000 | g_b5[y0 + bOff + 256] | g_g5[y0 + gOff + 256] | g_r5[y0 + rOff + 256];
            if (x + 1 < dw) {
                int y1 = ((yr[x + 1] - 16) * 76284) >> 16;
                d[x + 1] = 0x8000 | g_b5[y1 + bOff + 256] | g_g5[y1 + gOff + 256] | g_r5[y1 + rOff + 256];
            }
        }
    }
}

int dpg_play(const char *path)
{
    FILE *fp = fopen(path, "rb");
    if (!fp) return -1;

    char magic[4];
    if (fread(magic, 1, 4, fp) != 4 || memcmp(magic, "DPG", 3) != 0) {
        fclose(fp);
        return -1;
    }

    /* frames(LE) fps(BE16) res(BE16) samplerate(LE) afmt(LE)
       astart asize vstart vsize (all LE) */
    uint32_t nframes = rd_le32(fp);
    uint8_t fb[2];
    if (fread(fb, 1, 2, fp) != 2) fb[0] = fb[1] = 0;
    int hdr_fps = (fb[0] << 8) | fb[1];
    fseek(fp, 0x0C, SEEK_SET);
    rd_le32(fp); /* sample rate */
    rd_le32(fp); /* audio format */
    rd_le32(fp); /* audio start */
    rd_le32(fp); /* audio size */
    uint32_t vstart = rd_le32(fp);
    uint32_t vsize = rd_le32(fp);
    if (vsize == 0) {
        fclose(fp);
        return -1;
    }

    Region vreg = {fp, (long)vstart, (long)(vstart + vsize)};
    plm_buffer_t *vb = plm_buffer_create_with_capacity(PLM_BUFFER_DEFAULT_SIZE);
    plm_buffer_set_load_callback(vb, region_load, &vreg);
    plm_video_t *vd = plm_video_create_with_buffer(vb, TRUE);
    if (!vd) {
        fclose(fp);
        return -1;
    }
    plm_video_set_no_delay(vd, TRUE); /* DPG has no B-frames */

    /* Wait for the sequence header so width/height/fps are known. */
    plm_frame_t *frame = plm_video_decode(vd);
    if (!frame) {
        plm_video_destroy(vd);
        fclose(fp);
        return -1;
    }

    int w = frame->width, h = frame->height;
    int dw = w < VID_DS_W ? w : VID_DS_W;
    int dh = h < VID_DS_H ? h : VID_DS_H;
    double fps = hdr_fps > 0 ? (double)hdr_fps : plm_video_get_framerate(vd);
    if (fps < 1.0) fps = 15.0;
    int vpf = (int)(60.0 / fps + 0.5);
    if (vpf < 1) vpf = 1;

    if (!g_lut_ready) build_lut();
    vid_ds_clear();

    PbCtrl ctrl;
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

    plm_video_destroy(vd);
    fclose(fp);
    vid_ds_clear();
    return 0;
}
