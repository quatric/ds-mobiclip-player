#include <nds.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "dpg.h"
#include "pl_mpeg.h"
#include "video_ds.h"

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
    fread(b, 1, 4, f);
    return b[0] | (b[1] << 8) | (b[2] << 16) | ((uint32_t)b[3] << 24);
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
    rd_le32(fp); /* frame count (unused; decoder ends naturally) */
    fseek(fp, 0x0C, SEEK_SET);
    rd_le32(fp); /* sample rate (unused for now) */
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
    uint8_t *rgb = malloc((size_t)w * h * 3);
    if (!rgb) {
        plm_video_destroy(vd);
        fclose(fp);
        return -1;
    }

    double fps = plm_video_get_framerate(vd);
    if (fps < 1.0) fps = 15.0;
    int vpf = (int)(60.0 / fps + 0.5);
    if (vpf < 1) vpf = 1;

    vid_ds_clear();
    int stop = 0;
    while (frame && !stop) {
        plm_frame_to_rgb(frame, rgb, w * 3);
        vid_ds_draw_rgb24(rgb, w, h);
        for (int v = 0; v < vpf && !stop; v++) {
            swiWaitForVBlank();
            scanKeys();
            if (keysDown() & (KEY_B | KEY_START)) stop = 1;
        }
        if (!stop) frame = plm_video_decode(vd);
    }

    free(rgb);
    plm_video_destroy(vd);
    fclose(fp);
    vid_ds_clear();
    return 0;
}
