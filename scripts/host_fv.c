/* Host-side check of source/fv.c: runs the real fv_play() with stubbed DS APIs and
 * dumps every displayed frame (RGB555 as raw u16) and all pushed audio (mono s16le).
 *   cc -O1 -Iscripts/hoststubs -Isource scripts/host_fv.c source/fv.c -o host_fv
 *   ./host_fv in.fv frames.raw audio.raw */
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include "video_ds.h"
#include "pbctrl.h"
#include "sndstream.h"

static FILE *g_fr, *g_au;
static uint16_t g_fb[256 * 192];
static int g_w, g_h;

void vid_ds_clear(void) {}
uint16_t *vid_ds_lock_top(int w, int h, int *stride)
{
    if (g_fr && g_w) fwrite(g_fb, 2, g_w * g_h, g_fr); /* previous frame is complete now */
    g_w = w;
    g_h = h;
    *stride = w;
    return g_fb;
}
void pb_init(PbCtrl *c, int n)
{
    c->total = n;
    c->stop = 0;
}
void pb_init_audio(PbCtrl *c, int n, int r)
{
    (void)r;
    pb_init(c, n);
}
int pb_begin(PbCtrl *c, int cur, int vpf)
{
    (void)c;
    (void)cur;
    (void)vpf;
    return 0;
}
void pb_wait(PbCtrl *c)
{
    (void)c;
}
void snd_stream_start(int rate)
{
    fprintf(stderr, "audio rate %d\n", rate);
}
void snd_stream_push(const int16_t *s, int n)
{
    fwrite(s, 2, n, g_au);
}
void snd_stream_stop(void) {}

int fv_play(const char *path);
int main(int argc, char **argv)
{
    if (argc < 4) return 2;
    g_fr = fopen(argv[2], "wb");
    g_au = fopen(argv[3], "wb");
    int r = fv_play(argv[1]);
    if (g_w) fwrite(g_fb, 2, g_w * g_h, g_fr);
    fclose(g_fr);
    fclose(g_au);
    return r;
}
