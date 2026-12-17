#include <nds.h>
#include "dualplay.h"
#include "clip.h"
#include "video_ds.h"

static int vpf_of(Clip *c)
{
    int num = clip_fps_num(c), den = clip_fps_den(c);
    if (num <= 0 || den <= 0) return 4;
    int vpf = (60 * den + num / 2) / num;
    return vpf < 1 ? 1 : vpf;
}

/* Advance one clip, looping or freezing at EOF. Returns 0 once a non-looping
 * clip has ended. */
static int step(Clip *c, const uint8_t **fr, int *w, int *h)
{
    const uint8_t *nf;
    int nw, nh;
    int r = clip_next(c, &nf, &nw, &nh);
    if (r == 1) {
        *fr = nf;
        *w = nw;
        *h = nh;
        return 1;
    }
    if (r == 0 && clip_loops(c)) {
        clip_reset(c);
        if (clip_next(c, &nf, &nw, &nh) == 1) {
            *fr = nf;
            *w = nw;
            *h = nh;
            return 1;
        }
    }
    return 0;
}

int dual_play(const char *path_top, const char *path_bottom)
{
    Clip *A = clip_open(path_top);
    Clip *B = clip_open(path_bottom);
    if (!A || !B) {
        if (A) clip_close(A);
        if (B) clip_close(B);
        return -1;
    }

    vid_ds_init_bottom(); /* bottom screen -> bitmap BG (destroys the console) */

    int vpfA = vpf_of(A), vpfB = vpf_of(B);
    const uint8_t *fa = NULL, *fb = NULL;
    int wa = 0, ha = 0, wb = 0, hb = 0;
    int liveA = step(A, &fa, &wa, &ha);
    int liveB = step(B, &fb, &wb, &hb);

    vid_ds_clear();
    if (fa) vid_ds_draw_rgb24(fa, wa, ha);
    if (fb) vid_ds_draw_rgb24_bottom(fb, wb, hb);

    int cntA = vpfA, cntB = vpfB, stop = 0;
    while (!stop && (liveA || liveB)) {
        swiWaitForVBlank();
        scanKeys();
        if (keysDown() & (KEY_B | KEY_START)) break;

        if (--cntA <= 0) {
            if (liveA) {
                liveA = step(A, &fa, &wa, &ha);
                if (fa) vid_ds_draw_rgb24(fa, wa, ha);
            }
            cntA = vpfA;
        }
        if (--cntB <= 0) {
            if (liveB) {
                liveB = step(B, &fb, &wb, &hb);
                if (fb) vid_ds_draw_rgb24_bottom(fb, wb, hb);
            }
            cntB = vpfB;
        }
        if (!liveA && !liveB) break;
    }

    clip_close(A);
    clip_close(B);
    vid_ds_clear();
    return 0;
}
