#include <nds.h>
#include <stdio.h>
#include "pbctrl.h"

static int s_dual_req = 0;
int pb_take_dual_request(void){ int r = s_dual_req; s_dual_req = 0; return r; }

void pb_init(PbCtrl *c, int total_frames)
{
    c->total = total_frames;
    c->cur = 0;
    c->stop = 0;
    c->paused = 0;
    c->want_dual = 0;
    c->seek_delta = 0;
}

/* Progress bar on the bottom text console (last row). */
static void draw_bar(PbCtrl *c)
{
    if (c->total <= 1) return;
    int pct = (c->cur * 100) / (c->total - 1);
    if (pct < 0) pct = 0;
    if (pct > 100) pct = 100;
    const int W = 24;
    int fill = pct * W / 100;
    char bar[64];
    int n = 0;
    bar[n++] = c->paused ? '=' : '>';
    bar[n++] = ' ';
    bar[n++] = '[';
    for (int i = 0; i < W; i++) bar[n++] = (i < fill) ? '#' : '-';
    bar[n++] = ']';
    n += sprintf(bar + n, " %3d%%", pct);
    bar[n] = 0;
    iprintf("\x1b[23;0H%s", bar);
}

static void handle(PbCtrl *c, int k)
{
    if (k & KEY_A) c->paused = !c->paused;
    if (k & KEY_X) lcdSwap();
    if (k & (KEY_B | KEY_START)) c->stop = 1;
    if (k & KEY_Y) { c->want_dual = 1; s_dual_req = 1; }
    if (k & KEY_LEFT)  c->seek_delta = -1;
    if (k & KEY_RIGHT) c->seek_delta = +1;
}

void pb_wait(PbCtrl *c, int cur, int vpf)
{
    c->cur = cur;
    c->seek_delta = 0;
    draw_bar(c);
    for (int v = 0; v < vpf; v++) {
        swiWaitForVBlank();
        scanKeys();
        handle(c, keysDown());
        /* hold on the current frame while paused */
        while (c->paused && !c->stop && !c->want_dual) {
            swiWaitForVBlank();
            scanKeys();
            handle(c, keysDown());
            draw_bar(c);
        }
        if (c->stop || c->want_dual || c->seek_delta) return;
    }
}
