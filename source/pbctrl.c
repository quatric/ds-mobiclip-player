#include <nds.h>
#include <stdio.h>
#include "pbctrl.h"

void pb_init(PbCtrl *c, int total_frames)
{
    c->total = total_frames;
    c->cur = 0;
    c->stop = 0;
    c->paused = 0;
    c->seek_delta = 0;
}

static void handle(PbCtrl *c, int k)
{
    if (k & KEY_A) c->paused = !c->paused;
    if (k & KEY_X) lcdSwap();
    if (k & (KEY_B | KEY_START)) c->stop = 1;
    if (k & KEY_LEFT)  c->seek_delta = -1;
    if (k & KEY_RIGHT) c->seek_delta = +1;
}

void pb_wait(PbCtrl *c, int cur, int vpf)
{
    c->cur = cur;
    c->seek_delta = 0;
    for (int v = 0; v < vpf; v++) {
        swiWaitForVBlank();
        scanKeys();
        handle(c, keysDown());
        /* hold on the current frame while paused */
        while (c->paused && !c->stop) {
            swiWaitForVBlank();
            scanKeys();
            handle(c, keysDown());
        }
        if (c->stop || c->seek_delta) return;
    }
}
