#include <nds.h>
#include "pbctrl.h"

/* Deadline-based frame pacing.
 *
 * The old version waited a FIXED vpf vblanks *after* the (synchronous) decode
 * work, so each frame took T_work + vpf*16.7ms instead of max(T_work, target).
 * For cheap decoders (flipnote) T_work was ~0 so it looked right, but MODS/VX
 * do heavy per-frame work, so every frame overshot -> slow-motion video and a
 * starved audio ring (hardware drains it at the real sample rate). Now we hold
 * a running deadline in cpuGetTiming() ticks (BUS_CLOCK Hz) and only wait for
 * the time that actually remains; if decode can't keep up we run flat out. */

static u32 s_deadline;

void pb_init(PbCtrl *c, int total_frames)
{
    c->total = total_frames;
    c->cur = 0;
    c->stop = 0;
    c->paused = 0;
    c->seek_delta = 0;
    cpuStartTiming(0);
    s_deadline = cpuGetTiming();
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

    u32 period = (u32)(((u64)vpf * BUS_CLOCK) / 60);   /* frame period in ticks */
    s_deadline += period;
    /* If we've fallen more than a frame behind, drop the debt so we don't
     * fast-forward to "catch up" once decode speeds back up. */
    if ((s32)(cpuGetTiming() - s_deadline) > (s32)period)
        s_deadline = cpuGetTiming();

    for (;;) {
        scanKeys();
        handle(c, keysDown());
        if (c->paused) {
            while (c->paused && !c->stop) {
                swiWaitForVBlank();
                scanKeys();
                handle(c, keysDown());
            }
            s_deadline = cpuGetTiming();   /* resync clock after unpausing */
        }
        if (c->stop || c->seek_delta) return;
        if ((s32)(cpuGetTiming() - s_deadline) >= 0) return;   /* deadline met/passed */
        swiWaitForVBlank();
    }
}
