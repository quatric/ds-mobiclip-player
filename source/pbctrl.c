#include <nds.h>
#include "pbctrl.h"
#include "sndstream.h"

/* Audio-master, deadline-based frame pacing.
 *
 * We hold a running deadline in cpuGetTiming() ticks (BUS_CLOCK Hz; timers 0+1).
 * pb_begin advances the deadline by one frame period and reports whether we're
 * already out of slack; if so the caller drops the expensive video convert for
 * this frame so the per-frame audio push keeps pace with real time. pb_wait
 * then sleeps out whatever time is left before the deadline.
 *
 * The old version waited a FIXED vpf vblanks *after* the synchronous decode
 * work, so a frame took T_work + vpf*16.7ms -> slow-motion video and a starved
 * audio ring (the hardware drains it at the real sample rate). Even after that
 * was made deadline-based, running the full decode+convert flat-out when behind
 * still couldn't keep up on MODS/VX, so the ring got lapped (audio looped ~3x).
 * Dropping the convert on catch-up frames is what actually keeps audio real. */

#define MAX_SKIP 3 /* force a render after this many dropped frames */

static u32 s_deadline;

void pb_init(PbCtrl *c, int total_frames)
{
    c->total = total_frames;
    c->cur = 0;
    c->stop = 0;
    c->paused = 0;
    c->seek_delta = 0;
    c->skipped = 0;
    c->half_res = 0;
    c->audio_mode = 0;
    c->arate = 0;
    c->started = 0;
    c->base = 0;
    c->t0 = 0;
    cpuStartTiming(0);
    s_deadline = cpuGetTiming();
}

void pb_init_audio(PbCtrl *c, int total_frames, int arate)
{
    pb_init(c, total_frames);
    c->audio_mode = 1;
    c->arate = arate > 0 ? arate : 32000;
}

/* Samples the audio hardware has consumed since playback started. The DS plays
 * the ring at a fixed rate, so wall-clock time IS the audio clock. */
static long pb_played(PbCtrl *c)
{
    unsigned now = cpuGetTiming();
    return c->base + (long)(((u64)(now - c->t0) * (u32)c->arate) / BUS_CLOCK);
}

/* How many pushed samples are still buffered ahead of the play cursor. */
static long pb_ahead(PbCtrl *c)
{
    return (long)snd_stream_pos() - pb_played(c);
}

/* Estimated samples buffered ahead of the consumer (for on-screen debug). If
 * this climbs toward the ring size, the producer is overrunning (clock drift);
 * if it sits near `lead`, pacing is stable. */
long pb_buffered(PbCtrl *c)
{
    if (!c->audio_mode || !c->started) return 0;
    return pb_ahead(c);
}

int pb_begin(PbCtrl *c, int cur, int vpf)
{
    c->cur = cur;
    c->seek_delta = 0;

    if (c->audio_mode) {
        int pushed = snd_stream_pos();
        /* A flush (seek) resets the ring to 0 -> re-enter the fill phase. */
        if (pushed < c->base) c->started = 0;
        if (!c->started) {
            /* Still filling the lead cushion: never wait, never skip, and don't
             * let the picture stall — decode+draw every frame until audio kicks
             * in and we can latch the clock. */
            if (!snd_stream_playing()) return 0;
            c->started = 1;
            c->t0 = cpuGetTiming();
            c->base = pushed;
            c->skipped = 0;
            return 0;
        }
        /* cpuGetTiming() is a 32-bit tick counter that wraps at ~128 s; rebase
         * the clock well before then so (now - t0) never overflows. Rebasing to
         * the current played position keeps the timeline continuous. */
        u32 now = cpuGetTiming();
        if ((u32)(now - c->t0) > (u32)(BUS_CLOCK * 60u)) {
            c->base = pb_played(c);
            c->t0 = now;
        }
        int lead = snd_stream_lead();
        long ahead = pb_ahead(c);
        /* Ring is close to draining -> skip the costly video convert so the
         * per-frame audio push catches up (audio-master). When the ring has
         * actually run dry (ahead <= 0) skip UNCONDITIONALLY until it refills --
         * forcing a render there (the old MAX_SKIP behaviour) just keeps
         * draining it and prolongs the audible under-run/garble. Only honour
         * MAX_SKIP while there's still a cushion, so the picture keeps updating
         * on a merely-tight (not starving) decode. */
        if (ahead <= 0) {
            /* Even when starving, show a frame every MAX_SKIP+1: a decode that is
             * chronically slower than real time must still update the picture. */
            if (c->skipped < MAX_SKIP) {
                c->skipped++;
                return 1;
            }
            c->skipped = 0;
            return 0;
        }
        if (ahead < lead / 2 && c->skipped < MAX_SKIP) {
            c->skipped++;
            return 1;
        }
        c->skipped = 0;
        return 0;
    }

    u32 now = cpuGetTiming();
    u32 period = (u32)(((u64)vpf * BUS_CLOCK) / 60); /* frame period in ticks */
    s_deadline += period;
    /* Fell more than a frame behind: drop the debt so we don't fast-forward to
     * "catch up" once decode speeds back up. */
    if ((s32)(now - s_deadline) > (s32)period) s_deadline = now;

    /* Behind the deadline with no slack -> tell the caller to skip the costly
     * video convert this frame. Force a render every MAX_SKIP frames so the
     * picture still updates on a chronically sub-realtime decode. */
    int behind = (s32)(now - s_deadline) >= 0;
    if (behind && c->skipped < MAX_SKIP) {
        c->skipped++;
        return 1;
    }
    c->skipped = 0;
    return 0;
}

static void handle(PbCtrl *c, int k)
{
    if (k & KEY_A) c->paused = !c->paused;
    if (k & KEY_Y) c->half_res = !c->half_res;
    if (k & KEY_X) lcdSwap();
    if (k & (KEY_B | KEY_START)) c->stop = 1;
    if (k & KEY_LEFT) c->seek_delta = -1;
    if (k & KEY_RIGHT) c->seek_delta = +1;
}

void pb_wait(PbCtrl *c)
{
    for (;;) {
        scanKeys();
        handle(c, keysDown());
        if (c->paused) {
            while (c->paused && !c->stop) {
                swiWaitForVBlank();
                scanKeys();
                handle(c, keysDown());
            }
            s_deadline = cpuGetTiming(); /* resync clock after unpausing */
            if (c->audio_mode) {         /* re-latch the audio clock too */
                c->t0 = cpuGetTiming();
                c->base = snd_stream_pos();
                c->skipped = 0;
            }
        }
        if (c->stop || c->seek_delta) return;
        if (c->audio_mode) {
            /* Proceed once the ring is no more than `lead` samples ahead of the
             * consumer; otherwise sleep so we don't overrun and lap it. While
             * still filling (pre-start) don't wait at all. */
            if (!c->started) return;
            if (pb_ahead(c) <= snd_stream_lead()) return;
            swiWaitForVBlank();
            continue;
        }
        if ((s32)(cpuGetTiming() - s_deadline) >= 0) return; /* deadline met/passed */
        swiWaitForVBlank();
    }
}
