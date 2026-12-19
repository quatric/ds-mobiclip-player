#include <nds.h>
#include <stdio.h>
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
#ifdef SYNC_DEBUG
static u32 s_t_init;
static unsigned long long s_work; /* ticks spent between pb_begin and pb_wait */
#endif

void pb_init(PbCtrl *c, int total_frames)
{
    c->total = total_frames;
    c->cur = 0;
    c->stop = 0;
    c->paused = 0;
    c->seek_delta = 0;
    c->skipped = 0;
    c->half_res = 0;
    c->half_mode = 0;
    c->work_avg = 0;
    c->budget = 0;
    c->audio_mode = 0;
    c->arate = 0;
    c->started = 0;
    c->base = 0;
    c->t0 = 0;
    c->lead = 0;
    c->peak = 0;
    c->t_begin = 0;
    cpuStartTiming(0);
    s_deadline = cpuGetTiming();
#ifdef SYNC_DEBUG
    s_t_init = s_deadline;
    s_work = 0;
#endif
}

void pb_init_audio(PbCtrl *c, int total_frames, int arate)
{
    pb_init(c, total_frames);
    c->audio_mode = 1;
    c->arate = arate > 0 ? arate : 32000;
    /* Start with the full cushion and let it shrink to what the decoder needs. */
    c->lead = snd_stream_lead();
    c->peak = (u32)(((u64)c->lead * BUS_CLOCK) / (u32)c->arate);
}

/* The picture is drawn when its audio is pushed, and the speaker only reaches
 * that audio `lead` samples later, so the picture runs ahead of the sound by
 * about `lead`. The cushion only has to ride out the slowest frame (it must
 * not drain while that one decodes), so track the recent worst frame of work
 * and keep just that much plus a margin, instead of a fixed half second. The
 * peak decays slowly (a few seconds), so the cushion shrinks smoothly. */
static void pb_adapt_lead(PbCtrl *c)
{
    u32 w = cpuGetTiming() - c->t_begin;
    c->peak = w > c->peak ? w : c->peak - (c->peak >> 7);
    long l = (long)(((u64)c->peak * (u32)c->arate) / BUS_CLOCK) + c->arate / 25;
    long lo = c->arate / 16, hi = snd_stream_lead();
    c->lead = (int)(l < lo ? lo : l > hi ? hi : l);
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
    c->t_begin = cpuGetTiming();
    c->budget = (uint32_t)((uint64_t)vpf * BUS_CLOCK / 60);

    if (c->audio_mode) {
        /* A flush (seek) resets the ring to 0 -> re-enter the fill phase. */
        if (c->started && !snd_stream_playing()) c->started = 0;
        if (!c->started) {
            /* Still filling the lead cushion: never wait, never skip, and don't
             * let the picture stall — decode+draw every frame until audio kicks
             * in and we can latch the clock. */
            if (!snd_stream_playing()) return 0;
            c->started = 1;
            c->t0 = snd_stream_t0(); /* sample 0 of the ring was heard from this moment */
            c->base = 0;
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
        int lead = c->lead;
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

void pb_init_sync(PbCtrl *c, int total_frames, int arate)
{
    pb_init(c, total_frames);
    c->audio_mode = 2;
    c->arate = arate > 0 ? arate : 32000;
}

void pb_sync_start(PbCtrl *c)
{
    c->started = 1;
    c->base = 0;
    c->t0 = cpuGetTiming();
}

long pb_sync_played(PbCtrl *c)
{
    unsigned now = cpuGetTiming();
    /* cpuGetTiming() wraps at ~128 s: rebase the clock before it can. */
    if ((u32)(now - c->t0) > (u32)(BUS_CLOCK * 60u)) {
        c->base = pb_played(c);
        c->t0 = now;
    }
    return pb_played(c);
}

static void handle(PbCtrl *c, int k)
{
    if (k & KEY_A) c->paused = !c->paused;
    if (k & KEY_Y) {
        c->half_mode = (c->half_mode + 1) % 3; /* auto -> always half -> always full */
        if (c->half_mode) c->half_res = c->half_mode == 1;
    }
    if (k & KEY_X) lcdSwap();
    if (k & (KEY_B | KEY_START)) c->stop = 1;
    if (k & KEY_LEFT) c->seek_delta = -1;
    if (k & KEY_RIGHT) c->seek_delta = +1;
}

void pb_sync_wait(PbCtrl *c, long ts, void (*fill)(void *), void *user)
{
    for (;;) {
        scanKeys();
        handle(c, keysDown());
        if (c->paused) {
            long at = pb_sync_played(c);
            snd_stream_pause(1);
            while (c->paused && !c->stop) {
                swiWaitForVBlank();
                scanKeys();
                handle(c, keysDown());
            }
            snd_stream_pause(0);
            c->base = at; /* the clock stood still while paused */
            c->t0 = cpuGetTiming();
        }
        c->seek_delta = 0;
        if (c->stop) return;
        if (pb_sync_played(c) >= ts) return;
        if (fill) fill(user);
        swiWaitForVBlank();
    }
}

void pb_wait(PbCtrl *c)
{
#ifdef SYNC_DEBUG
    s_work += cpuGetTiming() - c->t_begin;
    /* Debug build: play SYNC_STOP frames, print one summary line, stop. Emulated
     * time (cpuGetTiming), so it does not depend on how fast the emulator runs.
     * a-v = what the speaker is playing minus what the screen shows (frame time at
     * SYNC_FPS): negative means the picture is ahead of the sound. ring = audio
     * buffered ahead of the speaker (negative: it ran dry). */
    if (c->cur == SYNC_STOP) {
        int ms = (int)(((unsigned long long)(cpuGetTiming() - s_t_init) * 1000) / BUS_CLOCK);
        iprintf("%d frames %dms = %dms/f, work %dms/f\n", c->cur, ms, ms / c->cur,
                (int)(s_work * 1000 / BUS_CLOCK / c->cur));
        if (c->audio_mode && c->started) {
            long heard = snd_stream_dbg_played();
            iprintf("a-v %+dms ring %dms lead %dms\n",
                    (int)(heard * 1000 / c->arate) - (int)((long)c->cur * 1000 / SYNC_FPS),
                    (int)((snd_stream_pos() - heard) * 1000 / c->arate), (int)((long)c->lead * 1000 / c->arate));
        }
        c->stop = 1;
    }
#endif
    if (c->audio_mode && c->started) pb_adapt_lead(c);
    {
        /* Auto half-resolution: when the frames of work average over the budget the line-doubled
         * convert (half the pixels) takes over, and it hands back once there is plenty of room. */
        const uint32_t w = cpuGetTiming() - c->t_begin;
        c->work_avg = c->work_avg - (c->work_avg >> 3) + (w >> 3);
        if (c->half_mode == 0 && c->budget) {
            if (!c->half_res && c->work_avg > c->budget)
                c->half_res = 1;
            else if (c->half_res && c->work_avg < c->budget - (c->budget >> 2))
                c->half_res = 0;
        }
    }
    for (;;) {
        scanKeys();
        handle(c, keysDown());
        if (c->paused) {
            long heard = c->audio_mode && c->started ? pb_played(c) : 0;
            if (c->audio_mode) snd_stream_pause(1);
            while (c->paused && !c->stop) {
                swiWaitForVBlank();
                scanKeys();
                handle(c, keysDown());
            }
            if (c->audio_mode) snd_stream_pause(0);
            s_deadline = cpuGetTiming(); /* resync clock after unpausing */
            if (c->audio_mode) {         /* the channel was frozen: carry on from where it stopped */
                c->t0 = cpuGetTiming();
                c->base = heard;
                c->skipped = 0;
            }
        }
        if (c->stop || c->seek_delta) return;
        if (c->audio_mode) {
            /* Proceed once the ring is no more than `lead` samples ahead of the
             * consumer; otherwise sleep so we don't overrun and lap it. While
             * still filling (pre-start) don't wait at all. */
            if (!c->started) return;
            if (pb_ahead(c) <= c->lead) return;
            swiWaitForVBlank();
            continue;
        }
        if ((s32)(cpuGetTiming() - s_deadline) >= 0) return; /* deadline met/passed */
        swiWaitForVBlank();
    }
}
