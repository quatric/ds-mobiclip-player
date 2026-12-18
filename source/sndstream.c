#include <nds.h>
#include <stdlib.h>
#include <string.h>
#include "sndstream.h"

#define RING                                                                                                           \
    131072 /* samples (~2.7 s @48 kHz); 256 KB. Large enough                                                           \
            * that clock drift can't lap it within a clip. */
#define LEAD                                                                                                           \
    24576 /* ~0.5 s cushion: absorbs heavy frames (e.g. a                                                              \
           * keyframe's full intra decode) without draining. */

static int16_t *s_ring;
static int s_wpos; /* total samples written (mod RING = ring index) */
static int s_started;
static int s_handle = -1;
static int s_rate;
static unsigned s_t_start; /* cpuGetTiming() when the hardware channel started */

void snd_stream_start(int rate)
{
    snd_stream_stop();
    s_rate = rate > 0 ? rate : 32000;
    s_ring = malloc(RING * 2);
    if (!s_ring) return;
    memset(s_ring, 0, RING * 2);
    s_wpos = 0;
    s_started = 0;
    s_handle = -1;
}

static void begin_playback(void)
{
    if (s_started || !s_ring) return;
    DC_FlushRange(s_ring, RING * 2);
    s_handle = soundPlaySample(s_ring, SoundFormat_16Bit, RING * 2, s_rate, 100, 64, true, 0); /* looping */
    s_started = 1;
    s_t_start = cpuGetTiming();
}

unsigned snd_stream_t0(void)
{
    return s_t_start;
}

#ifdef SYNC_DEBUG
/* Samples the hardware has really output since the channel started (debug). */
long snd_stream_dbg_played(void)
{
    if (!s_started) return 0;
    return (long)(((unsigned long long)(cpuGetTiming() - s_t_start) * (unsigned)s_rate) / BUS_CLOCK);
}
#endif

void snd_stream_push(const int16_t *samples, int n)
{
    if (!s_ring || n <= 0) return;
    int w = s_wpos % RING;
    for (int i = 0; i < n; i++)
        s_ring[(w + i) % RING] = samples[i];
    /* Flush ONLY the samples just written (handling ring wrap) instead of the
     * whole ring -- flushing all 256KB on every push starved the decode loop and
     * under-ran the ring. DC_FlushRange rounds to cache lines, which is fine. */
    if (w + n <= RING) {
        DC_FlushRange(&s_ring[w], n * 2);
    } else {
        DC_FlushRange(&s_ring[w], (RING - w) * 2);
        DC_FlushRange(&s_ring[0], (n - (RING - w)) * 2);
    }
    s_wpos += n;
    if (!s_started && s_wpos >= LEAD) begin_playback();
}

int snd_stream_pos(void)
{
    return s_wpos;
}
int snd_stream_lead(void)
{
    return LEAD;
}
int snd_stream_playing(void)
{
    return s_started;
}

void snd_stream_flush(void)
{
    if (!s_ring) return;
    if (s_handle >= 0) {
        soundKill(s_handle);
        s_handle = -1;
    }
    memset(s_ring, 0, RING * 2);
    s_wpos = 0;
    s_started = 0;
}

void snd_stream_pause(int paused)
{
    if (s_handle < 0) return;
    if (paused)
        soundPause(s_handle);
    else
        soundResume(s_handle);
}

void snd_stream_stop(void)
{
    if (s_handle >= 0) {
        soundKill(s_handle);
        s_handle = -1;
    }
    free(s_ring);
    s_ring = NULL;
    s_wpos = 0;
    s_started = 0;
}
