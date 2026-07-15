#include <nds.h>
#include <stdlib.h>
#include <string.h>
#include "sndstream.h"

#define RING 65536            /* samples (~1.36 s @48 kHz); 128 KB */
#define LEAD (RING / 4)       /* buffer this much before starting playback */

static int16_t *s_ring;
static int      s_wpos;       /* total samples written (mod RING = ring index) */
static int      s_started;
static int      s_handle = -1;
static int      s_rate;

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
    s_handle = soundPlaySample(s_ring, SoundFormat_16Bit, RING * 2,
                               s_rate, 100, 64, true, 0);   /* looping */
    s_started = 1;
}

void snd_stream_push(const int16_t *samples, int n)
{
    if (!s_ring || n <= 0) return;
    for (int i = 0; i < n; i++)
        s_ring[(s_wpos + i) % RING] = samples[i];
    s_wpos += n;
    DC_FlushRange(s_ring, RING * 2);   /* keep it simple: flush the whole ring */
    if (!s_started && s_wpos >= LEAD)
        begin_playback();
}

void snd_stream_flush(void)
{
    if (!s_ring) return;
    if (s_handle >= 0) { soundKill(s_handle); s_handle = -1; }
    memset(s_ring, 0, RING * 2);
    s_wpos = 0;
    s_started = 0;
}

void snd_stream_stop(void)
{
    if (s_handle >= 0) { soundKill(s_handle); s_handle = -1; }
    free(s_ring);
    s_ring = NULL;
    s_wpos = 0;
    s_started = 0;
}
