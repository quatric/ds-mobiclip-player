/* Simple mono streaming sound for the DS players.
 *
 * A fixed looping ring buffer is played on one hardware channel; the player
 * pushes each video frame's freshly-decoded audio just ahead of the play
 * cursor. This replaces the "pre-decode the whole track" approach — no giant
 * buffer, no extra decode pass — so full-length clips play and the video is
 * only decoded once. (If video decode falls below real time the audio can
 * under-run; that's inherent to streaming on a slow CPU.) */
#ifndef SNDSTREAM_H
#define SNDSTREAM_H

#include <stdint.h>

/* Begin a mono stream at `rate` Hz. Playback auto-starts once enough lead has
 * been pushed. */
void snd_stream_start(int rate);

/* Append `n` mono int16 samples to the ring. */
void snd_stream_push(const int16_t *samples, int n);

/* Total mono samples pushed so far (monotonic; resets to 0 on flush/start). */
int snd_stream_pos(void);
/* The lead cushion (samples) buffered before playback auto-starts. */
int snd_stream_lead(void);
/* cpuGetTiming() at the moment the hardware channel started: sample 0 of the
 * ring plays then, so (now - t0) * rate / BUS_CLOCK is the sample being heard. */
unsigned snd_stream_t0(void);
/* Nonzero once playback has actually started (lead reached). */
int snd_stream_playing(void);

/* Drop everything buffered and restart the lead (used on seek). */
void snd_stream_flush(void);

/* Pause or resume the hardware channel (the ring keeps its contents). */
void snd_stream_pause(int paused);

#ifdef SYNC_DEBUG
long snd_stream_dbg_played(void);
#endif

/* Stop and free. */
void snd_stream_stop(void);

#endif
