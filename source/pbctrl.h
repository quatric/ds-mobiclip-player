/* Shared playback controls for the Mobiflip-DS players.
 *
 * Centralises per-frame housekeeping: real-time pacing and the shortcuts:
 *   A         pause / resume
 *   B / START stop
 *   X         swap the video to the other screen
 *   LEFT/RIGHT skip to the previous/next keyframe (players that support seeking
 *             read seek_delta and clear it)
 *
 * Pacing is AUDIO-MASTER frame-dropping. Each frame the player calls:
 *   int skip = pb_begin(&c, i, vpf);   // advance deadline; are we behind?
 *   ... decode (always) ...
 *   if (!skip) ... convert + draw ...  // drop the costly video work if behind
 *   ... push this frame's audio (always) ...
 *   pb_wait(&c);                       // sleep out any remaining slack + input
 *
 * The streaming audio ring is filled from the same per-frame loop, so if the
 * video work (decode + YUV->RGB convert) overruns the frame period the ring
 * starves and the hardware laps it (audio loops/stutters) while the video
 * plays in slow motion. Skipping the convert on catch-up frames keeps the
 * loop — and thus the audio push — at real time; video just drops frames. */
#ifndef PBCTRL_H
#define PBCTRL_H

typedef struct {
    int total;                 /* total frames (0 if unknown) */
    int cur;                   /* current frame index */
    int stop;                  /* B/START pressed */
    int paused;                /* A toggles; pb_wait holds the frame while set */
    int seek_delta;            /* -1/+1 from LEFT/RIGHT; player consumes + clears it */
    int skipped;               /* consecutive dropped-render frames (internal) */
    int half_res;              /* half-vertical-res convert (faster, softer): automatic when over budget */
    int half_mode;             /* Y cycles: 0 automatic, 1 always half, 2 always full */
    uint32_t work_avg, budget; /* smoothed frame work and the frame time, in timer ticks */

    /* Audio-master clock (pb_init_audio): pace the loop off the streaming ring
     * so video tracks the true audio sample rate instead of a rounded vpf. */
    int audio_mode;   /* 1 = clock off snd_stream, 0 = vpf deadline */
    int arate;        /* audio sample rate (Hz) */
    int started;      /* playback has begun (lead reached) */
    int lead;         /* audio-master: samples the ring is kept ahead (adaptive) */
    uint32_t peak;    /* audio-master: slowest recent frame of work, in timer ticks */
    uint32_t t_begin; /* audio-master: when the current frame's work began */
    long base;        /* snd_stream_pos() at the instant t0 was captured */
    unsigned t0;      /* cpuGetTiming() when playback started */
} PbCtrl;

void pb_init(PbCtrl *c, int total_frames);

/* Like pb_init, but pace the frame loop off the streaming audio ring at
 * `arate` Hz (audio is the master clock). Video follows real audio time, so it
 * can never drift out of sync or lap the ring. Falls back to running as fast as
 * decode allows (skipping the convert) whenever the ring is close to draining. */
void pb_init_audio(PbCtrl *c, int total_frames, int arate);

/* Call at the very top of each frame's work. Advances the frame deadline by
 * one `vpf`-vblank period (dropping debt if we've fallen >1 frame behind) and
 * returns nonzero if there's no slack left before the deadline — i.e. the
 * caller should SKIP the expensive video convert/draw this frame so audio
 * stays real-time. At most a few consecutive renders are dropped before one is
 * forced, so the picture keeps updating even on a chronically slow decode. */
int pb_begin(PbCtrl *c, int cur, int vpf);

/* Call after the frame's work. Sleeps out any time remaining to the deadline
 * and polls input (holding while paused). Returns early on stop/seek. */
void pb_wait(PbCtrl *c);

/* Lookahead-audio mode, for players that decode the audio themselves, well ahead
 * of the picture (the audio is a separate stream, or can be read ahead). The
 * player keeps the ring `snd_stream_lead()` samples ahead of the audio clock and
 * shows frame i when the clock reaches that frame's timestamp, so picture and
 * sound stay in sync however far ahead the ring is:
 *   snd_stream_start(rate); pb_init_sync(&c, n, rate);
 *   push audio until snd_stream_playing(); pb_sync_start(&c);
 *   per frame: decode; pb_sync_wait(&c, ts, fill, user); draw; */
void pb_init_sync(PbCtrl *c, int total_frames, int arate);

/* Call right after the stream starts playing (sample 0 is being output now). */
void pb_sync_start(PbCtrl *c);

/* Audio samples the hardware has output so far (the audio clock). */
long pb_sync_played(PbCtrl *c);

/* Sleep (vblank by vblank, polling input and honouring pause) until the audio
 * clock reaches `ts` samples. `fill(user)` is called every wake-up so the ring
 * can be topped up. Returns early on stop; clears any LEFT/RIGHT request, which
 * the caller does not support. */
void pb_sync_wait(PbCtrl *c, long ts, void (*fill)(void *), void *user);

/* Debug: estimated samples buffered ahead of the audio consumer (0 if not in
 * audio-clock mode or not yet started). Watch for ring-overrun drift. */
long pb_buffered(PbCtrl *c);

#endif
