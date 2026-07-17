/* Shared playback controls for the Mobiflip-DS players.
 *
 * Centralises per-frame housekeeping: pacing (vblank wait) and the shortcuts:
 *   A         pause / resume
 *   B / START stop
 *   X         swap the video to the other screen
 *   LEFT/RIGHT skip to the previous/next keyframe (players that support seeking
 *             read seek_delta and clear it)
 * Each player calls pb_wait() once per displayed frame. */
#ifndef PBCTRL_H
#define PBCTRL_H

typedef struct {
    int total;       /* total frames (0 if unknown) */
    int cur;         /* current frame index */
    int stop;        /* B/START pressed */
    int paused;      /* A toggles; pb_wait holds the frame while set */
    int seek_delta;  /* -1/+1 from LEFT/RIGHT; player consumes + clears it */
} PbCtrl;

void pb_init(PbCtrl *c, int total_frames);

/* Wait `vpf` vblanks for frame `cur`, polling input (holding while paused).
 * Returns early on stop/seek. */
void pb_wait(PbCtrl *c, int cur, int vpf);

#endif
