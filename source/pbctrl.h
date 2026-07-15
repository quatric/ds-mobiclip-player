/* Shared playback controls for the Mobiflip-DS players.
 *
 * Centralises per-frame housekeeping: pacing (vblank wait), a progress bar on
 * the text console, and the shortcuts (matching the Wii player):
 *   A         pause / resume
 *   B / START stop
 *   X         swap the video to the other screen
 *   Y         dual-screen (play a 2nd video on the other screen)
 *   LEFT/RIGHT skip to the previous/next keyframe (players that support seeking
 *             read seek_delta and clear it)
 * Each player calls pb_wait() once per displayed frame. */
#ifndef PBCTRL_H
#define PBCTRL_H

typedef struct {
    int total;       /* total frames (0 if unknown -> no bar) */
    int cur;         /* current frame index */
    int stop;        /* B/START pressed */
    int paused;      /* A toggles; pb_wait holds the frame while set */
    int want_dual;   /* Y pressed */
    int seek_delta;  /* -1/+1 from LEFT/RIGHT; player consumes + clears it */
} PbCtrl;

void pb_init(PbCtrl *c, int total_frames);

/* Wait `vpf` vblanks for frame `cur`, drawing the progress bar and polling
 * input (holding while paused). Returns early on stop/dual/seek. */
void pb_wait(PbCtrl *c, int cur, int vpf);

/* Returns 1 (and clears) if Y was pressed during the last playback. */
int  pb_take_dual_request(void);

#endif
