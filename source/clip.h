/* Frame-stepper abstraction over the video codecs, used by dual-screen
 * playback (where two clips must advance in lockstep, so the blocking
 * single-file players can't be reused). Video-only, RGB24 output.
 *
 * Platform-agnostic (pure FILE* + decoder cores); the per-platform dual driver
 * handles display, pacing and audio. Supports MODS, VX, RVID and Flipnote
 * (PPM/KWZ). */
#ifndef CLIP_H
#define CLIP_H

#include <stdint.h>

typedef struct Clip Clip;

/* Open by path (codec detected from extension/magic). NULL if unsupported. */
Clip *clip_open(const char *path);
void  clip_close(Clip *c);

int clip_width(Clip *c);
int clip_height(Clip *c);
int clip_fps_num(Clip *c);
int clip_fps_den(Clip *c);
int clip_loops(Clip *c);        /* 1 for PPM/KWZ (should loop), else 0 */

/* Decode the next frame to an internal RGB24 buffer. Returns 1 and sets
 * rgb/w/h, 0 at end of stream, <0 on error. */
int  clip_next(Clip *c, const uint8_t **rgb, int *w, int *h);

/* Restart from the first frame (for looping). */
void clip_reset(Clip *c);

#endif
