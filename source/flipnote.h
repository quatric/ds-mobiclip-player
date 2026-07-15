/*
 * Flipnote Studio decoder: PPM (DSi) and KWZ (3DS).
 *
 * Both formats decode to RGB24 frames (PPM 256x192, KWZ 320x240) and carry
 * Flipnote IMA-ADPCM audio. Video/audio algorithms ported from the
 * ffmpeg_encoder demuxers (libavformat/ppmdec.c, kwzdec.c), themselves ported
 * from flipnote.js (jaames, MIT).
 *
 * Frames MUST be decoded in increasing order (inter-frame diffing / persistent
 * layer buffers); the player only ever plays forward.
 */
#ifndef FLIPNOTE_H
#define FLIPNOTE_H

#include <stdint.h>

typedef enum { FN_NONE = 0, FN_PPM, FN_KWZ } FlipKind;

typedef struct Flipnote Flipnote;

/* Returns NULL if the file isn't a PPM/KWZ Flipnote. */
Flipnote *flip_open(const char *path);
void      flip_close(Flipnote *f);

FlipKind  flip_kind(Flipnote *f);
int       flip_width(Flipnote *f);
int       flip_height(Flipnote *f);
int       flip_frame_count(Flipnote *f);
int       flip_fps_num(Flipnote *f);   /* framerate = num/den */
int       flip_fps_den(Flipnote *f);

/* Decode frame `index` (must be the next sequential frame); returns a pointer
 * to an internal width*height*3 RGB24 buffer, or NULL on error. */
const uint8_t *flip_decode(Flipnote *f, int index);

/* Reset persistent decode state so playback can restart from frame 0 (loop). */
void flip_reset(Flipnote *f);

/* Mixed mono master audio (BGM + sound effects), built at open time to match
 * the ffmpeg ppmflipdec.c / kwzdec.c pipeline. The buffer is owned by the
 * Flipnote and freed by flip_close(); the player plays it looped alongside the
 * looping video. Returns 0 rate / NULL data when the note has no audio. */
int             flip_audio_rate(Flipnote *f);     /* master rate, 0 if silent */
int             flip_audio_samples(Flipnote *f);  /* mono int16 sample count   */
const int16_t  *flip_audio_data(Flipnote *f);

#endif
