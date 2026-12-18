/* Integer MPEG-1 Layer II (MP2) decoder for the DS ARM9, which has no FPU.
 *
 * Output is mono: the two channels are mixed in the subband domain before the
 * synthesis filterbank. The filterbank is linear, so this equals mixing the PCM
 * afterwards (the players here output mono) at half the cost.
 *
 * The decoder is built on pl_mpeg's float decoder (tables and the 32-point DCT
 * are generated from pl_mpeg.h by scripts/gen_mp2_tables.py). */
#ifndef MP2_H
#define MP2_H

#include <stdint.h>
#include <stdio.h>

#define MP2_SAMPLES_PER_FRAME 1152

typedef struct Mp2 Mp2;

/* Decode MP2 frames from bytes [start, end) of `fp`. The caller keeps ownership
 * of `fp`, which must stay open. The decoder seeks before every read, so the
 * handle may be shared; a separate handle avoids backward seeks on FAT. Returns NULL if no MPEG-1 Layer II frame is
 * found. */
Mp2 *mp2_open(FILE *fp, long start, long end);

/* Sample rate (32000, 44100 or 48000) of the stream. */
int mp2_samplerate(const Mp2 *m);

/* Decode the next frame into `pcm` (MP2_SAMPLES_PER_FRAME mono int16).
 * Returns the sample count, or 0 at the end of the stream. A damaged frame
 * decodes to silence so timing is kept. */
int mp2_decode(Mp2 *m, int16_t *pcm);

void mp2_close(Mp2 *m);

#endif
