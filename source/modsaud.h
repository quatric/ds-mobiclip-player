/* Streaming decoders for the MODS "embedded" audio codecs that ride inside each
 * video chunk (the SX/codebook path lives in mods.c; this covers the other
 * three the muxer emits):
 *
 *   acodec 2 = FastAudio (MOFLEX float lattice, 40 bytes/ch -> 256 samples)
 *   acodec 3 = IMA-ADPCM (Nintendo DS, 128 bytes/ch -> 256 samples, planar)
 *   acodec 4 = PCM16     (512 bytes/ch -> 256 samples, planar s16le)
 *
 * Like the SX stream, each frame's audio tail is decoded inline during playback
 * and pushed (downmixed to mono) to the shared looping sound ring so the frame
 * loop paces the audio. State (ADPCM predictor / FastAudio lattice) carries
 * across frames per channel. Ported from mobipeg libavcodec fastaudio.c /
 * adpcm.c (adpcm_ima_expand_nibble_ref) and libavformat/mods.c splitting. */
#ifndef MODSAUD_H
#define MODSAUD_H

#include <stdint.h>

typedef struct {
    int   codec;          /* 2/3/4; 0 = disabled */
    int   nch;            /* 1..2 */
    /* IMA-ADPCM per-channel state */
    int   predictor[2];
    int   step_index[2];
    int   need_prime;     /* 1 = apply the next keyframe's state primer (start /
                           * after a seek); 0 = keep carried state (linear play,
                           * so a keyframe re-prime can't click) */
    /* FastAudio per-channel lattice state (fixed-point Q28: the 8-tap lattice
     * runs in integer SMULL math -- softfloat on the FPU-less ARM9 made this
     * codec ~109ms/frame). */
    int   f[2][8];
    int   last[2];
    float table[8][64];   /* coefficient tables, built once in ma_open (codec 2) */
    int16_t *tmp;         /* scratch: decoded per-channel samples for one block */
    int   tmpcap;
} MaStream;

/* Returns 0 and starts the sound ring on success, -1 if the codec/params are
 * unsupported (caller then plays video only). */
int  ma_open(MaStream *s, int codec, int nch, int arate);

/* Decode + stream this frame's audio. `vfield` is the byte offset where the
 * video bitstream ends (== mobi_consumed_bytes); `key_frame` selects the
 * per-codec keyframe header handling; `blocks` is the chunk word's low 14 bits
 * (256-sample blocks / FastAudio subframes this frame carries). */
void ma_frame(MaStream *s, const uint8_t *chunk, int size, int vfield,
              int key_frame, unsigned blocks);

/* Force the next keyframe to re-apply its state primer (call after a seek, so
 * ADPCM resyncs to the new position). */
void ma_reprime(MaStream *s);

void ma_close(MaStream *s);

#endif
