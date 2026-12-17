/* ActImagine / MobiClip DS (.vx) audio decoder for Mobiflip-DS.
 *
 * Port of mobipeg libavcodec/vx_audio.c: a 128-sample-per-frame LPC/pulse codec
 * (the "SX codebook" codec, shared with .mods SX). Audio AFrames follow the
 * video bits in the same word-aligned, byte-swapped .vx bitstream, so the
 * caller decodes the video frame first (vx_decode) then hands this decoder the
 * continued bit reader (vx_get_bits) plus the per-frame AFrame count.
 *
 * Mono only (VXDS is mono), matching the container. State (LPC filter, scale,
 * previous pulses/samples) is carried across AFrames for the stream lifetime.
 */
#ifndef VX_AUDIO_H
#define VX_AUDIO_H

#include <stdint.h>
#include "mobi_bits.h"

#define VXA_EXTRADATA_SIZE (3 * 64 * 8 * 2 + 8 * 2 + 8 * 4 + 4) /* 3124 bytes */
#define VXA_AFRAME_SAMPLES 128

typedef struct VxAudio VxAudio;

/* Parse a 3124-byte audio-extradata block (codebooks etc.). NULL on failure. */
VxAudio *vxa_open(const uint8_t *extradata);
void vxa_close(VxAudio *a);

/* Decode `nb_aframes` AFrames (128 samples each) from `gb`, appending 16-bit
 * mono samples to out[]. Returns samples written, or -1 on error. */
int vxa_decode(VxAudio *a, BitReader *gb, int nb_aframes, int16_t *out);

#endif
