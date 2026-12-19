/*
 * Standalone ActImagine / MobiClip DS (.vx) video decoder.
 * Ported from mobipeg libavcodec/vx.c (+ vx_cavlc_vlc.h), stripped of ffmpeg
 * infrastructure (get_bits/golomb/vlc/bswapdsp) for bare-metal DS use.
 *
 * Decodes one payload per call to an internal RGB24 frame (the VX bitstream
 * carries a YCoCg-style approximation; the decoder does the RGB conversion
 * itself, matching vx_yuv_to_rgb24).
 */
#ifndef VX_DEC_H
#define VX_DEC_H

#include <stdint.h>

typedef struct VXDecoder VXDecoder;

/* width/height must be multiples of 16. quantizer from the container header. */
VXDecoder *vx_open(int width, int height, int quantizer);
void vx_close(VXDecoder *d);

/* Decode one frame payload (raw, pre-bswap). Returns a pointer to an internal
 * width*height*3 RGB24 buffer valid until the next call, or NULL on error. */
const uint8_t *vx_decode(VXDecoder *d, const uint8_t *data, int size);

/* As vx_decode(), but returns the three YUV420P planes (Y w*h, U and V w/2*h/2,
 * tightly packed) without the RGB conversion. 0 on success, -1 on error. */
int vx_decode_yuv(VXDecoder *d, const uint8_t *data, int size, const uint8_t *planes[3]);
/* Per-16x16-macroblock flags of the last decoded frame (row-major, *mb_w per row): 0 = a
 * zero-vector copy of the previous decoded picture, 1 = changed. The caller may overwrite them. */
uint8_t *vx_dirty(VXDecoder *d, int *mb_w);
int vx_width(VXDecoder *d);
int vx_height(VXDecoder *d);

/* Bit reader state (bswapped buffer, bit position, total bits) right after the
 * last vx_decode()'s video bits — the audio AFrames continue from there. Valid
 * only until the next vx_decode() call. */
void vx_get_bits(VXDecoder *d, const uint8_t **buf, int *pos, int *size_bits);

#endif
