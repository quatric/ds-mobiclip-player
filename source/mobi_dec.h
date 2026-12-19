/*
 * Standalone MobiClip video decoder (Wii .mo), ported from FFmpeg's
 * libavcodec/mobiclip.c (LGPL) by Florian Nouwt / Adib Surani / Paul B Mahol.
 * Stripped of all FFmpeg infrastructure for bare-metal devkitPPC use.
 */
#ifndef MOBI_DEC_H
#define MOBI_DEC_H

#include <stdint.h>

/* A decoded YUV420P frame. Planes are owned by the decoder. */
typedef struct MoFrame {
    int width, height;
    uint8_t *data[3]; /* Y, U, V */
    int linesize[3];
    int key_frame;
    int moflex; /* 0 = YCgCo (native Wii), 1 = BT.601 YCbCr */
} MoFrame;

typedef struct MobiDecoder MobiDecoder;

/* width/height must be multiples of 16. Returns NULL on failure. */
MobiDecoder *mobi_open(int width, int height);
void mobi_close(MobiDecoder *d);

/*
 * Decode one compressed video packet. On success returns 0 and sets *out to
 * an internal frame valid until the next call. Returns <0 on error.
 */
int mobi_decode(MobiDecoder *d, const uint8_t *data, int size, MoFrame **out);

/* Bytes of the packet consumed by the last mobi_decode()'s video bits, rounded
 * up to a 16-bit word. The .mods SX audio tail begins at this byte offset in
 * the original packet (see libavcodec/mobiclip.c mobiclip_consumed_bytes). */
int mobi_consumed_bytes(MobiDecoder *d);

/* One byte per 16x16 macroblock, row-major (*mb_w per row): 1 where the picture differs from
 * the one the screen last showed. The decoder only ever sets entries; the player clears them
 * once it has converted the macroblock (set them all again to force a full redraw). */
uint8_t *mobi_dirty(MobiDecoder *d, int *mb_w);

#endif
