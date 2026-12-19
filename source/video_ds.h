/* Mobiflip DS top-screen video output.
 *
 * Uses a 16-bit (BGR555) bitmap background on the main engine. Source frames
 * are RGB24; they are centred (1:1) when they fit in 256x192, otherwise
 * nearest-neighbour downscaled to fit. */
#ifndef VIDEO_DS_H
#define VIDEO_DS_H

#include <stdint.h>

#define VID_DS_W 256
#define VID_DS_H 192

void vid_ds_init(void);

/* Set up the sub engine (bottom screen) as a bitmap BG for dual-screen video.
 * Destroys the text console; the caller restores it (consoleDemoInit) after. */
void vid_ds_init_bottom(void);

/* Clear the top screen to black. */
void vid_ds_clear(void);

/* Blit an RGB24 (w*h*3) frame to the top / bottom screen. */
void vid_ds_draw_rgb24(const uint8_t *rgb, int w, int h);
void vid_ds_draw_rgb24_bottom(const uint8_t *rgb, int w, int h);

/* Blit a BGR555 frame (already DS-native), w*h u16. Used by formats that
 * decode straight to 555 (RVID, etc). */
void vid_ds_draw_bgr555(const uint16_t *px, int w, int h);

/* Return a pointer into the top-screen framebuffer already offset to center
 * a w*h image (w<=256, h<=192; no scaling), with row stride 256 u16s. Lets
 * a decoder write pixels straight into VRAM, skipping an intermediate
 * buffer + blit copy. Caller must fill exactly w columns per row using the
 * returned stride to advance rows. Returns NULL if the top screen isn't set
 * up or the image doesn't fit without scaling. */
uint16_t *vid_ds_lock_top(int w, int h, int *stride);

/* Push the back buffer written via vid_ds_lock_top to the screen (DMA to VRAM).
 * Call once after filling the frame. */
void vid_ds_present_top(void);

/* Per-channel clamp+shift+pack tables for YCbCr -> BGR555 converts: index is
 * (value + 256), the value may be out of [0,255] before clamping. r5 holds bits
 * 0-4, g5 bits 5-9, b5 bits 10-14, each already clamped to 5 bits and shifted into
 * place. Resident in DTCM (see video_ds.c). Call vid_ds_build_lut() once. */
extern uint16_t vid_r5[1024], vid_g5[1024], vid_b5[1024];
void vid_ds_build_lut(void);

/* Copy `n` words (a multiple of 8) from `s` to `d`, each ORed with `mask`, in load/store-multiple
 * bursts. Both pointers must be word aligned. Much cheaper into VRAM than halfword stores. */
void vid_ds_copy_words(uint32_t *d, const uint32_t *s, uint32_t n, uint32_t mask);

#endif
