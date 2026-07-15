/* RocketVideo (RVID) player for Mobiflip DS.
 *
 * Supports the modern v4/v5 16-bit-per-pixel output (RGB555 / RGB565), both
 * raw and per-frame LZ77-compressed, played forward, with raw PCM audio
 * (mono or stereo, 8/16-bit). 8bpp paletted, GBA and dual-screen variants are
 * not handled.
 *
 * Format reference: RocketRobz/RocketVideoPlayer common/rvidHeader.{h,cpp}.
 */
#ifndef RVID_H
#define RVID_H

/* Opens `path`, plays it on the top screen until it ends or B/START.
 * Returns 0 on success, -1 if the file isn't a usable RVID. */
int rvid_play(const char *path);

#endif
