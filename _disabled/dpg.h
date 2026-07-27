/* DPG (Nintendo DS MPEG1 video) player for Mobiflip DS.
 *
 * DPG = "DPGn" header + raw MPEG1 video elementary stream + MP2 audio.
 * Decoded with pl_mpeg. Versions DPG0-DPG4 share the first 36-byte header.
 * Header layout (from artm/dpgconv write_header):
 *   0x00 4s   magic "DPGn"
 *   0x04 <i32 frame count
 *   0x08 >i16 fps (integer, BIG-endian)
 *   0x0A >i16 reserved
 *   0x0C <i32 audio sample rate
 *   0x10 <i32 reserved (audio format)
 *   0x14 <i32 audio start offset
 *   0x18 <i32 audio size
 *   0x1C <i32 video start offset
 *   0x20 <i32 video size
 *   (DPG2+: 0x24 gop start, 0x28 gop size; DPG!=1: pixel format; DPG4: "THM0"+thumb)
 */
#ifndef DPG_H
#define DPG_H

/* Plays `path` on the top screen until end or B/START. Returns 0 on success,
 * -1 if not a usable DPG. */
int dpg_play(const char *path);

#endif
