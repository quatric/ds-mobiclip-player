/*
 * MODS (Nintendo DS MobiClip) player.
 *
 * Parses a .mods container (see mobipeg libavformat/mods.c), decodes the
 * MobiClip video stream via mobi_dec, converts each YUV420P frame to RGB24
 * (YCgCo for native DS frames, BT.601 otherwise) and displays it on the top
 * screen. Video only for now; SX/FastAudio is a follow-up.
 */
#ifndef MODS_H
#define MODS_H

/* Returns 0 on success, <0 if the file isn't a decodable MobiClip .mods. */
int mods_play(const char *path);

#endif
