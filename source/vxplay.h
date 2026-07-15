/*
 * VXDS (.vx ActImagine / MobiClip DS) player. Parses the container (see
 * mobipeg libavformat/vxdec.c), decodes video via vx_dec and displays it.
 * Video only for now; SX/FastAudio (vx_audio) is a follow-up.
 */
#ifndef VXPLAY_H
#define VXPLAY_H

int vx_play(const char *path);

#endif
