/* Dual-screen playback: two 2D videos at once, one per screen. Video only.
 * The sub engine (bottom) is switched to a bitmap BG; the caller must restore
 * the text console afterwards. */
#ifndef DUALPLAY_H
#define DUALPLAY_H
int dual_play(const char *path_top, const char *path_bottom);
#endif
