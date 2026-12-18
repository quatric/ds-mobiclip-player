/* FastVideoDS (.fv) player for Mobiflip DS. */
#ifndef FV_H
#define FV_H

/* Plays `path` on the top screen until the end or B/START. Returns 0 on success,
 * -1 if the file is not a usable FastVideoDS clip. */
int fv_play(const char *path);

#endif
