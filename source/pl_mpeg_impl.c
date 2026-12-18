/* pl_mpeg is compiled in ARM mode: its bit reader and block decode are hot loops,
 * and Thumb is slower for them on the ARM9. (The build defaults to Thumb.) */
#ifdef ARM9
#pragma GCC target("arm")
#endif
/* Single translation unit that compiles the pl_mpeg implementation.
 * pl_mpeg (c) Dominic Szablewski, MIT. Used for DPG (MPEG1 video + MP2 audio). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <math.h>
#define PL_MPEG_IMPLEMENTATION
#include "pl_mpeg.h"
