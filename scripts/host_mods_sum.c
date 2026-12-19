/* Host-side regression check of source/mobi_dec.c: decodes every frame of a .mods and
 * prints one checksum over all decoded planes, so an optimised decoder can be compared
 * with the previous one. A second argument repeats the run (for profiling).
 *   cc -O1 -Isource scripts/host_mods_sum.c source/mobi_dec.c -o host_mods_sum
 *   ./host_mods_sum in.mods [reps] */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include "mobi_dec.h"

static unsigned rl32(const uint8_t *p)
{
    return p[0] | p[1] << 8 | p[2] << 16 | (unsigned)p[3] << 24;
}

int main(int argc, char **argv)
{
    if (argc < 2) return 2;
    int reps = argc > 2 ? atoi(argv[2]) : 1;
    FILE *fp = fopen(argv[1], "rb");
    if (!fp) return 1;
    fseek(fp, 0, SEEK_END);
    long sz = ftell(fp);
    fseek(fp, 0, SEEK_SET);
    uint8_t *f = malloc(sz);
    if (fread(f, 1, sz, fp) != (size_t)sz) return 1;
    if (memcmp(f, "MODSN3\x0a\x00", 8)) return 1;
    unsigned nframes = rl32(f + 8), w = rl32(f + 12), h = rl32(f + 16);
    unsigned kfoff = rl32(f + 0x28), end = rl32(f + 0x24);
    uint32_t sum = 2166136261u;
    long decoded = 0;
    for (int r = 0; r < reps; r++) {
        MobiDecoder *d = mobi_open((w + 15) & ~15, (h + 15) & ~15);
        long pos = rl32(f + kfoff + 4);
        for (unsigned i = 0; i < nframes; i++) {
            if (end > kfoff && pos >= end) break;
            unsigned size = rl32(f + pos) >> 14;
            MoFrame *o = NULL;
            if (mobi_decode(d, f + pos + 4, size, &o) < 0 || !o) {
                fprintf(stderr, "decode fail at %u\n", i);
                return 3;
            }
            pos += 4 + size;
            decoded++;
            for (int p = 0; p < 3 && r == 0; p++) {
                unsigned pw = p ? w / 2 : w, ph = p ? h / 2 : h;
                for (unsigned y = 0; y < ph; y++)
                    for (unsigned x = 0; x < pw; x++)
                        sum = (sum ^ o->data[p][y * o->linesize[p] + x]) * 16777619u;
            }
        }
        mobi_close(d);
    }
    printf("%ld frames checksum %08x\n", decoded, sum);
    return 0;
}
