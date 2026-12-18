/* Host-side MODS decode check: decodes frame N of a .mods with source/mobi_dec.c
 * and writes it as a PPM, to compare against the source video (see scripts/host_check.sh).
 *   cc -O1 -Isource scripts/host_mods.c source/mobi_dec.c -o host_mods
 *   ./host_mods in.mods N out.ppm */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include "mobi_dec.h"

static unsigned rl32(const uint8_t *p)
{
    return p[0] | p[1] << 8 | p[2] << 16 | (unsigned)p[3] << 24;
}
static int clamp(int v)
{
    return v < 0 ? 0 : v > 255 ? 255 : v;
}

int main(int argc, char **argv)
{
    if (argc < 4) return 2;
    FILE *fp = fopen(argv[1], "rb");
    int want = atoi(argv[2]);
    if (!fp) return 1;
    fseek(fp, 0, SEEK_END);
    long sz = ftell(fp);
    fseek(fp, 0, SEEK_SET);
    uint8_t *f = malloc(sz);
    if (fread(f, 1, sz, fp) != (size_t)sz) return 1;
    if (memcmp(f, "MODSN3\x0a\x00", 8)) {
        fprintf(stderr, "bad magic\n");
        return 1;
    }
    unsigned nframes = rl32(f + 8), w = rl32(f + 12), h = rl32(f + 16);
    unsigned kfoff = rl32(f + 0x28), nkf = rl32(f + 0x2C), end = rl32(f + 0x24);
    unsigned acodec = f[0x18] | f[0x19] << 8;
    fprintf(stderr, "frames %u %ux%u acodec %u nkf %u\n", nframes, w, h, acodec, nkf);
    MobiDecoder *d = mobi_open((w + 15) & ~15, (h + 15) & ~15);
    long pos = rl32(f + kfoff + 4);
    for (int i = 0; i <= want && (unsigned)i < nframes; i++) {
        if (end > kfoff && pos >= end) break;
        unsigned word = rl32(f + pos);
        unsigned size = word >> 14;
        MoFrame *o = NULL;
        int r = mobi_decode(d, f + pos + 4, size, &o);
        if (r < 0 || !o) {
            fprintf(stderr, "decode fail at %d (size %u)\n", i, size);
            return 3;
        }
        pos += 4 + size;
        if (i == want) {
            FILE *out = fopen(argv[3], "wb");
            fprintf(out, "P6\n%u %u\n255\n", w, h);
            long sum = 0;
            for (unsigned y = 0; y < h; y++)
                for (unsigned x = 0; x < w; x++) {
                    int Y = o->data[0][y * o->linesize[0] + x];
                    int c1 = o->data[1][(y >> 1) * o->linesize[1] + (x >> 1)] - 128;
                    int c2 = o->data[2][(y >> 1) * o->linesize[2] + (x >> 1)] - 128;
                    int R, G, B;
                    if (!o->moflex) {
                        R = Y + c2 - c1;
                        G = Y + c1;
                        B = Y - c1 - c2;
                    } else {
                        R = Y + ((91881 * c2) >> 16);
                        G = Y - ((22554 * c1) >> 16) - ((46802 * c2) >> 16);
                        B = Y + ((116130 * c1) >> 16);
                    }
                    fputc(clamp(R), out);
                    fputc(clamp(G), out);
                    fputc(clamp(B), out);
                    sum += Y;
                }
            fclose(out);
            fprintf(stderr, "frame %d key %d moflex %d meanY %ld\n", i, o->key_frame, o->moflex, sum / (w * h));
        }
    }
    return 0;
}
