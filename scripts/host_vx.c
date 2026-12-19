/* Host-side check of source/vx_dec.c: decodes every frame of a .vx file and writes
 * the RGB24 output, so a faster decoder can be compared byte for byte.
 *   cc -O1 -Isource scripts/host_vx.c source/vx_dec.c -o host_vx
 *   ./host_vx in.vx frames.rgb */
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include "vx_dec.h"

static unsigned rl(FILE *f, int n)
{
    unsigned v = 0;
    for (int i = 0; i < n; i++)
        v |= (unsigned)fgetc(f) << (8 * i);
    return v;
}

int main(int argc, char **argv)
{
    if (argc < 3) return 2;
    FILE *fp = fopen(argv[1], "rb"), *out = fopen(argv[2], "wb");
    if (!fp || !out) return 1;
    fseek(fp, 4, SEEK_SET);
    unsigned n = rl(fp, 4), w = rl(fp, 4), h = rl(fp, 4);
    rl(fp, 4);
    unsigned q = rl(fp, 4);
    VXDecoder *d = vx_open((int)w, (int)h, (int)q);
    if (!d) return 1;
    fseek(fp, 0x30, SEEK_SET);
    uint8_t *buf = malloc(1 << 20);
    for (unsigned i = 0; i < n; i++) {
        int fsz = (int)rl(fp, 2);
        rl(fp, 2);
        int payload = fsz - 2;
        if (feof(fp) || payload <= 0 || payload > (1 << 20)) break;
        if (fread(buf, 1, payload, fp) != (size_t)payload) break;
        const uint8_t *rgb = vx_decode(d, buf, payload);
        if (!rgb) return 1;
        fwrite(rgb, 3, w * h, out);
    }
    return 0;
}
