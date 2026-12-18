/* Host check for source/mp2.c: decode an .mp2 with the DS decoder and compare it
 * with a stereo s16le reference decode (e.g. from ffmpeg), mixed to mono.
 *   cc -O2 -Isource scripts/host_mp2.c source/mp2.c -o host_mp2 -lm
 *   host_mp2 in.mp2 [ref_stereo.s16 [out_mono.s16]]                            */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "mp2.h"

int main(int argc, char **argv)
{
    if (argc < 2) return 2;
    FILE *fp = fopen(argv[1], "rb");
    if (!fp) return 2;
    fseek(fp, 0, SEEK_END);
    long len = ftell(fp);
    Mp2 *m = mp2_open(fp, 0, len);
    if (!m) {
        puts("not MPEG-1 Layer II");
        return 1;
    }
    FILE *ref = argc > 2 ? fopen(argv[2], "rb") : NULL;
    FILE *outf = argc > 3 ? fopen(argv[3], "wb") : NULL;
    int16_t pcm[MP2_SAMPLES_PER_FRAME], r[MP2_SAMPLES_PER_FRAME * 2];
    long total = 0, refn = 0, big = 0;
    double es = 0, ee = 0, sxy = 0, sxx = 0, syy = 0;
    int maxerr = 0, peak = 0, clip = 0, errat = 0, errmine = 0, errref = 0;
    while (mp2_decode(m, pcm)) {
        size_t got = ref ? fread(r, 4, MP2_SAMPLES_PER_FRAME, ref) : 0;
        for (int i = 0; i < MP2_SAMPLES_PER_FRAME; i++) {
            if (abs(pcm[i]) > peak) peak = abs(pcm[i]);
            if (pcm[i] == 32767 || pcm[i] == -32768) clip++;
            if ((size_t)i < got) {
                int ex = (r[2 * i] + r[2 * i + 1]) >> 1;
                int e = pcm[i] - ex;
                if (abs(e) > maxerr) {
                    maxerr = abs(e);
                    errat = refn;
                    errmine = pcm[i];
                    errref = ex;
                }
                if (abs(e) > 2) big++;
                sxy += (double)ex * pcm[i];
                sxx += (double)pcm[i] * pcm[i];
                syy += (double)ex * ex;
                es += (double)ex * ex;
                ee += (double)e * e;
                refn++;
            }
        }
        if (outf) fwrite(pcm, 2, MP2_SAMPLES_PER_FRAME, outf);
        total += MP2_SAMPLES_PER_FRAME;
    }
    printf("rate %d  samples %ld  peak %d  clipped %d", mp2_samplerate(m), total, peak, clip);
    if (ref)
        printf("  compared %ld  max|err| %d (at %d: %d vs ref %d)  >2lsb %ld  SNR %.1f dB", refn, maxerr, errat,
               errmine, errref, big, ee > 0 ? 10 * log10(es / ee) : 999.0);
    if (ref) printf("  gain %.4f corr %.4f", sxx > 0 ? sxy / sxx : 0, sxx > 0 && syy > 0 ? sxy / sqrt(sxx * syy) : 0);
    puts("");
    return 0;
}
