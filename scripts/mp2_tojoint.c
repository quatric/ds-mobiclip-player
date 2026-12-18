/* Test tool: rewrite a plain-stereo, CRC-less MPEG-1 Layer II stream as a valid
 * joint-stereo stream (intensity above the bound), so the joint-stereo path of
 * source/mp2.c can be checked against another decoder. Above the bound the
 * left channel's allocation and samples are shared; each channel keeps its own
 * scale factors. The result sounds different from the input, which is fine.
 *   cc -O2 -Isource scripts/mp2_tojoint.c -o mp2_tojoint
 *   mp2_tojoint in.mp2 out.mp2 <mode_ext 0..3>   (bound = 4, 8, 12, 16)       */
#include "../source/mp2.c"

typedef struct {
    uint8_t b[MAX_FRAME + 8];
    int bp;
} BW;
static void wr(BW *w, uint32_t v, int n)
{
    for (int i = n - 1; i >= 0; i--) {
        if ((v >> i) & 1) w->b[w->bp >> 3] |= 0x80 >> (w->bp & 7);
        w->bp++;
    }
}

typedef struct {
    int v, r[3];
} Smp;

int main(int argc, char **argv)
{
    if (argc < 4) return 2;
    FILE *fp = fopen(argv[1], "rb"), *out = fopen(argv[2], "wb");
    int ext = atoi(argv[3]);
    fseek(fp, 0, SEEK_END);
    long len = ftell(fp);
    Mp2 *m = mp2_open(fp, 0, len);
    if (!m || m->mode != 0) return 1;
    int crc, size, nframes = 0;
    while ((size = next_frame(m, &crc))) {
        if (crc) return 1;
        m->bp = 32;
        m->bits = size * 8;
        int tab2 = MP2_QUANT_LUT_STEP_1[1][m->bitrate_index];
        int tab3 = MP2_QUANT_LUT_STEP_2[tab2][m->samplerate_index];
        int sblimit = tab3 & 63;
        tab3 >>= 6;
        int bound = (ext + 1) << 2;
        if (bound > sblimit) bound = sblimit;

        const mp2_quant_t *alloc[2][32];
        int acode[2][32], abits[32], scfsi[2][32], scf[2][32][3];
        memset(alloc, 0, sizeof(alloc));
        memset(scf, 0, sizeof(scf));
        for (int sb = 0; sb < sblimit; sb++) {
            int tab4 = MP2_QUANT_LUT_STEP_3[tab3][sb];
            abits[sb] = tab4 >> 4;
            for (int c = 0; c < 2; c++) {
                acode[c][sb] = rd(m, abits[sb]);
                int qi = MP2_QUANT_LUT_STEP_4[tab4 & 15][acode[c][sb]];
                alloc[c][sb] = qi ? &MP2_QUANT_TAB[qi - 1] : NULL;
            }
        }
        for (int sb = 0; sb < sblimit; sb++)
            for (int c = 0; c < 2; c++)
                if (alloc[c][sb]) scfsi[c][sb] = rd(m, 2);
        for (int sb = 0; sb < sblimit; sb++)
            for (int c = 0; c < 2; c++) {
                if (!alloc[c][sb]) continue;
                int *sf = scf[c][sb];
                switch (scfsi[c][sb]) {
                case 0:
                    sf[0] = rd(m, 6);
                    sf[1] = rd(m, 6);
                    sf[2] = rd(m, 6);
                    break;
                case 1:
                    sf[0] = sf[1] = rd(m, 6);
                    sf[2] = rd(m, 6);
                    break;
                case 2:
                    sf[0] = sf[1] = sf[2] = rd(m, 6);
                    break;
                default:
                    sf[0] = rd(m, 6);
                    sf[1] = sf[2] = rd(m, 6);
                    break;
                }
            }
        static Smp smp[3][4][32][2];
        memset(smp, 0, sizeof(smp));
        for (int part = 0; part < 3; part++)
            for (int gr = 0; gr < 4; gr++)
                for (int sb = 0; sb < sblimit; sb++)
                    for (int c = 0; c < 2; c++) {
                        const mp2_quant_t *q = alloc[c][sb];
                        if (!q) continue;
                        Smp *s = &smp[part][gr][sb][c];
                        if (q->group) {
                            s->v = rd(m, q->bits);
                        } else {
                            s->r[0] = rd(m, q->bits);
                            s->r[1] = rd(m, q->bits);
                            s->r[2] = rd(m, q->bits);
                        }
                    }

        /* emit as joint stereo */
        BW w;
        memset(&w, 0, sizeof(w));
        memcpy(w.b, m->buf, 4);
        w.b[3] = (w.b[3] & 0x0F) | (1 << 6) | (ext << 4);
        w.bp = 32;
        for (int sb = 0; sb < sblimit; sb++) {
            wr(&w, acode[0][sb], abits[sb]);
            if (sb < bound) wr(&w, acode[1][sb], abits[sb]);
        }
        const mp2_quant_t *eff[2][32]; /* allocation as the joint-stereo decoder sees it */
        for (int sb = 0; sb < sblimit; sb++) {
            eff[0][sb] = alloc[0][sb];
            eff[1][sb] = sb < bound ? alloc[1][sb] : alloc[0][sb];
        }
        int esfi[2][32], esf[2][32][3];
        for (int sb = 0; sb < sblimit; sb++)
            for (int c = 0; c < 2; c++) {
                if (!eff[c][sb]) continue;
                if (c == 1 && sb >= bound && !alloc[1][sb]) {
                    esfi[1][sb] = 2;
                    esf[1][sb][0] = esf[1][sb][1] = esf[1][sb][2] = 25;
                } else {
                    esfi[c][sb] = scfsi[c][sb];
                    memcpy(esf[c][sb], scf[c][sb], sizeof(esf[c][sb]));
                }
                wr(&w, esfi[c][sb], 2);
            }
        for (int sb = 0; sb < sblimit; sb++)
            for (int c = 0; c < 2; c++) {
                if (!eff[c][sb]) continue;
                int *sf = esf[c][sb];
                switch (esfi[c][sb]) {
                case 0:
                    wr(&w, sf[0], 6);
                    wr(&w, sf[1], 6);
                    wr(&w, sf[2], 6);
                    break;
                case 1:
                    wr(&w, sf[0], 6);
                    wr(&w, sf[2], 6);
                    break;
                case 2:
                    wr(&w, sf[0], 6);
                    break;
                default:
                    wr(&w, sf[0], 6);
                    wr(&w, sf[1], 6);
                    break;
                }
            }
        for (int part = 0; part < 3; part++)
            for (int gr = 0; gr < 4; gr++)
                for (int sb = 0; sb < sblimit; sb++)
                    for (int c = 0; c < (sb < bound ? 2 : 1); c++) {
                        const mp2_quant_t *q = alloc[c][sb];
                        if (!q) continue;
                        Smp *s = &smp[part][gr][sb][c];
                        if (q->group)
                            wr(&w, s->v, q->bits);
                        else
                            for (int k = 0; k < 3; k++)
                                wr(&w, s->r[k], q->bits);
                    }
        if (w.bp > size * 8) {
            fprintf(stderr, "frame %d overflow\n", nframes);
            return 1;
        }
        fwrite(w.b, 1, size, out);
        nframes++;
    }
    printf("%d frames, bound %d\n", nframes, (ext + 1) << 2);
    return 0;
}
