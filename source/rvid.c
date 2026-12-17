/* RocketVideo (.rvid) player for Mobiflip-DS.
 *
 * Plays v3-5 RocketVideo files: 16bpp (RGB555 / RGB565) frames, optionally
 * Nintendo-LZ10 compressed, plus raw PCM audio (mono or stereo, 8/16-bit).
 *
 * Frame layout is driven by the frame OFFSET TABLE at 0x200 (u32 absolute
 * offset per frame) — NOT sequential reads — so de-duplicated frames (several
 * table entries pointing at the same data) work, and the tables that sit
 * between the header and the frame data aren't misread as pixels. Matches
 * RocketVideoPlayer/common/rvidHeader.* and mobipeg rvid.py.
 *
 * Not handled: 8bpp/palette (bmpMode 0), dual-screen / GBA (dualScreen 2),
 * interlacing. */
#include <nds.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "rvid.h"
#include "video_ds.h"
#include "pbctrl.h"

/* On-disk header (little-endian, matches rvidHeaderInfo4 for v3/4/5). */
typedef struct {
    uint32_t magic; /* "RVID" = 0x44495652 */
    uint32_t ver;
    uint32_t frames;
    uint8_t fps;
    uint8_t vRes;
    uint8_t interlaced;
    uint8_t dualScreen; /* 2 => GBA */
    uint16_t sampleRate;
    uint8_t audioBitMode; /* 0 = 8-bit, 1 = 16-bit */
    uint8_t bmpMode;      /* 0=8bpp, 1=RGB555, 2=RGB565 */
    uint32_t sizeTableOff;
    uint32_t soundLeftOff;
    uint32_t soundRightOff;
} __attribute__((packed)) RvidHdr4;

#define RVID_MAGIC    0x44495652u
#define FRAMES_OFFSET 0x200

/* Load [off, end) of the file into a fresh DC-flushed buffer for playback. */
static int16_t *load_pcm(FILE *fp, uint32_t off, uint32_t end)
{
    if (!off || end <= off) return NULL;
    uint32_t bytes = end - off;
    int16_t *buf = malloc(bytes);
    if (!buf) return NULL;
    fseek(fp, off, SEEK_SET);
    if (fread(buf, 1, bytes, fp) != bytes) {
        free(buf);
        return NULL;
    }
    DC_FlushRange(buf, bytes);
    return buf;
}

int rvid_play(const char *path)
{
    FILE *fp = fopen(path, "rb");
    if (!fp) return -1;

    uint32_t chk[2];
    if (fread(chk, 4, 2, fp) != 2 || chk[0] != RVID_MAGIC) {
        fclose(fp);
        return -1;
    }
    uint32_t ver = chk[1];
    if (ver < 3 || ver > 5) {
        fclose(fp);
        return -1;
    } /* only v3-5 here */

    RvidHdr4 h;
    fseek(fp, 0, SEEK_SET);
    if (fread(&h, 1, sizeof(h), fp) != sizeof(h)) {
        fclose(fp);
        return -1;
    }

    if (h.dualScreen == 2 || h.bmpMode == 0) {
        fclose(fp);
        return -1;
    } /* unsupported */
    if (h.frames == 0) {
        fclose(fp);
        return -1;
    }

    int w = 256;
    int hgt = h.vRes ? h.vRes : 192;
    int frame_px = w * hgt;
    int frame_bytes = frame_px * 2; /* 16bpp */
    int compressed = (h.sizeTableOff != 0);

    uint16_t *frame = malloc(frame_bytes);
    uint8_t *cbuf = compressed ? malloc(frame_bytes + 16) : NULL;
    uint32_t *offs = malloc((size_t)h.frames * 4);
    uint32_t *sizes = NULL;
    if (!frame || (compressed && !cbuf) || !offs) {
        free(frame);
        free(cbuf);
        free(offs);
        fclose(fp);
        return -1;
    }

    /* Frame offset table: u32 absolute file offset per frame. */
    fseek(fp, FRAMES_OFFSET, SEEK_SET);
    if (fread(offs, 4, h.frames, fp) != h.frames) {
        free(frame);
        free(cbuf);
        free(offs);
        fclose(fp);
        return -1;
    }

    if (compressed) {
        sizes = malloc((size_t)h.frames * 4);
        if (!sizes) {
            free(frame);
            free(cbuf);
            free(offs);
            fclose(fp);
            return -1;
        }
        fseek(fp, h.sizeTableOff, SEEK_SET);
        if (fread(sizes, 4, h.frames, fp) != h.frames) {
            free(frame);
            free(cbuf);
            free(offs);
            free(sizes);
            fclose(fp);
            return -1;
        }
    }

    int fps = h.fps ? h.fps : 30;
    if (fps >= 0x80) fps -= 0x80; /* reduce-by-0.1 flag */
    if (fps <= 0) fps = 30;
    int vpf = (60 + fps / 2) / fps;
    if (vpf < 1) vpf = 1;

    /* ---- audio: raw PCM, mono (left only) or stereo (left+right) ---- */
    uint32_t fsize;
    fseek(fp, 0, SEEK_END);
    fsize = ftell(fp);

    int a16 = h.audioBitMode ? 1 : 0;
    SoundFormat afmt = a16 ? SoundFormat_16Bit : SoundFormat_8Bit;
    int abytes = a16 ? 2 : 1;
    int chL = -1, chR = -1;
    int16_t *pcmL = NULL, *pcmR = NULL;
    if (h.soundLeftOff && h.sampleRate) {
        uint32_t leftEnd = h.soundRightOff ? h.soundRightOff : fsize;
        pcmL = load_pcm(fp, h.soundLeftOff, leftEnd);
        if (h.soundRightOff) pcmR = load_pcm(fp, h.soundRightOff, fsize);
    }

    fseek(fp, FRAMES_OFFSET, SEEK_SET);
    vid_ds_clear();

    /* Start audio synced with the first frame. Stereo pans hard L/R; mono
     * plays centred. Plays once (no loop) for the clip's length. */
    if (pcmL) {
        uint32_t leftEnd = h.soundRightOff ? h.soundRightOff : fsize;
        int nL = (leftEnd - h.soundLeftOff) / abytes;
        chL = soundPlaySample(pcmL, afmt, nL * abytes, h.sampleRate, 100, pcmR ? 0 : 64, false, 0);
        if (pcmR) {
            int nR = (fsize - h.soundRightOff) / abytes;
            chR = soundPlaySample(pcmR, afmt, nR * abytes, h.sampleRate, 100, 127, false, 0);
        }
    }

    PbCtrl ctrl;
    pb_init(&ctrl, (int)h.frames);
    int stop = 0;
    for (uint32_t i = 0; i < h.frames && !stop; i++) {
        /* Advance the deadline; drop the display work if behind so the video
         * stays paced to real time (and thus in sync with the PCM audio, which
         * plays once from frame 0 at the hardware rate). */
        int skip = pb_begin(&ctrl, (int)i, vpf);

        fseek(fp, offs[i], SEEK_SET);
        if (compressed && sizes[i] != (uint32_t)frame_bytes) {
            uint32_t sz = sizes[i];
            if (sz == 0 || sz > (uint32_t)frame_bytes + 16) break;
            if (fread(cbuf, 1, sz, fp) != sz) break;
            decompress(cbuf, frame, LZ77); /* Nintendo LZ10 */
        } else {
            if (fread(frame, 1, frame_bytes, fp) != (size_t)frame_bytes) break;
        }

        if (!skip) {
            if (h.bmpMode == 2) { /* RGB565 -> RGB555 */
                for (int p = 0; p < frame_px; p++) {
                    uint16_t v = frame[p];
                    frame[p] = ((v & 0xFFC0) >> 1) | (v & 0x1F);
                }
            }
            vid_ds_draw_bgr555(frame, w, hgt);
        }

        pb_wait(&ctrl);
        if (ctrl.stop) stop = 1;
    }

    if (chL >= 0) soundKill(chL);
    if (chR >= 0) soundKill(chR);
    free(pcmL);
    free(pcmR);
    free(frame);
    free(cbuf);
    free(offs);
    free(sizes);
    fclose(fp);
    vid_ds_clear();
    return 0;
}
