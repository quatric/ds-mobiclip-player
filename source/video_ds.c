#include <nds.h>
#include <stdlib.h>
#include <string.h>
#include "video_ds.h"

static uint16_t *s_fb;     /* main-engine (top) BGR555 bitmap bg (VRAM) */
static uint16_t *s_sub_fb; /* sub-engine (bottom) bitmap, for dual-screen */
static uint16_t *s_back;   /* cached main-RAM back buffer for the top screen */
static int s_bg, s_sub_bg;

void vid_ds_init(void)
{
    videoSetMode(MODE_5_2D);
    vramSetBankA(VRAM_A_MAIN_BG);
    s_bg = bgInit(3, BgType_Bmp16, BgSize_B16_256x256, 0, 0);
    s_fb = bgGetGfxPtr(s_bg);
    /* Convert frames into this cached main-RAM buffer (fast CPU stores), then
     * DMA the whole frame to VRAM at once -- writing pixels straight to VRAM
     * stalls on the 2D engine's bus and dominated the per-frame cost. */
    if (!s_back) s_back = malloc(256 * 256 * 2);
    vid_ds_clear();
}

void vid_ds_init_bottom(void)
{
    videoSetModeSub(MODE_5_2D);
    vramSetBankC(VRAM_C_SUB_BG);
    s_sub_bg = bgInitSub(3, BgType_Bmp16, BgSize_B16_256x256, 0, 0);
    s_sub_fb = bgGetGfxPtr(s_sub_bg);
    if (s_sub_fb) memset(s_sub_fb, 0, 256 * 256 * 2);
}

void vid_ds_clear(void)
{
    if (s_fb) memset(s_fb, 0, 256 * 256 * 2);
    if (s_back) memset(s_back, 0, 256 * 256 * 2);
}

static inline uint16_t rgb24_to_555(uint8_t r, uint8_t g, uint8_t b)
{
    return 0x8000 | ((b >> 3) << 10) | ((g >> 3) << 5) | (r >> 3);
}

static void blit_rgb24(uint16_t *fb, const uint8_t *rgb, int w, int h)
{
    if (!fb || !rgb) return;
    if (w <= VID_DS_W && h <= VID_DS_H) {
        int ox = (VID_DS_W - w) / 2, oy = (VID_DS_H - h) / 2;
        for (int y = 0; y < h; y++) {
            uint16_t *d = fb + (y + oy) * 256 + ox;
            const uint8_t *s = rgb + (size_t)y * w * 3;
            for (int x = 0; x < w; x++, s += 3)
                d[x] = rgb24_to_555(s[0], s[1], s[2]);
        }
        return;
    }
    int dw = VID_DS_W, dh = VID_DS_H;
    if (w * dh > h * dw)
        dh = (h * dw) / w;
    else
        dw = (w * dh) / h;
    int ox = (VID_DS_W - dw) / 2, oy = (VID_DS_H - dh) / 2;
    for (int y = 0; y < dh; y++) {
        int sy = y * h / dh;
        uint16_t *d = fb + (y + oy) * 256 + ox;
        const uint8_t *srow = rgb + (size_t)sy * w * 3;
        for (int x = 0; x < dw; x++) {
            const uint8_t *s = srow + (x * w / dw) * 3;
            d[x] = rgb24_to_555(s[0], s[1], s[2]);
        }
    }
}

void vid_ds_draw_rgb24(const uint8_t *rgb, int w, int h)
{
    blit_rgb24(s_fb, rgb, w, h);
}

uint16_t *vid_ds_lock_top(int w, int h, int *stride)
{
    if (!s_fb || w > VID_DS_W || h > VID_DS_H) return NULL;
    int ox = (VID_DS_W - w) / 2, oy = (VID_DS_H - h) / 2;
    *stride = 256;
    return s_fb + oy * 256 + ox;
}

void vid_ds_present_top(void) {} /* convert writes VRAM directly; no-op */

void vid_ds_draw_rgb24_bottom(const uint8_t *rgb, int w, int h)
{
    blit_rgb24(s_sub_fb, rgb, w, h);
}

/* Copy `n` words (a multiple of 8) with every word ORed with `mask`: eight words per
 * load/store-multiple burst, because halfword stores to VRAM cost a bus access each. */
ITCM_CODE __attribute__((target("arm"), noinline)) void vid_ds_copy_words(uint32_t *d, const uint32_t *s, uint32_t n,
                                                                          uint32_t mask)
{
    asm volatile("1:\n\t"
                 "ldmia %1!, {r3-r10}\n\t"
                 "orr r3, r3, %3\n\t"
                 "orr r4, r4, %3\n\t"
                 "orr r5, r5, %3\n\t"
                 "orr r6, r6, %3\n\t"
                 "orr r7, r7, %3\n\t"
                 "orr r8, r8, %3\n\t"
                 "orr r9, r9, %3\n\t"
                 "orr r10, r10, %3\n\t"
                 "stmia %0!, {r3-r10}\n\t"
                 "subs %2, %2, #8\n\t"
                 "bne 1b"
                 : "+r"(d), "+r"(s), "+r"(n)
                 : "r"(mask)
                 : "r3", "r4", "r5", "r6", "r7", "r8", "r9", "r10", "memory", "cc");
}

void vid_ds_draw_bgr555(const uint16_t *px, int w, int h)
{
    if (!s_fb || !px) return;
    int cw = w < VID_DS_W ? w : VID_DS_W;
    int ch = h < VID_DS_H ? h : VID_DS_H;
    int ox = (VID_DS_W - cw) / 2, oy = (VID_DS_H - ch) / 2;
    if (w == VID_DS_W && !((uintptr_t)px & 3)) { /* full-width rows are contiguous in both */
        vid_ds_copy_words((uint32_t *)(s_fb + oy * 256), (const uint32_t *)px, (uint32_t)ch * 128, 0x80008000);
        return;
    }
    for (int y = 0; y < ch; y++) {
        uint16_t *d = s_fb + (y + oy) * 256 + ox;
        const uint16_t *s = px + (size_t)y * w;
        for (int x = 0; x < cw; x++)
            d[x] = s[x] | 0x8000;
    }
}

/* The three tables are 6KB in total but the ARM9 D-cache is only 4KB, so in main
 * RAM the per-pixel triple lookup thrashed the cache on every pixel -- the dominant
 * cost of the YUV->BGR555 convert. In DTCM (16KB zero-wait tightly-coupled RAM)
 * every lookup is a zero-miss access. One shared copy serves all the players, since
 * DTCM also holds the stack. Verified bit-identical to the arithmetic clamp path
 * over the full Y/chroma input space, index range [1,767] within the 1024 entries. */
uint16_t vid_r5[1024] DTCM_BSS, vid_g5[1024] DTCM_BSS, vid_b5[1024] DTCM_BSS;

void vid_ds_build_lut(void)
{
    for (int i = 0; i < 1024; i++) {
        int v = i - 256;
        if (v < 0)
            v = 0;
        else if (v > 255)
            v = 255;
        int c = v >> 3;
        vid_r5[i] = c;
        vid_g5[i] = c << 5;
        vid_b5[i] = c << 10;
    }
}
