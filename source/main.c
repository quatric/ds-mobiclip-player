/* Mobiflip DS - file browser + player.
 *
 * Top screen: video (BGR555 bitmap bg). Bottom screen: text console browser.
 *
 * Formats: MODS (Mobiclip DS), VX (ActImagine), FV (FastVideoDS), RVID
 * (RocketVideo), DPG (MPEG-1 video only; no MP2 audio), PPM (Flipnote).
 */
#include <nds.h>
#include <fat.h>
#include <filesystem.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <dirent.h>
#include <ctype.h>

#include "video_ds.h"
#include "flipnote.h"
#include "rvid.h"
#include "mods.h"
#include "vxplay.h"
#include "pbctrl.h"
#include "dualplay.h"
#include "dpg.h"
#include "fv.h"

/* ---- supported extensions ------------------------------------------- */
typedef enum { K_NONE, K_PPM, K_KWZ, K_MODS, K_DPG, K_RVID, K_FV, K_VX } Kind;

static Kind kind_of(const char *name)
{
    const char *dot = strrchr(name, '.');
    if (!dot) return K_NONE;
    char e[8] = {0};
    for (int i = 0; i < 6 && dot[1 + i]; i++)
        e[i] = tolower((unsigned char)dot[1 + i]);
    if (!strcmp(e, "ppm")) return K_PPM;
    /* KWZ is 3DS-only (320x240, too big for the DS); not offered here. */
    if (!strcmp(e, "mods")) return K_MODS;
    if (!strcmp(e, "dpg")) return K_DPG;
    if (!strcmp(e, "rvid")) return K_RVID;
    if (!strcmp(e, "fv")) return K_FV;
    if (!strcmp(e, "vx")) return K_VX;
    return K_NONE;
}

/* ---- audio: play a decoded mono int16 buffer as one hardware sample --- */
static int16_t *s_bgm;
static int s_bgm_handle = -1;

static void bgm_stop(void)
{
    if (s_bgm_handle >= 0) {
        soundKill(s_bgm_handle);
        s_bgm_handle = -1;
    }
    free(s_bgm);
    s_bgm = NULL;
}

/* Play a buffer we do NOT own (freed by its owner, e.g. the Flipnote). */
static void bgm_play_ref(const int16_t *pcm, int samples, int rate, bool loop)
{
    bgm_stop();
    DC_FlushRange((void *)pcm, samples * 2);
    s_bgm_handle = soundPlaySample((void *)pcm, SoundFormat_16Bit, samples * 2, rate, 100, 64, loop, 0);
}

/* ---- Flipnote (PPM/KWZ) playback ------------------------------------ */
static void play_flipnote(const char *path)
{
    Flipnote *f = flip_open(path);
    if (!f) return;

    int nframes = flip_frame_count(f);
    int fn = flip_fps_num(f), fd = flip_fps_den(f);
    if (fn <= 0) fn = 1;
    if (fd <= 0) fd = 1;
    /* vblanks per frame = 60 * den / num (rounded, min 1) */
    int vpf = (60 * fd + fn / 2) / fn;
    if (vpf < 1) vpf = 1;

    int rate = flip_audio_rate(f);
    if (rate > 0) {
        int n = flip_audio_samples(f);
        const int16_t *pcm = flip_audio_data(f);
        if (n > 0 && pcm) bgm_play_ref(pcm, n, rate, true);
    }

    vid_ds_clear();
    PbCtrl ctrl;
    pb_init(&ctrl, nframes);
    bool running = true;
    while (running) {
        flip_reset(f);
        for (int i = 0; i < nframes && running; i++) {
            int skip = pb_begin(&ctrl, i, vpf);
            const uint8_t *rgb = flip_decode(f, i);
            if (rgb && !skip) {
                vid_ds_draw_rgb24(rgb, flip_width(f), flip_height(f));
            }
            pb_wait(&ctrl);
            if (ctrl.stop) running = false;
        }
        /* loop: restart BGM in sync with video (sample loops on its own) */
    }

    bgm_stop();
    flip_close(f);
    vid_ds_clear();
}

static void play_file(const char *path, Kind k)
{
    switch (k) {
    case K_PPM:
    case K_KWZ:
        play_flipnote(path);
        break;
    case K_RVID:
        rvid_play(path);
        break;
    case K_MODS:
        mods_play(path);
        break;
    case K_VX:
        vx_play(path);
        break;
    case K_DPG:
        dpg_play(path);
        break;
    case K_FV:
        fv_play(path);
        break;
    default:
        break;
    }
}

/* ---- text browser --------------------------------------------------- */
#define MAX_ENT 512
typedef struct {
    char name[256];
    int is_dir;
    Kind kind;
} Entry;
static Entry g_ent[MAX_ENT];
static int g_nent;

/* dual-screen: after a video with Y pressed, pick a 2nd for the other screen */
static char dual_first[768];
static int dual_pending;

static void make_full(const char *cwd, const char *name, char *out, int outsz)
{
    snprintf(out, outsz, "%s%s%s", cwd, cwd[strlen(cwd) - 1] == '/' ? "" : "/", name);
}

static int ent_cmp(const void *a, const void *b)
{
    const Entry *x = a, *y = b;
    if (x->is_dir != y->is_dir) return y->is_dir - x->is_dir; /* dirs first */
    return strcasecmp(x->name, y->name);
}

static void scan_dir(const char *path)
{
    g_nent = 0;
    DIR *d = opendir(path);
    if (!d) return;
    struct dirent *de;
    while ((de = readdir(d)) && g_nent < MAX_ENT) {
        if (de->d_name[0] == '.' && strcmp(de->d_name, "..")) continue; /* hide dotfiles */
        int isdir = (de->d_type == DT_DIR);
        Kind k = isdir ? K_NONE : kind_of(de->d_name);
        if (!isdir && k == K_NONE && strcmp(de->d_name, "..")) continue;
        Entry *e = &g_ent[g_nent++];
        strncpy(e->name, de->d_name, sizeof(e->name) - 1);
        e->name[sizeof(e->name) - 1] = 0;
        e->is_dir = isdir;
        e->kind = k;
    }
    closedir(d);
    qsort(g_ent, g_nent, sizeof(Entry), ent_cmp);
}

static const char *kind_tag(Kind k)
{
    switch (k) {
    case K_PPM:
        return "PPM";
    case K_KWZ:
        return "KWZ";
    case K_MODS:
        return "MODS";
    case K_DPG:
        return "DPG";
    case K_RVID:
        return "RVID";
    case K_FV:
        return "FV";
    case K_VX:
        return "VX";
    default:
        return "";
    }
}

static void draw_browser(const char *cwd, int sel, int top)
{
    consoleClear();
    if (dual_pending)
        iprintf("DUAL: pick bottom video\n");
    else
        iprintf("Mobiflip DS  %s\n", cwd);
    iprintf("--------------------------------\n");
    int rows = 20;
    for (int i = 0; i < rows && top + i < g_nent; i++) {
        Entry *e = &g_ent[top + i];
        char mark = (top + i == sel) ? '>' : ' ';
        if (e->is_dir)
            iprintf("%c [%.24s]\n", mark, e->name);
        else
            iprintf("%c %-22.22s %s\n", mark, e->name, kind_tag(e->kind));
    }
    if (dual_pending)
        iprintf("\nA bottom+play  B cancel");
    else
        iprintf("\nA play  B up  </>video  Y dual  START exit");
}

int main(void)
{
    vid_ds_init();
    consoleDemoInit();
    soundEnable();

#ifdef AUTOPLAY
    /* Test hook: make NITRO_FILES=<dir> CFLAGS_EXTRA='-DAUTOPLAY="nitro:/t.mods"'
     * plays one file embedded in the ROM (NitroFS, no SD/DLDI needed), then parks,
     * so an emulator harness can capture the output. */
    if (nitroFSInit(NULL))
        play_file(AUTOPLAY, kind_of(AUTOPLAY));
    else
        iprintf("\n  NitroFS init failed.\n");
    while (1)
        swiWaitForVBlank();
#endif

    if (!fatInitDefault()) {
        iprintf("\n  SD/FAT mount failed.\n");
        while (1) {
            swiWaitForVBlank();
            scanKeys();
            if (keysDown() & KEY_START) return 0;
        }
    }

    char cwd[512] = "/";
    int sel = 0, top = 0;
    scan_dir(cwd);
    draw_browser(cwd, sel, top);

    while (1) {
        swiWaitForVBlank();
        scanKeys();
        int k = keysDown();
        if (k & KEY_START) break;

        if (k & KEY_UP) {
            if (sel > 0) sel--;
        }
        if (k & KEY_DOWN) {
            if (sel < g_nent - 1) sel++;
        }

        /* LEFT/RIGHT: page up/down through the file list by a full screen. */
        if (k & KEY_LEFT) {
            sel -= 20;
            if (sel < 0) sel = 0;
        }
        if (k & KEY_RIGHT) {
            sel += 20;
            if (sel > g_nent - 1) sel = g_nent - 1;
        }

        if (sel < top) top = sel;
        if (sel >= top + 20) top = sel - 19;

        if (k & KEY_B) {
            if (dual_pending) {
                dual_pending = 0; /* cancel dual selection, stay put */
            } else {
                char *slash = strrchr(cwd, '/');
                if (slash && slash != cwd)
                    *slash = 0;
                else
                    strcpy(cwd, "/");
                scan_dir(cwd);
                sel = 0;
                top = 0;
            }
        }

        /* Y: mark the highlighted file as the top video, then A picks bottom. */
        if (k & KEY_Y && g_nent > 0 && !dual_pending) {
            Entry *e = &g_ent[sel];
            if (!e->is_dir && e->kind != K_NONE) {
                make_full(cwd, e->name, dual_first, sizeof(dual_first));
                dual_pending = 1;
            }
        }

        if (k & KEY_A && g_nent > 0) {
            Entry *e = &g_ent[sel];
            if (e->is_dir || !strcmp(e->name, "..")) {
                if (!strcmp(e->name, "..")) {
                    char *slash = strrchr(cwd, '/');
                    if (slash && slash != cwd)
                        *slash = 0;
                    else
                        strcpy(cwd, "/");
                } else {
                    int n = strlen(cwd);
                    if (n > 1) strcat(cwd, "/");
                    strcat(cwd, e->name);
                }
                scan_dir(cwd);
                sel = 0;
                top = 0;
            } else {
                char full[768];
                make_full(cwd, e->name, full, sizeof(full));
                if (dual_pending) {
                    dual_play(dual_first, full); /* top = dual_first, bottom = full */
                    dual_pending = 0;
                    consoleDemoInit(); /* dual_play took over the bottom screen */
                } else {
                    play_file(full, e->kind);
                }
                lcdMainOnTop(); /* undo any screen swap before returning to browser */
            }
        }

        if (k & (KEY_UP | KEY_DOWN | KEY_LEFT | KEY_RIGHT | KEY_A | KEY_B | KEY_Y)) draw_browser(cwd, sel, top);
    }
    return 0;
}
