# Mobiflip-DS

A Nintendo DS homebrew video player for the Mobiclip family of formats, plus a few friends. Pick a file in the browser on the bottom screen and it plays on the top screen, with sound.

## Formats

| Extension | What it is |
| --- | --- |
| `.mods` | Mobiclip (MODS), including its audio codecs |
| `.vx` | Actimagine VX, with VX audio |
| `.fv` | FastVideo, 256x192 clips take a GPU path (see below) |
| `.rvid` | RocketVideo v3-5: 16-bit frames, raw or LZ10, with PCM audio |
| `.dpg` | DPG, with MP2 audio |
| `.ppm` | Flipnote Studio |

Encode with [mobipeg](https://github.com/quatric/mobipeg), an ffmpeg build that writes these formats (`ffmpeg -i in.mp4 -f fv out.fv`). FV audio needs `-c:a adpcm_ima_fvds -ar 47605 -ac 2`. Flipnote `.kwz` is 3DS-only and is not offered.

## Controls

In the browser: D-pad to move, A to open or play, B to go up, Y then A to play two videos at once (one per screen, video only).

While playing:

| Key | Action |
| --- | --- |
| A | Pause or resume |
| B / Start | Stop |
| X | Swap the video to the other screen |
| Left / Right | Previous / next keyframe |
| Y | Half-resolution mode: auto, always half, always full (formats that support it) |

Playback is paced to the audio. If a frame runs late the player drops video work rather than let the sound stutter.

## Speed

FV pictures that are exactly 256x192 (at 30 fps or slower) are motion-compensated on the 3D engine: each 8x8 block is a textured quad cut from the previous picture, display capture writes the result to VRAM, and the CPU only adds the residual. In melonDS this takes a 30 fps clip from 37 to 26 ms of work per frame. Other FV sizes use the CPU decoder. Build with `-DFV_NO_GPU` to force it.

The numbers come from melonDS. It has not been tested on real hardware yet.

## Building

Needs [devkitARM and libnds](https://devkitpro.org/) (calico).

```bash
export DEVKITPRO=/opt/devkitpro DEVKITARM=/opt/devkitpro/devkitARM
make
```

This produces `mobiflip-ds.nds`. Copy it to the card with your clips and run it.

## Testing

`scripts/emu_test.sh <format> [source-video] [seconds ...]` encodes a clip with mobipeg, autoplays it in melonDS and takes screenshots. `scripts/host_*.c` build the decoders on the host so output can be compared byte for byte. C sources are formatted with `scripts/format_c.sh`.
