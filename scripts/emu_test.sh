#!/bin/bash
# melonDS test harness: encode a clip with mobipeg, autoplay it in melonDS, screenshot.
#
#   scripts/emu_test.sh <format> [source-video] [seconds-before-shot ...]
#
# format = mods | vx | fv | rvid | dpg. Needs devkitARM, mobipeg, melonDS.app.
# Everything is built/run in $WORK (default: outside the repo) so the committed
# build products are untouched, and melonDS runs with an isolated profile so the
# user's own config is not modified.
set -euo pipefail

FMT=${1:?format}
SRC=${2:-}
shift $(( $# > 1 ? 2 : 1 )) || true
SHOTS=${*:-"3 6"}

REPO=$(cd "$(dirname "$0")/.." && pwd)
WORK=${WORK:-/Volumes/SSD/larsen/melon-test}
MELON=${MELON:-/Applications/melonDS.app/Contents/MacOS/melonDS}
export DEVKITPRO=${DEVKITPRO:-/opt/devkitpro} DEVKITARM=${DEVKITARM:-/opt/devkitpro/devkitARM}

mkdir -p "$WORK/sd" "$WORK/out"

if [ -z "$SRC" ]; then
    SRC=$WORK/testsrc.mp4
    [ -f "$SRC" ] || { ffmpeg -v error -y -f lavfi -i "testsrc2=s=256x192:r=30:d=8" \
        -f lavfi -i "sine=f=440:r=32000:d=8" -c:v libx264 -c:a aac "$SRC"; }
fi

rm -f "$WORK"/sd/t.*
# fv needs a mobipeg new enough to have adpcm_ima_fvds (MOBIPEG=/path/to/ffmpeg built from quatric/mobipeg)
[ "$FMT" = fv ] && ENC_OPTS="${ENC_OPTS:-} -c:a adpcm_ima_fvds -ar 47605 -ac 2"
${MOBIPEG:-mobipeg} -v error -y -i "$SRC" ${ENC_OPTS:-} -f "$FMT" "$WORK/sd/t.$FMT"

rsync -a --delete --exclude .git --exclude build --exclude .flags --exclude '*.nds' --exclude '*.elf' "$REPO/" "$WORK/src/"
# make does not notice changed CFLAGS_EXTRA either: wipe the objects whenever the flags differ from the last run
if [ "$(cat "$WORK/src/.flags" 2>/dev/null)" != "${EXTRA_CFLAGS:-}" ]; then rm -rf "$WORK/src/build"; fi
echo "${EXTRA_CFLAGS:-}" >"$WORK/src/.flags"
rm -f "$WORK"/src/*.nds "$WORK"/src/*.elf "$WORK"/src/build/main.o  # make does not track NITRO_FILES/AUTOPLAY
make -C "$WORK/src" NITRO_FILES="$WORK/sd" CFLAGS_EXTRA="${EXTRA_CFLAGS:-} -DAUTOPLAY=\\\"nitro:/t.$FMT\\\"" >"$WORK/out/make.log" 2>&1 || { tail -30 "$WORK/out/make.log"; exit 1; }

# The clip is embedded in the ROM (NitroFS), so the user's own melonDS config needs no changes.
"$MELON" "$WORK/src/mobiflip-ds.nds" >"$WORK/out/melon.log" 2>&1 &
MPID=$!
# melonDS ignores SIGTERM while it is busy, so follow up with SIGKILL (by PID: only the instance started here)
trap 'kill $MPID 2>/dev/null; sleep 0.5; kill -9 $MPID 2>/dev/null; true' EXIT
sleep ${BOOT_WAIT:-4}
t0=$SECONDS
for s in $SHOTS; do
    while [ $((SECONDS - t0)) -lt "$s" ]; do sleep 0.2; done
    WID=$(osascript -l JavaScript "$(dirname "$0")/winid.js" "$MPID" 2>/dev/null || true)
    if [ -z "$WID" ]; then echo "no melonDS window found; not capturing the screen" >&2; continue; fi
    screencapture -x -o -l"$WID" "$WORK/out/$FMT-$s.png"
    echo "$WORK/out/$FMT-$s.png"
done
