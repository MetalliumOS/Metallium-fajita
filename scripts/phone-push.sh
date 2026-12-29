#!/bin/bash
# SPDX-License-Identifier: GPL-2.0-only
# Update programs on the running phone over USB, without a new boot: build the desktop's programs (home, systemui, lockscreen, ...), make each named one's signed package
# and push it (scripts/usb-push.py). The phone must run a build with FAJITA_USB_PUSH=1 (a debugging build: never share it) and have somebody logged in.
#
#   scripts/phone-push.sh [--no-build] [ID... | all]   e.g. scripts/phone-push.sh start systemui
#
# With no ID: every program whose package changed since the last push (a flash forgets what was pushed, as the phone is back to the image's own packages). `all`: every program.
# `window-service`: the window service itself (compositor, lock screen, login: the console task) in a new user image, pushed to the running phone (a build with FAJITA_USB_PUSH from a
# kernel that has ROLE_IMAGE). The console is ended and built again from it: the screen goes back to the login screen (see docs/ in Metallium-kernel, *Updating the window service*).
# It is never part of the no-ID run or of `all`.
# DRIVERS, the same way: gpu touch wlannet netd audio power modem camera (a kernel whose ROLE_IMAGE takes driver roles). Not the kernel and not storage.
# A change to the toolkit (crates/metallium-window/src/ui.rs, keyboard.rs, ...) is in every app: just run the script with no ID. What a push cannot reach: the kernel and
# the storage drivers: those still take a new image (scripts/gui-image.sh and scripts/phone-flash.sh).
#
# DESKTOP (default ../Metallium-window-service) is the desktop checkout, as for build-metallium.sh; METALLIUM_OS the general tree (default ../Metallium-kernel), whose dev key
# signs the packages: the image must have been built from the same checkout (it trusts that key). FP_DESKTOP_PROGRAMS as for the image.
# What is pushed lasts until the next boot (or login): then the image's own packages and drivers are back.
set -euo pipefail
HERE="$(cd "$(dirname "$0")/.." && pwd)"
GENERAL="$(cd "${METALLIUM_OS:-$HERE/../Metallium-kernel}" && pwd)"
DDIR="$(cd "${DESKTOP:-$HERE/../Metallium-window-service}" && pwd)"
build=1
if [ "${1:-}" = --no-build ]; then build=0; shift; fi
ws=0; ids=()
drivers=()
for a in "$@"; do
    case "$a" in
        window-service) ws=1; drivers+=(console) ;;
        # (the window service keeps its pictures in the display driver: it is started again after it)
        gpu) ws=1; drivers+=(gpu console) ;;
        touch|wlannet|netd|audio|power|modem|camera) ws=1; drivers+=("$a") ;;
        *) ids+=("$a") ;;
    esac
done
set -- ${ids[@]+"${ids[@]}"}
programs=1
[ $ws = 1 ] && [ $# -eq 0 ] && programs=0
if pgrep -x qemu-system-aar >/dev/null; then echo "QEMU is running: not building now" >&2; exit 1; fi
PKG="$DDIR/target-metallium-os/pkg"
OUT="$(mktemp -d)"
SEEN="${XDG_CACHE_HOME:-$HOME/.cache}/metallium-push"
mkdir -p "$SEEN"
trap 'rm -rf "$OUT"' EXIT
if [ $build = 1 ] && [ $programs = 1 ]; then
    ( cd "$GENERAL" && make desktop-programs DESKTOP="$DDIR" FP_DESKTOP_PROGRAMS="${FP_DESKTOP_PROGRAMS:-}" ) > "$OUT/build.log" 2>&1 || { tail -30 "$OUT/build.log"; echo "the build failed" >&2; exit 1; }
fi
rc=0
only_changed=0
if [ $programs = 1 ] && { [ $# -eq 0 ] || [ "${1:-}" = all ]; }; then
    [ $# -eq 0 ] && only_changed=1
    set --
    for m in "$PKG"/packages/*.manifest; do set -- "$@" "$(basename "$m" .manifest)"; done
fi
pushed=0
for id in "$@"; do
    [ -f "$PKG/packages/$id.manifest" ] || { echo "$id: no such program in $PKG/packages" >&2; rc=1; continue; }
    METALLIUM_EXTRA_PACKAGES="$PKG" python3 "$GENERAL/tools/mkmap.py" "$id" "$OUT/$id.map"
    sum="$(sha256sum "$OUT/$id.map" | cut -d' ' -f1)"
    if [ $only_changed = 1 ] && [ "$(cat "$SEEN/$id" 2>/dev/null)" = "$sum" ]; then continue; fi
    if python3 "$HERE/scripts/usb-push.py" "$id" "$OUT/$id.map"; then echo "$sum" > "$SEEN/$id"; pushed=$((pushed + 1)); else rc=1; rm -f "$SEEN/$id"; fi
done
[ $only_changed = 1 ] && [ $pushed = 0 ] && echo "nothing changed since the last push"
if [ $ws = 1 ]; then
    if [ $build = 1 ]; then
        ( cd "$HERE" && bash scripts/gui-image.sh --no-pull --user-only ) > "$OUT/ws.log" 2>&1 || { tail -30 "$OUT/ws.log"; echo "the user image build failed" >&2; exit 1; }
        tail -1 "$OUT/ws.log"
    fi
    for d in "${drivers[@]}"; do
        if ! python3 "$HERE/scripts/usb-push.py" "$d" "$HERE/metallium/stage/user/build/user.elf" --image; then rc=1; break; fi
        if [ "$d" = gpu ]; then sleep 8; fi  # (its start-up tests run before it serves anyone)
        # (a new modem driver waits for the modem's firmware as after a boot)
        if [ "$d" = modem ] && [ $rc = 0 ]; then sleep 5; python3 -I "$HERE/scripts/usb-load.py" "${RVP:-$HOME/Downloads/rvp/firmware}/modem" || rc=1; fi
    done
fi
exit $rc
