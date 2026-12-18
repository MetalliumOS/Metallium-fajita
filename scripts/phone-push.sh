#!/bin/bash
# SPDX-License-Identifier: GPL-2.0-only
# Update programs on the running phone over USB, without a new boot: build the desktop's programs (home, systemui, lockscreen, ...), make each named one's signed package
# and push it (scripts/usb-push.py). The phone must run a build with FAJITA_USB_PUSH=1 (a debugging build: never share it) and have somebody logged in.
#
#   scripts/phone-push.sh [--no-build] ID...        e.g. scripts/phone-push.sh home systemui
#
# DESKTOP (default ../Metallium-window-service) is the desktop checkout, as for build-metallium.sh; METALLIUM_OS the general tree (default ../Metallium-kernel), whose dev key
# signs the packages: the image must have been built from the same checkout (it trusts that key). FP_DESKTOP_PROGRAMS as for the image.
# What is pushed lasts until the next boot (or login): then the image's own packages are back. The window service, the drivers and the kernel are not programs of the
# program manager: changing those still takes a new image (build-metallium.sh and boot-ram.sh).
set -euo pipefail
HERE="$(cd "$(dirname "$0")/.." && pwd)"
GENERAL="$(cd "${METALLIUM_OS:-$HERE/../Metallium-kernel}" && pwd)"
DDIR="$(cd "${DESKTOP:-$HERE/../Metallium-window-service}" && pwd)"
build=1
if [ "${1:-}" = --no-build ]; then build=0; shift; fi
[ $# -gt 0 ] || { sed -n '3,12p' "$0" | sed 's/^# \{0,1\}//'; exit 2; }
if pgrep -x qemu-system-aar >/dev/null; then echo "QEMU is running: not building now" >&2; exit 1; fi
PKG="$DDIR/target-metallium-os/pkg"
OUT="$(mktemp -d)"
trap 'rm -rf "$OUT"' EXIT
if [ $build = 1 ]; then
    ( cd "$GENERAL" && make desktop-programs DESKTOP="$DDIR" FP_DESKTOP_PROGRAMS="${FP_DESKTOP_PROGRAMS:-}" ) > "$OUT/build.log" 2>&1 || { tail -30 "$OUT/build.log"; echo "the build failed" >&2; exit 1; }
fi
rc=0
for id in "$@"; do
    [ -f "$PKG/packages/$id.manifest" ] || { echo "$id: no such program in $PKG/packages" >&2; rc=1; continue; }
    METALLIUM_EXTRA_PACKAGES="$PKG" python3 "$GENERAL/tools/mkmap.py" "$id" "$OUT/$id.map"
    python3 "$HERE/scripts/usb-push.py" "$id" "$OUT/$id.map" || rc=1
done
exit $rc
