#!/bin/bash
# SPDX-License-Identifier: GPL-2.0-only
# Starts metallium/out/boot.img on the phone ONCE, from RAM: `fastboot boot` hands the image to the boot loader without writing any partition.
# The next restart (Metallium restarts the phone itself 15 s after it stops; or hold power + volume up for ~10 s) brings LineageOS back
# unchanged. Then scripts/read-log.sh shows what Metallium printed.
#
# Needs: an unlocked boot loader (the 6T's is), adb or fastboot access. Hold volume-down while the image starts to run the self-test suite
# instead of the console.
set -e
HERE="$(cd "$(dirname "$0")/.." && pwd)"
IMG="${1:-$HERE/metallium/out/boot.img}"
[ -f "$IMG" ] || { echo "no $IMG: run scripts/build-metallium.sh first" >&2; exit 1; }
if [ "$(adb get-state 2>/dev/null)" = device ]; then
    echo "restarting the phone into its boot loader (fastboot mode) ..."
    adb reboot bootloader
fi
fastboot wait-for-device 2>/dev/null || sleep 5
fastboot devices | grep -q . || { echo "no phone in fastboot mode" >&2; exit 1; }
echo "starting $IMG from RAM (no partition is written)"
fastboot boot "$IMG"
