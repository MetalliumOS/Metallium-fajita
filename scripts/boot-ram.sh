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
if ! fastboot devices 2>/dev/null | grep -q .; then
    echo "getting the phone to fastboot (scripts/to-bootloader.sh) ..."
    "$HERE/scripts/to-bootloader.sh"
fi
fastboot devices | grep -q . || { echo "no phone in fastboot mode" >&2; exit 1; }
# `fastboot boot` (RAM-only) is rejected by this device's ABL unless OEM-signed;
# flash to boot_a instead and reset the slot's retry count so the phone boots normally.
echo "flashing $IMG to boot_a and rebooting"
fastboot flash boot_a "$IMG"
fastboot set_active a
fastboot reboot
