#!/bin/bash
# SPDX-License-Identifier: GPL-2.0-only
# Brings the phone from Metallium back to the boot loader (fastboot), ready for scripts/boot-ram.sh, without touching the buttons.
# Metallium has no way to ask the 6T's firmware for fastboot (see platform.rs: reboot_bootloader), so the phone is stopped in Qualcomm crash dump
# mode (the shell's Boot loader button does this; so does a debug build ending with FAJITA_CRASH_DUMP) and this script, on the host:
#   1. resets it over USB (Sahara RESET), 2. waits for LineageOS, 3. `adb reboot bootloader`.
# If the phone is already in LineageOS or fastboot it just carries on from there. Reads (and prints) the Metallium log on the way when it is in dump mode.
set -e
HERE="$(cd "$(dirname "$0")" && pwd)"
# (waits up to 5 minutes for the phone to stop in dump mode, so this can be started before the Boot loader button is tapped; it does not wait if the
# phone is already in LineageOS or fastboot)
# (a phone that only just got `fastboot boot` is still listed for a few seconds: look twice before believing it is in fastboot)
if fastboot devices 2>/dev/null | grep -q .; then sleep 8; fi
if ! fastboot devices 2>/dev/null | grep -q . && ! adb devices 2>/dev/null | grep -q "device$"; then
    for i in $(seq 1 150); do lsusb | grep -q 05c6:900e && break; sleep 2; done
fi
if lsusb | grep -q 05c6:900e; then
    echo "phone is in crash dump mode: reading its log and resetting it ..." >&2
    "$HERE/read-dump-log.sh" > "${TMPDIR:-/tmp}/metallium-last-log.txt" 2>/dev/null || true
    echo "(Metallium's log: ${TMPDIR:-/tmp}/metallium-last-log.txt)" >&2
fi
if fastboot devices 2>/dev/null | grep -q .; then echo "already in fastboot"; exit 0; fi
for i in $(seq 1 60); do adb devices 2>/dev/null | grep -q "device$" && break; sleep 3; done
adb devices | grep -q "device$" || { echo "the phone did not come back in LineageOS (hold power + volume up ~10 s)" >&2; exit 1; }
adb reboot bootloader
for i in $(seq 1 30); do fastboot devices | grep -q . && { echo "in fastboot"; exit 0; }; sleep 2; done
echo "no fastboot device" >&2; exit 1
