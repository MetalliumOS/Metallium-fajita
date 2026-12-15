#!/bin/bash
# SPDX-License-Identifier: GPL-2.0-only
# Brings the phone from Metallium back to the boot loader (fastboot), ready for scripts/boot-ram.sh, without touching the buttons.
# When boot_a is LineageOS: stops the phone in crash dump (the shell's Boot loader button), resets it over USB (Sahara RESET),
#   waits for LineageOS, then `adb reboot bootloader`.
# When boot_a is Metallium (normal development case): sends the bootloader command over ttyACM0, which starts a 5-second countdown
#   then crashes into dump mode; the user holds Vol Up + Power during the countdown and ABL catches them.
# If the phone is already in LineageOS or fastboot it just carries on from there. Reads (and prints) the Metallium log on the way.
set -e
HERE="$(cd "$(dirname "$0")" && pwd)"

# If Metallium is running and the phone is not already in dump/fastboot, trigger the bootloader command.
# The kernel counts down 5 s on serial (platform.rs: reboot_bootloader) giving the user time to hold Vol Up + Power.
if ls /dev/ttyACM0 2>/dev/null && ! lsusb 2>/dev/null | grep -q '05c6:900e' && ! fastboot devices 2>/dev/null | grep -q .; then
    echo "Metallium is running: sending bootloader command ..." >&2
    echo ">>> Hold Vol Up + Power — the phone will count down 5 s and then crash into fastboot <<<" >&2
    "$HERE/usb-cmd.sh" bootloader
fi

# (waits up to 5 minutes for the phone to stop in dump mode; skip the wait if already in LineageOS or fastboot)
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
if fastboot devices 2>/dev/null | grep -q .; then echo "in fastboot"; exit 0; fi
for i in $(seq 1 60); do adb devices 2>/dev/null | grep -q "device$" && break; sleep 3; done
if adb devices | grep -q "device$"; then
    adb reboot bootloader
    for i in $(seq 1 30); do fastboot devices | grep -q . && { echo "in fastboot"; exit 0; }; sleep 2; done
    echo "no fastboot device" >&2; exit 1
fi
echo "the phone did not come back — the user may need to hold Vol Up + Power (~10 s) for a forced restart" >&2; exit 1
