#!/bin/bash
# SPDX-License-Identifier: GPL-2.0-only
# Brings the phone from Metallium back to the boot loader (fastboot), ready for scripts/boot-ram.sh, without touching the buttons.
#
# If boot_a is LineageOS: crash dump → Sahara RESET → LineageOS → `adb reboot bootloader`.
# If boot_a is Metallium (a current image, built with FAJITA_UFS_MARK): `usb-cmd.sh bootloader` marks both slots unbootable and the phone restarts into fastboot at once.
# Older Metallium images: sends the bootloader command (5-second countdown + crash), reads the
#   dump log, fires Sahara RESET, and waits for fastboot. If the phone boots Metallium again
#   instead of entering fastboot (healthy slot still has retry count > 0), the loop repeats:
#   each crash+reset cycle decrements the boot-slot retry count by one and after a few cycles
#   ABL sees count=0 and auto-enters fastboot mode without any button press.
# If the phone is already in LineageOS or fastboot it just carries on from there.
# Metallium takes the command only while "USB control" is on (Settings > Developer options; off until somebody turns it on).
set -e
HERE="$(cd "$(dirname "$0")" && pwd)"

# Already done?
if fastboot devices 2>/dev/null | grep -q .; then echo "in fastboot"; exit 0; fi
if adb devices 2>/dev/null | grep -q "device$"; then
    adb reboot bootloader
    for i in $(seq 1 30); do fastboot devices | grep -q . && { echo "in fastboot"; exit 0; }; sleep 2; done
fi

# Main loop: crash Metallium repeatedly until ABL auto-enters fastboot.
for attempt in $(seq 1 10); do
    # If Metallium is running, send the bootloader command.
    if ls /dev/ttyACM0 2>/dev/null && ! lsusb 2>/dev/null | grep -q '05c6:900e'; then
        echo "attempt $attempt: Metallium running — sending bootloader command ..." >&2
        "$HERE/usb-cmd.sh" bootloader || true
    fi
    # Wait for crash dump (up to 20 s: 5-second countdown + margin).
    for i in $(seq 1 20); do
        fastboot devices 2>/dev/null | grep -q . && { echo "in fastboot"; exit 0; }
        lsusb 2>/dev/null | grep -q '05c6:900e' && break
        sleep 1
    done
    # Already in fastboot?
    fastboot devices 2>/dev/null | grep -q . && { echo "in fastboot"; exit 0; }
    # If in crash dump, read the log and fire the Sahara reset.
    if lsusb 2>/dev/null | grep -q '05c6:900e'; then
        echo "attempt $attempt: crash dump — reading log and resetting ..." >&2
        "$HERE/read-dump-log.sh" > "${TMPDIR:-/tmp}/metallium-last-log.txt" 2>/dev/null || true
        echo "(Metallium's log: ${TMPDIR:-/tmp}/metallium-last-log.txt)" >&2
    fi
    # Wait for the phone to come back (fastboot or Metallium), up to 25 s.
    for i in $(seq 1 25); do
        fastboot devices 2>/dev/null | grep -q . && { echo "in fastboot"; exit 0; }
        ls /dev/ttyACM0 2>/dev/null && break
        sleep 1
    done
    fastboot devices 2>/dev/null | grep -q . && { echo "in fastboot"; exit 0; }
    # Metallium came back — loop and try again (this drains the slot's retry count).
    ls /dev/ttyACM0 2>/dev/null && continue
    # Neither fastboot nor Metallium — maybe still booting; wait a little longer.
    sleep 10
    fastboot devices 2>/dev/null | grep -q . && { echo "in fastboot"; exit 0; }
    adb devices 2>/dev/null | grep -q "device$" && { adb reboot bootloader; sleep 15; fastboot devices | grep -q . && { echo "in fastboot"; exit 0; }; }
done
echo "the phone did not reach fastboot after 10 attempts: is \"USB control\" on (Settings > Developer options)? Else hold Vol Up + Power." >&2; exit 1
