#!/bin/bash
# SPDX-License-Identifier: GPL-2.0-only
# One test cycle without buttons or timers: bring the phone to fastboot (from Metallium's crash dump mode, LineageOS or fastboot itself), start the built image from RAM,
# and read Metallium's log over the USB cable (platform/usbdev.rs) into a file.
#   scripts/phone-run.sh [seconds [file]]     (seconds 0: until the phone goes away)
# Afterwards `scripts/usb-cmd.sh bootloader` stops the phone in crash dump mode so the next cycle can start; to-bootloader.sh does the rest.
HERE="$(cd "$(dirname "$0")" && pwd)"
"$HERE/to-bootloader.sh" >&2 || exit 1
"$HERE/boot-ram.sh" >&2 || exit 1
exec "$HERE/usb-log.sh" "${1:-0}" "${2:-}"
