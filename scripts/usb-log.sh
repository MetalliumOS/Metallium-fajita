#!/bin/bash
# SPDX-License-Identifier: GPL-2.0-only
# Reads Metallium's kernel log live over the phone's USB-C cable (the serial port the USB driver presents, user/src/usbd.rs) and writes it to a file.
#   scripts/usb-log.sh [seconds [file]]     default: until the phone goes away, to metallium-usb-log.txt in $TMPDIR (or /tmp)
# The phone must be running a Metallium image built without FAJITA_USB_HOST=1. The whole log since boot arrives first (the kernel replays it when the port opens).
# `scripts/usb-cmd.sh bootloader` then `scripts/to-bootloader.sh` take the phone back to fastboot without the buttons.
SECS="${1:-0}"
OUT="${2:-${TMPDIR:-/tmp}/metallium-usb-log.txt}"
DEV=/dev/ttyACM0
for i in $(seq 1 120); do [ -e "$DEV" ] && break; sleep 0.5; done
[ -e "$DEV" ] || { echo "no $DEV: is a Metallium image running with its USB device on (and is the cable in)?" >&2; exit 1; }
stty -F "$DEV" 115200 raw -echo
if [ "$SECS" -gt 0 ]; then timeout "$SECS" cat "$DEV" > "$OUT" || true; else cat "$DEV" > "$OUT" || true; fi
echo "log: $OUT ($(wc -c < "$OUT") bytes)" >&2
