#!/bin/bash
# SPDX-License-Identifier: GPL-2.0-only
# Sends a command line to the running Metallium kernel over the USB serial port (platform/usbdev.rs): `reboot` restarts the phone (into LineageOS),
# `bootloader` stops it in Qualcomm crash dump mode, from where scripts/to-bootloader.sh takes it to fastboot without the buttons.
DEV=/dev/ttyACM0
[ -e "$DEV" ] || { echo "no $DEV" >&2; exit 1; }
stty -F "$DEV" 115200 raw -echo
printf '%s\n' "${1:?usage: usb-cmd.sh reboot|bootloader}" > "$DEV"
