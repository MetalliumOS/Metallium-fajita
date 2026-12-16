#!/bin/bash
# SPDX-License-Identifier: GPL-2.0-only
# Sends a command line to the running Metallium kernel over the USB serial port (platform/usbdev.rs): `reboot` restarts the phone (into LineageOS),
# `bootloader` marks both boot slots unbootable and restarts it after 3 s: the boot loader then enters fastboot by itself (images built with FAJITA_UFS_MARK; older images stop in crash dump mode, from where scripts/to-bootloader.sh tries to get to fastboot).
DEV=/dev/ttyACM0
[ -e "$DEV" ] || { echo "no $DEV" >&2; exit 1; }
stty -F "$DEV" 115200 raw -echo
printf '%s\n' "${1:?usage: usb-cmd.sh reboot|bootloader}" > "$DEV"
