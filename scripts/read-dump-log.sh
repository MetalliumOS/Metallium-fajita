#!/bin/bash
# SPDX-License-Identifier: GPL-2.0-only
# Reads Metallium's log (the pstore console zone, 0xAC440000) out of a phone that stopped in Qualcomm crash dump mode (USB 05c6:900e), prints it, and
# restarts the phone (back to LineageOS). A build with FAJITA_WATCHDOG=20 FAJITA_CRASH_DUMP=<seconds> ends that way on purpose; so does a crash.
# Needs pyusb (a venv is made in $TMPDIR/metallium-pyusb the first time). The phone's DDR is intact in this mode, unlike after a normal restart.
set -e
HERE="$(cd "$(dirname "$0")" && pwd)"
V="${TMPDIR:-/tmp}/metallium-pyusb"
[ -x "$V/bin/python" ] || { python3 -m venv "$V" && "$V/bin/pip" -q install pyusb; }
for i in $(seq 1 100); do lsusb | grep -q 05c6:900e && break; sleep 3; done
lsusb | grep -q 05c6:900e || { echo "no phone in crash dump mode" >&2; exit 1; }
sleep 3
"$V/bin/python" "$HERE/dump-log.py" 2>/dev/null || true
"$V/bin/python" "$HERE/dump-reset.py" >&2 || true
