#!/bin/bash
# SPDX-License-Identifier: GPL-2.0-only
# Flash the built image and boot it. An image with the modem firmware in it (FAJITA_MODEM_BUNDLE, as scripts/gui-image.sh builds) needs nothing more; a
# FAJITA_MODEM_LOAD image without it waits for the firmware over USB after every boot (scripts/usb-load.py, sent here): without it the Wi-Fi does not work.
#   scripts/phone-flash.sh [log-file]      (the boot log is read for 40 s first; the load log is <log-file>.modem)
HERE="$(cd "$(dirname "$0")" && pwd)"
M="${RVP:-$HOME/Downloads/rvp/firmware}/modem"
LOG="${1:-/tmp/phone-flash.txt}"
rm -rf "${XDG_CACHE_HOME:-$HOME/.cache}/metallium-push"  # (the phone is back to the image's own packages: scripts/phone-push.sh forgets what it pushed)
"$HERE/phone-run.sh" 40 "$LOG" >/dev/null || exit 1
grep -a 'modemd\] load: waiting for the host' "$LOG" >/dev/null || { echo "no modem load wanted by this image (or it is not up yet): see $LOG"; exit 0; }
python3 -I "$HERE/usb-load.py" "$M" > "$LOG.modem" 2>&1
if grep -a 'wifi: ' "$LOG.modem" >/dev/null || grep -a 'load: .* bytes received' "$LOG.modem" >/dev/null; then echo "modem loaded: see $LOG.modem"; else echo "modem load failed: see $LOG.modem"; exit 1; fi
