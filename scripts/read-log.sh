#!/bin/bash
# SPDX-License-Identifier: GPL-2.0-only
# After a Metallium run, once LineageOS is back: print what Metallium wrote into the pstore console zone (platform/ramlog.rs). Linux keeps the
# previous boot's console zone as /sys/fs/pstore/console-ramoops-0 (it needs root to read: "Rooted debugging" on). Only the first boot after
# the Metallium run shows it; the boot after that shows LineageOS's own log again.
set -e
adb wait-for-device
adb root >/dev/null 2>&1 || true
adb wait-for-device
adb shell 'cat /sys/fs/pstore/console-ramoops-0' | tr -d '\r' > /tmp/metallium-fajita-log.$$
if grep -q 'Metallium-OS\|\[fajita\]' /tmp/metallium-fajita-log.$$; then
    cat /tmp/metallium-fajita-log.$$
else
    echo "console-ramoops-0 holds no Metallium log (it is LineageOS's, or empty): the run did not reach the console set-up, or the phone was" >&2
    echo "cold-restarted (holding power for a long time can clear RAM)." >&2
    tail -5 /tmp/metallium-fajita-log.$$ >&2
fi
rm -f /tmp/metallium-fajita-log.$$
