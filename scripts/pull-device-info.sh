#!/bin/bash
# SPDX-License-Identifier: GPL-2.0-only
# Read-only: copies the hardware facts this port relies on from a OnePlus 6T running LineageOS (adb, "Rooted debugging" on) into boot/live/
# (ignored by git: it holds the phone's serial number). Nothing on the phone is changed.
#   boot/live/fdt.dtb      the device tree the boot loader handed Linux (memory banks, reserved regions, board ids); PHONE_DTB=1 builds with it
#   boot/live/fdt.dts      the same, readable
#   boot/live/facts.txt    the lines HARDWARE-NOTES.md quotes
set -e
HERE="$(cd "$(dirname "$0")/.." && pwd)"
OUT="$HERE/boot/live"
mkdir -p "$OUT"
adb get-state >/dev/null
adb root >/dev/null 2>&1 || true
adb wait-for-device
[ "$(adb shell id -u | tr -d '\r')" = 0 ] || { echo "adb is not root: enable Settings > System > Developer options > Rooted debugging" >&2; exit 1; }
adb pull /sys/firmware/fdt "$OUT/fdt.dtb" >/dev/null
dtc -q -I dtb -O dts -o "$OUT/fdt.dts" "$OUT/fdt.dtb"
{
    echo "# $(adb shell getprop ro.product.device | tr -d '\r') $(adb shell getprop ro.build.display.id | tr -d '\r'), pulled $(date -u +%F)"
    grep -E 'qcom,(msm|board)-id' "$OUT/fdt.dts" | head -2
    sed -n '/^\tmemory {/,/};/p' "$OUT/fdt.dts" | grep reg
    sed -n '/^\tchosen {/,/};/p' "$OUT/fdt.dts" | grep initrd
    grep -E 'redistributor|reg = <0x17a00000' "$OUT/fdt.dts"
    adb shell 'dmesg | grep -E "arch_timer|psci: PSCI|ramoops"' | tr -d '\r'
    grep -E 'mdss-dsi-panel-type|qcom,sde-(ctl|sspp|pp)-off' "$OUT/fdt.dts" | sort -u
} > "$OUT/facts.txt"
cat "$OUT/facts.txt"
