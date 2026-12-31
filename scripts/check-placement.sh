#!/usr/bin/env bash
# Placement guard: device drivers and protocol stacks are confined user tasks (metallium/overlay/user/src), never kernel code (docs/DRIVER-PLAN.md:
# "no services in kernel space"). The kernel overlay may hold only the files below. A file that is not on the list fails the build and the commit:
# put the driver in a user task and give the kernel at most one narrow privileged call (see PLACEMENT-AUDIT.md). Adding a name here needs that audit's verdict.
set -eu
K="$(cd "$(dirname "$0")/.." && pwd)/metallium/overlay/kernel/src/platform"
# kernel mechanism and machine description
OK="fdt.rs fbcon.rs ramlog.rs geni.rs wdog.rs prng.rs mdp.rs timertest.rs scm.rs gpu_sec.rs"
# (usbdev.rs is only the port's power-up, PHY, SMMU entry and pages: the driver is user/src/usbd.rs)
# interim, listed in PLACEMENT-AUDIT.md as to be moved or replaced by a clock/pin/regulator service; they must not grow in number
DEBT="usb.rs spmi.rs usbdev.rs audio.rs"
bad=0
for f in "$K"/*; do
    n="$(basename "$f")"
    case " $OK $DEBT font5x9.rs " in *" $n "*) ;; *) echo "placement: kernel overlay file '$n' is not allowed: a driver belongs in a user task (PLACEMENT-AUDIT.md)" >&2; bad=1 ;; esac
done
# the old audio driver names must not come back
for n in adsp.rs smem.rs amp.rs tfa9894.rs adreno.rs rpmh.rs touch.rs gauge.rs; do [ ! -e "$K/$n" ] || { echo "placement: $n is a driver and does not belong in the kernel" >&2; bad=1; }; done
# two objects with one number: the later one replaces the earlier, and its owner drives the wrong memory (the USB clocks, 2026-12-31: the phone froze)
twice="$(sed 's://.*$::' "$K.rs" | grep -oE 'PLATFORM_EXT_FIRST \+ [0-9]+' | sort | uniq -d)"
[ -z "$twice" ] || { echo "placement: object numbers used twice in platform.rs: $twice" >&2; bad=1; }
exit $bad
